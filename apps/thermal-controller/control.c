/*
 * Periodic controller, command handling, deadline checks and UART transmission.
 * All mutable controller state is private to this worker. See app.h for the
 * prototype fault policy and the driver-level transmit-time limitation.
 */
#include "app.h"

#include <errno.h>
#include <unistd.h>

enum ControllerState {
    STOPPED, INITIALIZING, NORMAL, DEGRADED, RECOVERY
};

typedef struct {
    bool enabled;
    bool target_set;
    bool ids_exhausted;
    bool terminal_off_attempted;
    bool recovery_required;     /* Persists across manual STOP/START. */
    int32_t target_centi_c;
    uint16_t heater_output;      /* Desired output, not confirmed actuation. */
    uint32_t next_request_id;
    enum ControllerState state;
} Controller;

/* Owned by ControlTask; debugger inspection is not synchronization. */
static volatile struct {
    uint32_t cycles;
    uint32_t accepted_replies;
    uint32_t rejected_replies;
    uint32_t invalid_measurements;
    uint32_t reply_timeouts;
    uint32_t tx_failures;
    uint32_t queue_errors;
    uint32_t period_overruns;
    uint64_t last_reply_age_ns;
    int32_t target_centi_c;
    int32_t measured_centi_c;
    uint16_t desired_heater_output;
    enum ControllerState state;
} control_status;

static void publish_control_status(const Controller *controller)
{
    control_status.target_centi_c = controller->target_centi_c;
    control_status.desired_heater_output = controller->heater_output;
    control_status.state = controller->state;
}

static uint64_t earlier(uint64_t a, uint64_t b)
{
    return a < b ? a : b;
}

/* All callers are in ControlTask: frames cannot interleave with another writer.
 * Application checks bound retries and reject late completion. A driver call
 * itself may still overrun this deadline; see the limitation above. */
static bool send_frame(const CommunicationConfig *config, uint8_t command,
                       uint32_t request_id, const uint8_t *payload,
                       size_t length, uint64_t deadline_ns)
{
    uint8_t frame[MAX_FRAME];
    size_t sent = 0;
    size_t frame_size = protocol_encode_frame(
        frame, sizeof frame, command, request_id, payload, length
    );
    if (frame_size == 0) {
        return false;
    }

    while (sent < frame_size && now_ns() < deadline_ns) {
        ssize_t count = write(config->uart_fd, frame + sent,
                              frame_size - sent);
        if (count > 0) {
            sent += (size_t)count;
        } else {
            if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK &&
                errno != EINTR) {
                break;
            }
            if (rtems_task_wake_after(1) != RTEMS_SUCCESSFUL) {
                break;
            }
        }
    }
    if (sent == frame_size && now_ns() < deadline_ns) {
        return true;
    }
    ++control_status.tx_failures;
    return false;
}

static uint32_t new_request_id(Controller *controller)
{
    if (controller->ids_exhausted ||
        controller->next_request_id == UINT32_MAX) {
        controller->ids_exhausted = true;
        controller->enabled = false;
        controller->state = STOPPED;
        return 0;
    }
    return controller->next_request_id++;
}

static bool send_heater_output(const CommunicationConfig *config,
                               Controller *controller, uint16_t output,
                               uint64_t deadline_ns)
{
    uint32_t id = new_request_id(controller);
    uint8_t payload[2];
    if (id == 0) {
        /* Reserve the final ID for one bounded attempt to turn heating off. */
        output = 0;
        controller->heater_output = 0;
        if (controller->terminal_off_attempted) {
            return false;
        }
        controller->terminal_off_attempted = true;
        id = UINT32_MAX;
    }
    controller->heater_output = output;
    protocol_write_u16(payload, output);
    return send_frame(config, SET_HEATER_OUTPUT, id, payload,
                      sizeof payload, deadline_ns);
}

static void handle_command(const CommunicationConfig *config,
                           Controller *controller, const ControlMessage *message,
                           uint64_t deadline_ns)
{
    uint8_t result = RESULT_APPLIED;
    switch (message->command) {
    case SET_TARGET:
        if (message->payload_length != 4) {
            result = RESULT_BAD_PAYLOAD;
        } else {
            int32_t target = protocol_read_i32(message->payload);
            if (target < TARGET_MIN_CENTI_C || target > TARGET_MAX_CENTI_C) {
                result = RESULT_BAD_PAYLOAD;
            } else {
                controller->target_centi_c = target;
                controller->target_set = true;
            }
        }
        break;
    case START_CONTROL:
        if (message->payload_length != 0) {
            result = RESULT_BAD_PAYLOAD;
        } else if (!controller->target_set || controller->ids_exhausted) {
            result = RESULT_NOT_READY;
        } else if (!controller->enabled) {
            controller->enabled = true;
            controller->state = controller->recovery_required
                ? DEGRADED : INITIALIZING;
        }
        break;
    case STOP_CONTROL:
        if (message->payload_length != 0) {
            result = RESULT_BAD_PAYLOAD;
        } else {
            controller->enabled = false;
            controller->state = STOPPED;
            if (!send_heater_output(config, controller, 0, deadline_ns)) {
                controller->recovery_required = true;
                result = RESULT_IO_ERROR;
            }
        }
        break;
    case SENSOR_REPLY:
        ++control_status.rejected_replies; /* No matching request here. */
        return;
    case COMMAND_RESULT:
        return; /* Remote actuator ACK tracking is outside this prototype. */
    default:
        result = RESULT_UNSUPPORTED;
        break;
    }

    uint8_t payload[2] = {message->command, result};
    (void)send_frame(config, COMMAND_RESULT, message->request_id, payload,
                     sizeof payload, earlier(deadline_ns,
                                              now_ns() + TX_BUDGET_NS));
}

static void drain_commands(const CommunicationConfig *config,
                           Controller *controller, uint64_t deadline_ns)
{
    for (unsigned i = 0; i < QUEUE_DEPTH && now_ns() < deadline_ns; ++i) {
        ControlMessage message;
        size_t size;
        rtems_status_code sc = rtems_message_queue_receive(
            config->incoming_queue_id, &message, &size, RTEMS_NO_WAIT, 0
        );
        if (sc == RTEMS_UNSATISFIED) {
            return;
        }
        if (sc != RTEMS_SUCCESSFUL) {
            ++control_status.queue_errors;
            controller->enabled = false;
            controller->recovery_required = true;
            controller->state = DEGRADED;
            return;
        }
        if (size != sizeof message) {
            ++control_status.queue_errors;
            continue;
        }
        handle_command(config, controller, &message, deadline_ns);
    }
}

static bool request_temperature(const CommunicationConfig *config,
                                Controller *controller, int32_t *temperature)
{
    uint32_t request_id = new_request_id(controller);
    uint64_t started_ns = now_ns();
    uint64_t deadline_ns = started_ns + REPLY_BUDGET_NS;
    if (request_id == 0 ||
        !send_frame(config, READ_SENSOR, request_id, NULL, 0, deadline_ns)) {
        return false;
    }

    for (unsigned i = 0; i < MAX_MESSAGES_PER_WAIT; ++i) {
        ControlMessage message;
        size_t size;
        uint64_t current_ns = now_ns();
        if (current_ns >= deadline_ns) {
            ++control_status.reply_timeouts;
            return false;
        }

        uint64_t remaining_ns = deadline_ns - current_ns;
        rtems_interval ticks = (rtems_interval)(
            (remaining_ns + NS_PER_TICK - 1) / NS_PER_TICK
        ); /* Positive: zero would mean an indefinite RTEMS_WAIT. */
        rtems_status_code sc = rtems_message_queue_receive(
            config->incoming_queue_id, &message, &size, RTEMS_WAIT, ticks
        );
        if (sc == RTEMS_TIMEOUT) {
            continue; /* Tick timeout may precede the absolute deadline. */
        }
        if (sc != RTEMS_SUCCESSFUL) {
            ++control_status.queue_errors;
            return false;
        }
        if (size != sizeof message) {
            ++control_status.queue_errors;
            continue;
        }
        if (now_ns() >= deadline_ns) {
            ++control_status.reply_timeouts;
            ++control_status.rejected_replies;
            return false;
        }

        if (message.command != SENSOR_REPLY) {
            handle_command(config, controller, &message, deadline_ns);
            if (!controller->enabled) {
                return false; /* STOP aborts this request without killing tasks. */
            }
            continue;
        }
        if (message.request_id != request_id || message.payload_length != 4 ||
            message.validated_ns < started_ns ||
            message.validated_ns >= deadline_ns) {
            ++control_status.rejected_replies;
            continue;
        }

        int32_t measured = protocol_read_i32(message.payload);
        if (measured < SENSOR_MIN_CENTI_C || measured > SENSOR_MAX_CENTI_C) {
            ++control_status.invalid_measurements;
            return false;
        }
        uint64_t accepted_ns = now_ns();
        if (accepted_ns >= deadline_ns) {
            ++control_status.reply_timeouts;
            ++control_status.rejected_replies;
            return false;
        }
        *temperature = measured;
        control_status.last_reply_age_ns = accepted_ns - started_ns;
        ++control_status.accepted_replies;
        return true;
    }

    /* Bound work even under a flood of unrelated valid frames. */
    ++control_status.queue_errors;
    return false;
}

rtems_task ControlTask(rtems_task_argument argument)
{
    const CommunicationConfig *config =
        (const CommunicationConfig *)argument;
    Controller controller = {.next_request_id = 1, .state = STOPPED};
    rtems_id period_id;
    rtems_status_code sc = rtems_rate_monotonic_create(
        rtems_build_name('C', 'P', 'E', 'R'), &period_id
    );
    if (sc != RTEMS_SUCCESSFUL) {
        (void)send_heater_output(config, &controller, 0,
                                 now_ns() + TX_BUDGET_NS);
        publish_control_status(&controller);
        rtems_task_exit();
    }

    while (1) {
        sc = rtems_rate_monotonic_period(period_id, CONTROL_PERIOD_TICKS);
        if (sc == RTEMS_TIMEOUT) {
            ++control_status.period_overruns;
            controller.state = DEGRADED;
            controller.recovery_required = true;
            (void)send_heater_output(config, &controller, 0,
                                     now_ns() + TX_BUDGET_NS);
            publish_control_status(&controller);
            /* Cancel postponed releases; avoid a burst of catch-up requests. */
            if (rtems_rate_monotonic_cancel(period_id) != RTEMS_SUCCESSFUL ||
                rtems_task_wake_after(CONTROL_PERIOD_TICKS) != RTEMS_SUCCESSFUL) {
                break;
            }
            continue;
        }
        if (sc != RTEMS_SUCCESSFUL) {
            break;
        }

        ++control_status.cycles;
        drain_commands(config, &controller, now_ns() + COMMAND_BUDGET_NS);
        if (controller.enabled) {
            int32_t measured;
            if (request_temperature(config, &controller, &measured) &&
                controller.enabled) {
                control_status.measured_centi_c = measured;
                if (controller.state == DEGRADED) {
                    controller.state = RECOVERY;
                    controller.heater_output = 0;
                } else {
                    controller.state = NORMAL;
                    controller.recovery_required = false;
                    if (measured < controller.target_centi_c -
                                   HYSTERESIS_CENTI_C) {
                        controller.heater_output = 1000;
                    } else if (measured > controller.target_centi_c +
                                          HYSTERESIS_CENTI_C) {
                        controller.heater_output = 0;
                    }
                }
            } else {
                controller.heater_output = 0;
                if (controller.enabled) {
                    controller.recovery_required = true;
                    controller.state = DEGRADED;
                }
            }
        } else {
            controller.heater_output = 0;
        }

        if (!send_heater_output(config, &controller, controller.heater_output,
                                now_ns() + TX_BUDGET_NS)) {
            controller.recovery_required = true;
            if (controller.enabled) {
                controller.state = DEGRADED;
                (void)send_heater_output(config, &controller, 0,
                                         now_ns() + TX_BUDGET_NS);
            }
        }
        publish_control_status(&controller);
    }

    controller.enabled = false;
    controller.state = DEGRADED;
    controller.recovery_required = true;
    (void)send_heater_output(config, &controller, 0,
                             now_ns() + TX_BUDGET_NS);
    publish_control_status(&controller);
    (void)rtems_rate_monotonic_delete(period_id);
    rtems_task_exit();
}

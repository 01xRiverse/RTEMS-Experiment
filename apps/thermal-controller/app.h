/*
 * Shared application settings and task/queue contracts.
 *
 * CommunicationTask reads, validates and queues UART input.
 * ControlTask owns controller state and is the sole UART writer.
 * The external host provides the sensor/plant. See protocol.h for wire format.
 *
 * Prototype policy: stopped at boot; SET_TARGET then START_CONTROL enables
 * regulation. A failed measurement selects off. After a fault, two consecutive
 * good cycles are required before heating resumes. Limits and hysteresis below
 * are explicit demonstration values, to be replaced/validated with the plant.
 *
 * 100 ms cycle / 20 ms reply-acceptance budget are design targets, not measured
 * performance. RX checks for bytes once per tick (VMIN=VTIME=0). O_NONBLOCK does
 * NOT prove bounded TX: the BSP's polled PL011 driver may spin inside write().
 * Deadline checks reject late completion but cannot abort a stuck driver call.
 * The host actuator also needs an output-expiry policy before fault testing.
 *
 * The application emits no unframed application diagnostics on the protocol UART.
 * Do not run a shell or printf traffic on that same UART. Clock/resource
 * configuration is in main.c. No dynamic allocation occurs in worker loops.
 *
 * Per-boot request IDs are never reused; the final ID is reserved for off.
 * Session/restart identification remains necessary before testing buffered
 * replies across RTEMS restarts. The host/QEMU connection is configured outside
 * this file. QEMU timing is observed timing, not hardware worst-case evidence.
 */
#ifndef THERMAL_CONTROLLER_APP_H
#define THERMAL_CONTROLLER_APP_H

#include <rtems.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "protocol.h"

#define APP_TICK_US             1000u
#define NS_PER_TICK             UINT64_C(1000000)
#define CONTROL_PERIOD_TICKS    100u
#define REPLY_BUDGET_NS         UINT64_C(20000000)
#define TX_BUDGET_NS            UINT64_C(5000000)
#define COMMAND_BUDGET_NS       UINT64_C(10000000)
#define FRAME_ASSEMBLY_NS       UINT64_C(10000000)
#define QUEUE_DEPTH             16u
#define RX_CHUNK_SIZE           64u
#define MAX_MESSAGES_PER_WAIT   64u
#define TARGET_MIN_CENTI_C      0
#define TARGET_MAX_CENTI_C      10000
#define SENSOR_MIN_CENTI_C      (-4000)
#define SENSOR_MAX_CENTI_C      15000
#define HYSTERESIS_CENTI_C      50

typedef struct {
    uint8_t command;
    uint16_t payload_length;
    uint32_t request_id;
    uint64_t validated_ns;       /* RTEMS-side frame validation time. */
    uint8_t payload[MAX_PAYLOAD];
} ControlMessage;

typedef struct {
    rtems_id incoming_queue_id;
    int uart_fd;
} CommunicationConfig;

/* Monotonic RTEMS time; both workers use the same clock domain. */
static inline uint64_t now_ns(void)
{
    return rtems_clock_get_uptime_nanoseconds();
}

rtems_task CommunicationTask(rtems_task_argument argument);
rtems_task ControlTask(rtems_task_argument argument);
int communication_open_uart(void);

#endif /* THERMAL_CONTROLLER_APP_H */

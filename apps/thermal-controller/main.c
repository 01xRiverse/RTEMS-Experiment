/*
 * RTEMS application startup and resource configuration.
 *
 * communication.c: UART setup, frame reception/validation and incoming queue.
 * control.c:       periodic control, fault recovery and the sole UART writer.
 * protocol.c:      endian conversion, CRC and frame encoding.
 * app.h:           shared application settings and task/queue contracts.
 * protocol.h:      wire-format definitions and transport-independent helpers.
 *
 * Keep CONFIGURE_INIT and rtems/confdefs.h in this translation unit only.
 * See app.h for prototype timing, actuator and restart/session limitations.
 */
#include <bsp.h>

#include "app.h"

static CommunicationConfig communication_config;

rtems_task Init(rtems_task_argument argument);

rtems_task Init(rtems_task_argument argument)
{
    rtems_id communication_task_id;
    rtems_id control_task_id;
    rtems_status_code sc;
    (void)argument;

    /* Static context survives Init exiting. Configure the shared UART once. */
    communication_config.uart_fd = communication_open_uart();
    if (communication_config.uart_fd < 0) {
        rtems_fatal_error_occurred(RTEMS_IO_ERROR);
    }
    sc = rtems_message_queue_create(
        rtems_build_name('I', 'N', 'R', 'X'), QUEUE_DEPTH,
        sizeof(ControlMessage), RTEMS_DEFAULT_ATTRIBUTES,
        &communication_config.incoming_queue_id
    );
    if (sc != RTEMS_SUCCESSFUL) {
        rtems_fatal_error_occurred(sc);
    }

    sc = rtems_task_create(
        rtems_build_name('C', 'O', 'M', 'M'), 10,
        2 * RTEMS_MINIMUM_STACK_SIZE, RTEMS_DEFAULT_MODES,
        RTEMS_DEFAULT_ATTRIBUTES, &communication_task_id
    );
    if (sc != RTEMS_SUCCESSFUL) {
        rtems_fatal_error_occurred(sc);
    }
    sc = rtems_task_create(
        rtems_build_name('C', 'O', 'N', 'T'), 20,
        2 * RTEMS_MINIMUM_STACK_SIZE, RTEMS_DEFAULT_MODES,
        RTEMS_DEFAULT_ATTRIBUTES, &control_task_id
    );
    if (sc != RTEMS_SUCCESSFUL) {
        rtems_fatal_error_occurred(sc);
    }

    /* Queue, context and both task objects exist before either worker starts. */
    sc = rtems_task_start(communication_task_id, CommunicationTask,
                          (rtems_task_argument)&communication_config);
    if (sc != RTEMS_SUCCESSFUL) {
        rtems_fatal_error_occurred(sc);
    }
    sc = rtems_task_start(control_task_id, ControlTask,
                          (rtems_task_argument)&communication_config);
    if (sc != RTEMS_SUCCESSFUL) {
        rtems_fatal_error_occurred(sc);
    }
    rtems_task_exit();
}

#define CONFIGURE_APPLICATION_NEEDS_CONSOLE_DRIVER
#define CONFIGURE_APPLICATION_NEEDS_CLOCK_DRIVER
#define CONFIGURE_MICROSECONDS_PER_TICK APP_TICK_US
#define CONFIGURE_MAXIMUM_TASKS 3
#define CONFIGURE_MAXIMUM_MESSAGE_QUEUES 1
#define CONFIGURE_MAXIMUM_PERIODS 1
#define CONFIGURE_MAXIMUM_FILE_DESCRIPTORS 4
#define CONFIGURE_EXTRA_TASK_STACKS (2 * RTEMS_MINIMUM_STACK_SIZE)
#define CONFIGURE_MESSAGE_BUFFER_MEMORY \
    CONFIGURE_MESSAGE_BUFFERS_FOR_QUEUE(QUEUE_DEPTH, sizeof(ControlMessage))
#define CONFIGURE_RTEMS_INIT_TASKS_TABLE
#define CONFIGURE_INIT
#include <rtems/confdefs.h>

/*
 * UART setup and the receive-only communication worker.
 * Transmit ownership remains in ControlTask; see app.h for timing limitations.
 */
#include "app.h"

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

typedef struct {
    uint8_t bytes[MAX_FRAME];
    size_t used;
    uint64_t started_ns;
} FrameParser;

/* Owned by CommunicationTask; debugger inspection is not synchronization. */
static volatile struct {
    uint32_t frames;
    uint32_t invalid_frames;
    uint32_t assembly_timeouts;
    uint32_t queue_overflows;
    uint32_t io_errors;
    rtems_status_code last_queue_status;
} rx_status;

static void discard_prefix(FrameParser *parser, size_t count)
{
    parser->used -= count;
    memmove(parser->bytes, parser->bytes + count, parser->used);
}

/* Scan from the next byte after a rejected candidate, preserving overlapping
 * start markers. A5 5A inside a valid payload is ordinary payload data. */
static void parse_available(FrameParser *parser,
                            const CommunicationConfig *config)
{
    while (parser->used >= 2) {
        if (parser->bytes[0] != 0xa5 || parser->bytes[1] != 0x5a) {
            discard_prefix(parser, 1);
            continue;
        }
        if (parser->used < HEADER_SIZE) {
            return;
        }

        size_t length = protocol_read_u16(parser->bytes + 4);
        if (parser->bytes[2] != 1 || length > MAX_PAYLOAD) {
            ++rx_status.invalid_frames;
            discard_prefix(parser, 1);
            continue;
        }

        size_t frame_size = FRAME_OVERHEAD + length;
        if (parser->used < frame_size) {
            return;
        }
        uint16_t expected = protocol_crc16(parser->bytes + 2, 8 + length);
        if (expected != protocol_read_u16(parser->bytes + HEADER_SIZE + length)) {
            ++rx_status.invalid_frames;
            discard_prefix(parser, 1);
            continue;
        }

        ControlMessage message = {0};
        message.command = parser->bytes[3];
        message.payload_length = (uint16_t)length;
        message.request_id = protocol_read_u32(parser->bytes + 6);
        message.validated_ns = now_ns();
        memcpy(message.payload, parser->bytes + HEADER_SIZE, length);

        rtems_status_code sc = rtems_message_queue_send(
            config->incoming_queue_id, &message, sizeof message
        );
        rx_status.last_queue_status = sc;
        ++rx_status.frames;
        if (sc == RTEMS_TOO_MANY) {
            /* Drop newest, never grow storage or wait. No success ACK is sent
             * for a dropped command; a dropped reply leads to a timeout. */
            ++rx_status.queue_overflows;
        } else if (sc != RTEMS_SUCCESSFUL) {
            ++rx_status.io_errors;
        }
        discard_prefix(parser, frame_size);
    }

    if (parser->used == 1 && parser->bytes[0] != 0xa5) {
        parser->used = 0;
    }
}

rtems_task CommunicationTask(rtems_task_argument argument)
{
    const CommunicationConfig *config =
        (const CommunicationConfig *)argument;
    FrameParser parser = {0};

    while (1) {
        if (parser.used != 0 &&
            now_ns() - parser.started_ns >= FRAME_ASSEMBLY_NS) {
            /* A false length may have hidden a complete frame in this buffer.
             * Rescan after the expired candidate's first byte, rather than
             * losing every buffered byte. A retained candidate gets a new,
             * bounded assembly interval; no individual wait is extended. */
            discard_prefix(&parser, 1);
            parse_available(&parser, config);
            parser.started_ns = now_ns();
            ++rx_status.assembly_timeouts;
        }

        size_t processed = 0;
        for (unsigned reads = 0; reads < RX_CHUNK_SIZE &&
             processed < RX_CHUNK_SIZE; ++reads) {
            uint8_t chunk[RX_CHUNK_SIZE];
            ssize_t count = read(config->uart_fd, chunk,
                                 RX_CHUNK_SIZE - processed);
            if (count <= 0) {
                if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK &&
                    errno != EINTR) {
                    ++rx_status.io_errors;
                    rtems_task_exit(); /* Control takes its timeout path. */
                }
                break; /* With VMIN=VTIME=0, zero can mean no data now. */
            }
            processed += (size_t)count;

            for (ssize_t i = 0; i < count; ++i) {
                if (parser.used == MAX_FRAME) {
                    ++rx_status.invalid_frames;
                    discard_prefix(&parser, 1);
                }
                if (parser.used == 0) {
                    parser.started_ns = now_ns();
                }
                parser.bytes[parser.used++] = chunk[i];
                parse_available(&parser, config);
            }
        }

        /* The polled driver can return just one byte per read. Drain a bounded
         * batch before sleeping, rather than limiting the link to one byte/ms.
         * The sleep also lets the lower-priority control task run under load. */
        if (rtems_task_wake_after(1) != RTEMS_SUCCESSFUL) {
            rtems_task_exit();
        }
    }
}

int communication_open_uart(void)
{
    int fd = open("/dev/ttyS0", O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        return -1;
    }

    struct termios settings;
    if (tcgetattr(fd, &settings) != 0) {
        close(fd);
        return -1;
    }
    settings.c_iflag = 0; /* No CR/LF translation or software flow control. */
    settings.c_oflag = 0;
    settings.c_lflag = 0; /* Noncanonical, no echo or signal-character handling. */
    settings.c_cflag &= ~(CSIZE | PARENB | CSTOPB);
    settings.c_cflag |= CS8 | CREAD | CLOCAL;
#ifdef CRTSCTS
    settings.c_cflag &= ~CRTSCTS;
#endif
#ifdef CCTS_OFLOW
    settings.c_cflag &= ~CCTS_OFLOW;
#endif
#ifdef CRTS_IFLOW
    settings.c_cflag &= ~CRTS_IFLOW;
#endif
    settings.c_cc[VMIN] = 0;
    settings.c_cc[VTIME] = 0;
    if (cfsetispeed(&settings, B115200) != 0 ||
        cfsetospeed(&settings, B115200) != 0 ||
        tcsetattr(fd, TCSANOW, &settings) != 0) {
        close(fd);
        return -1;
    }
    return fd;
}

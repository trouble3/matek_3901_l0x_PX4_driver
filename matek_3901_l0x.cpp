/****************************************************************************
 *
 * PX4 serial driver for Matek 3901-L0X (PMW3901 + VL53L0X).
 *
 * Architecture follows the PX4 thoneflow driver:
 * - ScheduledWorkItem on the serial-port work queue
 * - non-blocking UART receive
 * - byte-wise parser
 * - uORB PublicationMulti
 *
 * NOTE: Verify optical-flow sign and scale on a restrained test stand before
 * enabling EKF2 fusion. The Matek MSP payload does not contain gyro integrals.
 *
 ****************************************************************************/

#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <px4_platform_common/defines.h>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <drivers/drv_hrt.h>
#include <lib/perf/perf_counter.h>

#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/sensor_optical_flow.h>
#include <uORB/topics/distance_sensor.h>

#include "msp_parser.hpp"


#ifndef MODULE_NAME
#define MODULE_NAME "matek_3901_l0x"
#endif

using namespace matek_3901_l0x;

class Matek3901L0X : public px4::ScheduledWorkItem
{
public:
    explicit Matek3901L0X(const char *port);
    ~Matek3901L0X() override;

    int init();
    void request_stop();
    bool worker_stopped() const { return __atomic_load_n(&_worker_stopped, __ATOMIC_ACQUIRE); }
    void print_info() const;

private:
    void Run() override;
    bool configure_uart();
    void process_byte(uint8_t byte, hrt_abstime timestamp);
    void publish_flow(const Measurement &measurement, hrt_abstime timestamp);
    void publish_range(const Measurement &measurement, hrt_abstime timestamp);

    char _port[32]{};
    // The UART descriptor is opened, used, and closed only by Run() on the
    // ScheduledWorkItem queue. Do not manipulate it from the CLI task.
    int _fd{-1};
    // GCC atomic built-ins avoid requiring the unavailable <atomic> header.
    bool _stop_requested{false};
    bool _worker_stopped{false};
    MspParser _parser{};

    hrt_abstime _last_flow_timestamp{0};
    hrt_abstime _last_range_timestamp{0};
    hrt_abstime _last_read_timestamp{0};
    float _last_distance_m{NAN};
    uint8_t _last_distance_quality{0};

    uint32_t _flow_packets{0};
    uint32_t _range_packets{0};
    uint32_t _read_errors{0};

    // UART diagnostics
    uint32_t _bytes_received{0};
    uint32_t _empty_reads{0};
    int _last_read_errno{0};
    int _last_fd_check_errno{0};
    int _last_fd_flags{-1};

    perf_counter_t _sample_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": read")};
    perf_counter_t _comms_errors{perf_alloc(PC_COUNT, MODULE_NAME": comm err")};

    uORB::PublicationMulti<sensor_optical_flow_s> _flow_pub{ORB_ID(sensor_optical_flow)};
    uORB::PublicationMulti<distance_sensor_s> _distance_pub{ORB_ID(distance_sensor)};
};

Matek3901L0X::Matek3901L0X(const char *port) :
    ScheduledWorkItem(MODULE_NAME, px4::serial_port_to_wq(port))
{
    std::strncpy(_port, port, sizeof(_port) - 1);
    _port[sizeof(_port) - 1] = '\0';
}

Matek3901L0X::~Matek3901L0X()
{
    // stop() waits for Run() to close the UART in its owning WorkQueue context.
    // Therefore _fd must already be -1 before this object is destroyed.
    ScheduleClear();

    if (_fd >= 0) {
        PX4_ERR("BUG: destroying driver while UART fd is still open (%d)", _fd);
    }

    perf_free(_sample_perf);
    perf_free(_comms_errors);
}

bool Matek3901L0X::configure_uart()
{
    struct termios uart_config {};

    if (tcgetattr(_fd, &uart_config) != 0) {
        PX4_ERR("tcgetattr failed (%d)", errno);
        return false;
    }

    cfmakeraw(&uart_config);

    if (cfsetispeed(&uart_config, B115200) != 0 ||
        cfsetospeed(&uart_config, B115200) != 0) {
        PX4_ERR("failed to set 115200 baud");
        return false;
    }

    uart_config.c_cflag |= (CLOCAL | CREAD);
    uart_config.c_cflag &= ~(PARENB | CSTOPB | CSIZE);
    uart_config.c_cflag |= CS8;
#ifdef CRTSCTS
    uart_config.c_cflag &= ~CRTSCTS;
#endif
    uart_config.c_cc[VMIN] = 0;
    uart_config.c_cc[VTIME] = 0;

    if (tcsetattr(_fd, TCSANOW, &uart_config) != 0) {
        PX4_ERR("tcsetattr failed (%d)", errno);
        return false;
    }

    tcflush(_fd, TCIFLUSH);
    return true;
}

int Matek3901L0X::init()
{
    // Do not open the UART here: the CLI command and ScheduledWorkItem may
    // execute in different NuttX task groups with different fd tables.
    // Run() will open/configure/use/close the descriptor in one context.
    __atomic_store_n(&_stop_requested, false, __ATOMIC_RELEASE);
    __atomic_store_n(&_worker_stopped, false, __ATOMIC_RELEASE);
    ScheduleNow();
    return PX4_OK;
}

void Matek3901L0X::request_stop()
{
    __atomic_store_n(&_stop_requested, true, __ATOMIC_RELEASE);
    ScheduleNow();
}

void Matek3901L0X::process_byte(uint8_t byte, hrt_abstime timestamp)
{
    Measurement measurement{};

    if (_parser.consume(byte, measurement)) {

        // Timestamp the completed frame instead of using the timestamp
        // assigned to the beginning of the UART read operation.
        const hrt_abstime frame_timestamp = hrt_absolute_time();

        switch (measurement.type) {

        case MessageType::Flow:
            publish_flow(measurement, frame_timestamp);
            break;

        case MessageType::Range:
            publish_range(measurement, frame_timestamp);
            break;

        default:
            break;
        }
    }
}

void Matek3901L0X::publish_flow(const Measurement &measurement, hrt_abstime timestamp)
{
    if (_last_flow_timestamp == 0 || timestamp <= _last_flow_timestamp) {
        _last_flow_timestamp = timestamp;
        return;
    }

    const uint64_t dt_us = timestamp - _last_flow_timestamp;
    _last_flow_timestamp = timestamp;

    if (dt_us < 1000 || dt_us > 500000) {
        return;
    }

    // 1. \u6062\u590d Y \u8f74\u4e3a\u6b63\u53f7\uff08\u79fb\u9664\u4e4b\u524d\u7684\u8d1f\u53f7\uff09\uff0c\u89e3\u51b3\u5411 -Y \u6f02\u79fb\u7684\u6b63\u53cd\u9988\u95ee\u9898
    // 2. \u5c06\u6bd4\u4f8b\u7cfb\u6570\u8c03\u6574\u4e3a\u66f4\u63a5\u8fd1 PMW3901 \u771f\u5b9e\u7126\u8ddd\u7684 0.0025f
    constexpr float MATEK_FLOW_SCALE = 0.0021f;

    sensor_optical_flow_s report{};
    report.timestamp_sample = timestamp;
    report.timestamp = hrt_absolute_time();
    report.device_id = 0;
    report.pixel_flow[0] = -static_cast<float>(measurement.flow_x) * MATEK_FLOW_SCALE;
    report.pixel_flow[1] = -static_cast<float>(measurement.flow_y) * MATEK_FLOW_SCALE;
    report.delta_angle[0] = NAN;
    report.delta_angle[1] = NAN;
    report.delta_angle[2] = NAN;
    report.delta_angle_available = false;

    report.distance_available = (_last_range_timestamp != 0) &&
        (hrt_elapsed_time(&_last_range_timestamp) < 300000) &&
        std::isfinite(_last_distance_m);

    report.distance_m = report.distance_available ? _last_distance_m : NAN;
    report.integration_timespan_us = static_cast<uint32_t>(dt_us);
    report.quality = measurement.quality;
    report.max_flow_rate = 7.4f;
    report.min_ground_distance = 0.03f;
    report.max_ground_distance = 2.0f;

    _flow_pub.publish(report);
    ++_flow_packets;
}

// void Matek3901L0X::publish_flow(const Measurement &measurement, hrt_abstime timestamp)
// {
//     // Provisional conversion retained from the previous driver implementation.
//     // The INAV sensor message struct only defines motionX/motionY as int32_t;
//     // it does NOT specify physical units or scale. Verify against the exact
//     // Matek firmware/protocol before enabling EKF2 fusion. First packet sets timing.
//     if (_last_flow_timestamp == 0 || timestamp <= _last_flow_timestamp) {
//     _last_flow_timestamp = timestamp;
//     return;
//     }

//     const uint64_t dt_us = timestamp - _last_flow_timestamp;
//     _last_flow_timestamp = timestamp;

//     // Reject only clearly invalid intervals.
//     // Allow larger intervals temporarily for diagnosis.
//     if (dt_us < 1000 || dt_us > 500000) {
//         return;
//     }

//     constexpr float DEG_TO_RAD = 0.01745329251994329577f;

//     // Axis signs and the provisional degree-to-radian scale are unverified.
//     // Do not enable EKF2 fusion until scale/sign are established on a test stand.
//     sensor_optical_flow_s report{};
//     report.timestamp_sample = timestamp;
//     report.timestamp = hrt_absolute_time();
//     report.device_id = 0; // UART-only sensor has no stable device ID in MSP.
//     report.pixel_flow[0] = static_cast<float>(measurement.flow_x) * DEG_TO_RAD;
//     report.pixel_flow[1] = static_cast<float>(measurement.flow_y) * DEG_TO_RAD;
//     report.delta_angle[0] = NAN;
//     report.delta_angle[1] = NAN;
//     report.delta_angle[2] = NAN;
//     report.delta_angle_available = false;

//     report.distance_available = (_last_range_timestamp != 0) &&
//         (hrt_elapsed_time(&_last_range_timestamp) < 300000) &&
//         std::isfinite(_last_distance_m);

//     report.distance_m = report.distance_available ? _last_distance_m : NAN;
//     report.integration_timespan_us = static_cast<uint32_t>(dt_us);
//     report.quality = measurement.quality;
//     report.max_flow_rate = 7.4f;
//     report.min_ground_distance = 0.08f;
//     report.max_ground_distance = 2.0f;

//     _flow_pub.publish(report);
//     ++_flow_packets;
// }

void Matek3901L0X::publish_range(const Measurement &measurement, hrt_abstime timestamp)
{
    // Quality threshold retained from the prior driver implementation; verify
    // against the exact sensor firmware before relying on range measurements.
    if (measurement.quality == 0 || measurement.distance_mm < 30 ||
        measurement.distance_mm > 2000) {
        _last_distance_m = NAN;
        _last_distance_quality = measurement.quality;
        _last_range_timestamp = timestamp;
        return;
    }

    const float distance_m = static_cast<float>(measurement.distance_mm) * 0.001f;

    distance_sensor_s report{};
    report.timestamp = timestamp;
    report.device_id = 0;
    report.min_distance = 0.08f;
    report.max_distance = 2.0f;
    report.current_distance = distance_m;
    report.variance = 0.f; // unknown variance
    report.signal_quality = static_cast<int8_t>(
        (static_cast<uint16_t>(measurement.quality) * 100u) / 255u);
    report.type = distance_sensor_s::MAV_DISTANCE_SENSOR_LASER;
    report.h_fov = 0.471239f; // Provisional 27-degree FOV; verify sensor specification.
    report.v_fov = 0.471239f;
    report.q[0] = 1.f;
    report.q[1] = 0.f;
    report.q[2] = 0.f;
    report.q[3] = 0.f;
    report.orientation = distance_sensor_s::ROTATION_DOWNWARD_FACING;
    report.mode = distance_sensor_s::MODE_ENABLED;

    _distance_pub.publish(report);

    _last_distance_m = distance_m;
    _last_distance_quality = measurement.quality;
    _last_range_timestamp = timestamp;
    ++_range_packets;
}

void Matek3901L0X::Run()
{
    // All fd operations are intentionally confined to this WorkQueue context.
    if (__atomic_load_n(&_stop_requested, __ATOMIC_ACQUIRE)) {
        if (_fd >= 0) {
            const int fd_to_close = _fd;
            _fd = -1;

            if (::close(fd_to_close) != 0) {
                PX4_WARN("close UART fd=%d failed (%d)", fd_to_close, errno);
            } else {
                PX4_INFO("closed UART %s", _port);
            }
        }

        __atomic_store_n(&_worker_stopped, true, __ATOMIC_RELEASE);
        return; // Do not reschedule after stop.
    }

    // Open in Run(), not in the CLI task. This ensures subsequent read/fcntl/
    // close calls use the same NuttX task-group file descriptor table.
    if (_fd < 0) {
        _fd = ::open(_port, O_RDONLY | O_NOCTTY | O_NONBLOCK);

        if (_fd < 0) {
            const int open_errno = errno;
            _last_read_errno = open_errno;
            ++_read_errors;
            perf_count(_comms_errors);
            PX4_ERR("open %s failed (%d: %s)", _port, open_errno, strerror(open_errno));
            ScheduleDelayed(100000);
            return;
        }

        if (!configure_uart()) {
            const int config_errno = errno;
            const int fd_to_close = _fd;
            _fd = -1;
            ::close(fd_to_close);
            _last_read_errno = config_errno;
            ++_read_errors;
            perf_count(_comms_errors);
            ScheduleDelayed(100000);
            return;
        }

        PX4_INFO("opened %s at 115200 8N1 in Run(), fd=%d", _port, _fd);
    }

    perf_begin(_sample_perf);

    const int fd_flags = ::fcntl(_fd, F_GETFL);

    if (fd_flags < 0) {
        const int fd_errno = errno;
        _last_fd_check_errno = fd_errno;
        _last_fd_flags = -1;
        ++_read_errors;
        _last_read_errno = fd_errno;
        perf_count(_comms_errors);
        perf_end(_sample_perf);
        ScheduleDelayed(100000);
        return;
    }

    _last_fd_check_errno = 0;
    _last_fd_flags = fd_flags;

    uint8_t buffer[128];
    bool got_data = false;

    while (true) {
        const ssize_t n = ::read(_fd, buffer, sizeof(buffer));

        if (n > 0) {
            got_data = true;
            _bytes_received += static_cast<uint32_t>(n);
            const hrt_abstime timestamp = hrt_absolute_time();
            _last_read_timestamp = timestamp;

            for (ssize_t i = 0; i < n; ++i) {
                process_byte(buffer[i], timestamp);
            }

        } else if (n == 0) {
            ++_empty_reads;
            break;

        } else {
            const int read_errno = errno; // Capture before any other calls.

            if (read_errno == EINTR) {
                continue;
            }

            if (read_errno == EAGAIN
#if EWOULDBLOCK != EAGAIN
                || read_errno == EWOULDBLOCK
#endif
               ) {
                ++_empty_reads;
                break;
            }

            ++_read_errors;
            _last_read_errno = read_errno;
            perf_count(_comms_errors);
            break;
        }
    }

    perf_end(_sample_perf);
    ScheduleDelayed(got_data ? 1000 : 2000);
}

void Matek3901L0X::print_info() const
{
    PX4_INFO("port: %s", _port);
    PX4_INFO("worker stopped: %s", __atomic_load_n(&_worker_stopped, __ATOMIC_ACQUIRE) ? "yes" : "no");

    PX4_INFO("flow packets: %lu, range packets: %lu",
             (unsigned long)_flow_packets,
             (unsigned long)_range_packets);

    PX4_INFO("bytes received: %lu",
             (unsigned long)_bytes_received);

    PX4_INFO("empty reads: %lu",
             (unsigned long)_empty_reads);

    PX4_INFO("read errors: %lu", (unsigned long)_read_errors);
    PX4_INFO("MSPv2 sensor frames: %lu, CRC errors: %lu, malformed: %lu",
             (unsigned long)_parser.valid_sensor_frames(),
             (unsigned long)_parser.crc_errors(),
             (unsigned long)_parser.malformed_frames());

    PX4_INFO("last read errno: %d (%s)",
             _last_read_errno,
             _last_read_errno != 0 ? strerror(_last_read_errno) : "none");

    PX4_INFO("fd flags: %d, fcntl errno: %d (%s)",
             _last_fd_flags,
             _last_fd_check_errno,
             _last_fd_check_errno != 0 ? strerror(_last_fd_check_errno) : "none");

    PX4_INFO("last range: %.3f m, quality: %u",
             static_cast<double>(_last_distance_m),
             _last_distance_quality);

    perf_print_counter(_sample_perf);
    perf_print_counter(_comms_errors);
}

namespace matek_3901_l0x
{
static Matek3901L0X *g_dev{nullptr};

static int start(const char *port)
{
    if (g_dev != nullptr) {
        PX4_WARN("already running");
        return PX4_ERROR;
    }

    g_dev = new Matek3901L0X(port);

    if (g_dev == nullptr || g_dev->init() != PX4_OK) {
        delete g_dev;
        g_dev = nullptr;
        return PX4_ERROR;
    }

    return PX4_OK;
}

static int stop()
{
    if (g_dev == nullptr) {
        PX4_WARN("not running");
        return PX4_ERROR;
    }

    // Ask the WorkQueue callback to close the UART in the same context that
    // opened it. Never close its fd directly from the CLI task.
    g_dev->request_stop();

    // Run() is non-blocking and should acknowledge promptly. Keep the object
    // alive until that acknowledgement arrives, otherwise a queued callback
    // could access freed memory.
    constexpr unsigned max_wait_ms = 5000;

    for (unsigned waited_ms = 0; waited_ms < max_wait_ms; ++waited_ms) {
        if (g_dev->worker_stopped()) {
            delete g_dev;
            g_dev = nullptr;
            PX4_INFO("driver stopped");
            return PX4_OK;
        }

        ::usleep(1000);
    }

    PX4_ERR("timeout waiting for WorkQueue to close UART; driver object kept alive");
    return PX4_ERROR;
}

static int info()
{
    if (g_dev == nullptr) {
        PX4_WARN("not running");
        return PX4_ERROR;
    }

    g_dev->print_info();
    return PX4_OK;
}

static void usage()
{
    PRINT_MODULE_DESCRIPTION(
        R"DESCR_STR(
Serial MSP driver for Matek 3901-L0X optical flow and laser rangefinder.
The device uses 115200 baud, 8 data bits, no parity, 1 stop bit.
)DESCR_STR");

    PRINT_MODULE_USAGE_NAME("matek_3901_l0x", "driver");
    PRINT_MODULE_USAGE_SUBCATEGORY("optical_flow");
    PRINT_MODULE_USAGE_COMMAND_DESCR("start", "Start driver");
    PRINT_MODULE_USAGE_PARAM_STRING('d', "/dev/ttySx", "device", "Serial device", false);
    PRINT_MODULE_USAGE_COMMAND_DESCR("stop", "Stop driver");
    PRINT_MODULE_USAGE_COMMAND_DESCR("info", "Print driver information");
}
} // namespace matek_3901_l0x

extern "C" __EXPORT int matek_3901_l0x_main(int argc, char *argv[])
{
    int ch;
    const char *device_path = nullptr;
    int myoptind = 1;
    const char *myoptarg = nullptr;

    while ((ch = px4_getopt(argc, argv, "d:", &myoptind, &myoptarg)) != EOF) {
        if (ch == 'd') {
            device_path = myoptarg;

        } else {
            matek_3901_l0x::usage();
            return PX4_ERROR;
        }
    }

    if (myoptind >= argc) {
        matek_3901_l0x::usage();
        return PX4_ERROR;
    }

    const char *verb = argv[myoptind];

    if (!strcmp(verb, "start")) {
        if (device_path == nullptr) {
            PX4_ERR("missing -d <serial_device>");
            return PX4_ERROR;
        }

        return matek_3901_l0x::start(device_path);

    } else if (!strcmp(verb, "stop")) {
        return matek_3901_l0x::stop();

    } else if (!strcmp(verb, "info") || !strcmp(verb, "status")) {
        return matek_3901_l0x::info();
    }

    matek_3901_l0x::usage();
    return PX4_ERROR;
}

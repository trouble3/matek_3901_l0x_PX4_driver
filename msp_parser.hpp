/****************************************************************************
 * Matek 3901-L0X native MSPv2 sensor-frame parser.
 *
 * Wire format follows the INAV native MSPv2 parser:
 * '$' 'X' '<' flags cmd_lo cmd_hi size_lo size_hi payload crc8
 *
 * CRC: CRC8-DVB-S2, polynomial 0xD5, initial value 0.
 ****************************************************************************/
#pragma once

#include <cstdint>

namespace matek_3901_l0x
{

enum class MessageType : uint8_t {
    None = 0,
    Range,
    Flow
};

struct Measurement {
    MessageType type{MessageType::None};
    uint8_t quality{0};
    int32_t distance_mm{0};
    int32_t flow_x{0};
    int32_t flow_y{0};
};

class MspParser
{
public:
    bool consume(uint8_t byte, Measurement &out);
    void reset();

    uint32_t crc_errors() const { return _crc_errors; }
    uint32_t malformed_frames() const { return _malformed_frames; }
    uint32_t valid_sensor_frames() const { return _valid_sensor_frames; }

private:
    enum class State : uint8_t {
        SyncDollar,
        SyncX,
        Direction,
        Flags,
        CommandLow,
        CommandHigh,
        SizeLow,
        SizeHigh,
        Payload,
        Checksum
    };

    static constexpr uint16_t MSP2_SENSOR_RANGEFINDER = 0x1F01;
    static constexpr uint16_t MSP2_SENSOR_OPTIC_FLOW = 0x1F02;
    static constexpr uint16_t MAX_PAYLOAD_SIZE = 64;

    State _state{State::SyncDollar};
    uint8_t _flags{0};
    uint8_t _command_low{0};
    uint16_t _command{0};
    uint16_t _length{0};
    uint16_t _payload_index{0};
    uint8_t _checksum{0};
    uint8_t _payload[MAX_PAYLOAD_SIZE]{};

    uint32_t _crc_errors{0};
    uint32_t _malformed_frames{0};
    uint32_t _valid_sensor_frames{0};

    void add_crc(uint8_t value);
    static uint32_t read_u32_le(const uint8_t *p);
    static int32_t read_i32_le(const uint8_t *p);
    void reset_frame();
};

} // namespace matek_3901_l0x

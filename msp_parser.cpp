#include "msp_parser.hpp"

#include <cstring>

namespace matek_3901_l0x
{

void MspParser::reset_frame()
{
    _state = State::SyncDollar;
    _flags = 0;
    _command_low = 0;
    _command = 0;
    _length = 0;
    _payload_index = 0;
    _checksum = 0;
}

void MspParser::reset()
{
    // Reset parser state but retain diagnostic counters.
    reset_frame();
}

void MspParser::add_crc(uint8_t value)
{
    // CRC-8/DVB-S2: poly=0xD5, init=0x00, refin=false, refout=false, xorout=0.
    _checksum ^= value;

    for (unsigned bit = 0; bit < 8; ++bit) {
        if ((_checksum & 0x80u) != 0u) {
            _checksum = static_cast<uint8_t>((_checksum << 1) ^ 0xD5u);
        } else {
            _checksum = static_cast<uint8_t>(_checksum << 1);
        }
    }
}

uint32_t MspParser::read_u32_le(const uint8_t *p)
{
    return static_cast<uint32_t>(p[0])
           | (static_cast<uint32_t>(p[1]) << 8)
           | (static_cast<uint32_t>(p[2]) << 16)
           | (static_cast<uint32_t>(p[3]) << 24);
}

int32_t MspParser::read_i32_le(const uint8_t *p)
{
    const uint32_t raw = read_u32_le(p);
    int32_t value{};
    static_assert(sizeof(value) == sizeof(raw), "32-bit int required");
    std::memcpy(&value, &raw, sizeof(value));
    return value;
}

bool MspParser::consume(uint8_t byte, Measurement &out)
{
    out = {};

    switch (_state) {
    case State::SyncDollar:
        if (byte == '$') {
            _state = State::SyncX;
        }
        break;

    case State::SyncX:
        if (byte == 'X') {
            _state = State::Direction;
        } else if (byte == '$') {
            _state = State::SyncX;
        } else {
            _state = State::SyncDollar;
        }
        break;

    case State::Direction:
        if (byte == '<') {
            _checksum = 0;
            _state = State::Flags;
        } else if (byte == '$') {
            _state = State::SyncX;
        } else {
            _state = State::SyncDollar;
        }
        break;

    case State::Flags:
        _flags = byte;
        add_crc(byte);
        _state = State::CommandLow;
        break;

    case State::CommandLow:
        _command_low = byte;
        add_crc(byte);
        _state = State::CommandHigh;
        break;

    case State::CommandHigh:
        _command = static_cast<uint16_t>(_command_low)
                   | (static_cast<uint16_t>(byte) << 8);
        add_crc(byte);
        _state = State::SizeLow;
        break;

    case State::SizeLow:
        _length = byte;
        add_crc(byte);
        _state = State::SizeHigh;
        break;

    case State::SizeHigh:
        _length |= static_cast<uint16_t>(byte) << 8;
        add_crc(byte);
        _payload_index = 0;

        if (_length > MAX_PAYLOAD_SIZE) {
            ++_malformed_frames;
            reset_frame();
        } else {
            _state = (_length == 0) ? State::Checksum : State::Payload;
        }
        break;

    case State::Payload:
        _payload[_payload_index++] = byte;
        add_crc(byte);

        if (_payload_index >= _length) {
            _state = State::Checksum;
        }
        break;

    case State::Checksum:
        if (byte != _checksum) {
            ++_crc_errors;
            reset_frame();
            break;
        }

        // CRC is valid. Only decode the two sensor message IDs this driver uses.
        if (_command == MSP2_SENSOR_RANGEFINDER) {
            if (_length != 5) {
                ++_malformed_frames;
                reset_frame();
                break;
            }

            out.type = MessageType::Range;
            out.quality = _payload[0];
            out.distance_mm = read_i32_le(&_payload[1]);

        } else if (_command == MSP2_SENSOR_OPTIC_FLOW) {
            if (_length != 9) {
                ++_malformed_frames;
                reset_frame();
                break;
            }

            out.type = MessageType::Flow;
            out.quality = _payload[0];
            // INAV msp_protocol_v2_sensor_msg.h: motionX precedes motionY.
            out.flow_x = read_i32_le(&_payload[1]);
            out.flow_y = read_i32_le(&_payload[5]);

        } else {
            // Valid MSPv2 frame, but not a sensor command handled by this driver.
            reset_frame();
            break;
        }

        ++_valid_sensor_frames;
        reset_frame();
        return true;
    }

    return false;
}

} // namespace matek_3901_l0x

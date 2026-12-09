#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace iot {

enum class MsgType : std::uint8_t {
    Telemetry = 0x01,
    Heartbeat = 0x02,
    Ack = 0x03
};

struct TelemetrySample {
    std::uint32_t timestamp_ms = 0;
    std::int16_t temp_centi_c = 0;      // e.g. 2534 -> 25.34 C
    std::uint16_t humidity_centi = 0;   // e.g. 6120 -> 61.20 %
    std::uint16_t battery_mv = 0;       // e.g. 3750 -> 3.750 V
};

struct DecodedFrame {
    std::uint8_t version = 0;
    MsgType type = MsgType::Telemetry;
    std::uint16_t seq_num = 0;
    std::array<std::uint8_t, 64> payload{};
    std::uint16_t payload_len = 0;
};

namespace protocol {

inline constexpr std::uint16_t kMagic = 0xAA55;
inline constexpr std::uint8_t kVersion = 0x01;
inline constexpr std::size_t kHeaderSize = 8;   // Magic(2) + Ver(1) + Type(1) + Seq(2) + Len(2)
inline constexpr std::size_t kCrcSize = 2;      // CRC16-CCITT(2)
inline constexpr std::size_t kMaxPayloadSize = 64;
inline constexpr std::size_t kMaxFrameSize = kHeaderSize + kMaxPayloadSize + kCrcSize;

inline void write_u16_be(std::uint8_t* dst, std::uint16_t val) {
    dst[0] = static_cast<std::uint8_t>((val >> 8) & 0xFF);
    dst[1] = static_cast<std::uint8_t>(val & 0xFF);
}

inline std::uint16_t read_u16_be(const std::uint8_t* src) {
    return static_cast<std::uint16_t>((static_cast<std::uint16_t>(src[0]) << 8) | src[1]);
}

inline void write_u32_be(std::uint8_t* dst, std::uint32_t val) {
    dst[0] = static_cast<std::uint8_t>((val >> 24) & 0xFF);
    dst[1] = static_cast<std::uint8_t>((val >> 16) & 0xFF);
    dst[2] = static_cast<std::uint8_t>((val >> 8) & 0xFF);
    dst[3] = static_cast<std::uint8_t>(val & 0xFF);
}

inline std::uint32_t read_u32_be(const std::uint8_t* src) {
    return (static_cast<std::uint32_t>(src[0]) << 24) |
           (static_cast<std::uint32_t>(src[1]) << 16) |
           (static_cast<std::uint32_t>(src[2]) << 8) |
           static_cast<std::uint32_t>(src[3]);
}

/// Compute CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF).
inline std::uint16_t crc16_ccitt(const std::uint8_t* data, std::size_t len) {
    std::uint16_t crc = 0xFFFF;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= static_cast<std::uint16_t>(data[i]) << 8;
        for (int bit = 0; bit < 8; ++bit) {
            if (crc & 0x8000) {
                crc = static_cast<std::uint16_t>((crc << 1) ^ 0x1021);
            } else {
                crc = static_cast<std::uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

/// Serialize a TelemetrySample into a 10-byte big-endian payload.
inline std::size_t serialize_telemetry(const TelemetrySample& sample, std::uint8_t* out_buf, std::size_t max_len) {
    if (max_len < 10) {
        return 0;
    }
    write_u32_be(out_buf, sample.timestamp_ms);
    write_u16_be(out_buf + 4, static_cast<std::uint16_t>(sample.temp_centi_c));
    write_u16_be(out_buf + 6, sample.humidity_centi);
    write_u16_be(out_buf + 8, sample.battery_mv);
    return 10;
}

inline bool deserialize_telemetry(const std::uint8_t* payload, std::size_t len, TelemetrySample& out) {
    if (len != 10) {
        return false;
    }
    out.timestamp_ms = read_u32_be(payload);
    out.temp_centi_c = static_cast<std::int16_t>(read_u16_be(payload + 4));
    out.humidity_centi = read_u16_be(payload + 6);
    out.battery_mv = read_u16_be(payload + 8);
    return true;
}

/// Encode a binary protocol frame into `out_frame`. Returns total frame bytes or 0 on error.
inline std::size_t encode_frame(
    MsgType type,
    std::uint16_t seq_num,
    const std::uint8_t* payload,
    std::uint16_t payload_len,
    std::uint8_t* out_frame,
    std::size_t out_capacity) {
    if (payload_len > kMaxPayloadSize) {
        return 0;
    }
    const std::size_t total_len = kHeaderSize + payload_len + kCrcSize;
    if (out_capacity < total_len) {
        return 0;
    }

    write_u16_be(out_frame, kMagic);
    out_frame[2] = kVersion;
    out_frame[3] = static_cast<std::uint8_t>(type);
    write_u16_be(out_frame + 4, seq_num);
    write_u16_be(out_frame + 6, payload_len);

    if (payload_len > 0 && payload != nullptr) {
        std::memcpy(out_frame + kHeaderSize, payload, payload_len);
    }

    const std::uint16_t crc = crc16_ccitt(out_frame, kHeaderSize + payload_len);
    write_u16_be(out_frame + kHeaderSize + payload_len, crc);
    return total_len;
}

/// Decode and validate a binary frame. Returns false if magic, length, or CRC fails.
inline bool decode_frame(const std::uint8_t* frame, std::size_t frame_len, DecodedFrame& out) {
    if (frame == nullptr || frame_len < kHeaderSize + kCrcSize) {
        return false;
    }
    if (read_u16_be(frame) != kMagic) {
        return false;
    }
    const std::uint8_t version = frame[2];
    if (version != kVersion) {
        return false;
    }

    const std::uint16_t payload_len = read_u16_be(frame + 6);
    if (payload_len > kMaxPayloadSize) {
        return false;
    }
    if (frame_len != kHeaderSize + payload_len + kCrcSize) {
        return false;
    }

    const std::uint16_t expected_crc = crc16_ccitt(frame, kHeaderSize + payload_len);
    const std::uint16_t actual_crc = read_u16_be(frame + kHeaderSize + payload_len);
    if (expected_crc != actual_crc) {
        return false;
    }

    out.version = version;
    out.type = static_cast<MsgType>(frame[3]);
    out.seq_num = read_u16_be(frame + 4);
    out.payload_len = payload_len;
    if (payload_len > 0) {
        std::memcpy(out.payload.data(), frame + kHeaderSize, payload_len);
    }
    return true;
}

}  // namespace protocol
}  // namespace iot

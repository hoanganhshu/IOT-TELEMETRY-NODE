#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace iot {

/**
 * @brief Consistent Overhead Byte Stuffing (COBS) codec and stateful byte-stream framer.
 *
 * Eliminates 0x00 bytes from encoded payloads so 0x00 acts as an unambiguous
 * packet delimiter over UART / RS-485 / serial links, even with fragmented reads.
 */
namespace cobs {

/// Encode `in_len` bytes into `out_buf` (excluding trailing 0x00 delimiter).
/// Returns encoded length, or 0 if output buffer is too small.
inline std::size_t encode(
    const std::uint8_t* in_buf,
    std::size_t in_len,
    std::uint8_t* out_buf,
    std::size_t out_capacity) {
    if (in_buf == nullptr && in_len > 0) {
        return 0;
    }
    const std::size_t worst_case = in_len + (in_len / 254) + 2;
    if (out_capacity < worst_case) {
        return 0;
    }

    std::size_t read_idx = 0;
    std::size_t write_idx = 1;
    std::size_t code_idx = 0;
    std::uint8_t code = 1;

    while (read_idx < in_len) {
        if (in_buf[read_idx] == 0x00) {
            out_buf[code_idx] = code;
            code = 1;
            code_idx = write_idx++;
            ++read_idx;
        } else {
            out_buf[write_idx++] = in_buf[read_idx++];
            ++code;
            if (code == 0xFF) {
                out_buf[code_idx] = code;
                code = 1;
                code_idx = write_idx++;
            }
        }
    }
    out_buf[code_idx] = code;
    return write_idx;
}

/// Decode a single COBS block (without 0x00 delimiter). Returns decoded bytes or 0 on error.
inline std::size_t decode(
    const std::uint8_t* in_buf,
    std::size_t in_len,
    std::uint8_t* out_buf,
    std::size_t out_capacity) {
    if (in_buf == nullptr || in_len == 0) {
        return 0;
    }

    std::size_t read_idx = 0;
    std::size_t write_idx = 0;

    while (read_idx < in_len) {
        const std::uint8_t code = in_buf[read_idx++];
        if (code == 0x00) {
            return 0;
        }
        const std::size_t copy_len = static_cast<std::size_t>(code) - 1;
        if (read_idx + copy_len > in_len) {
            return 0;
        }
        if (write_idx + copy_len > out_capacity) {
            return 0;
        }
        for (std::size_t i = 0; i < copy_len; ++i) {
            if (in_buf[read_idx] == 0x00) {
                return 0;
            }
            out_buf[write_idx++] = in_buf[read_idx++];
        }
        if (code < 0xFF && read_idx < in_len) {
            if (write_idx >= out_capacity) {
                return 0;
            }
            out_buf[write_idx++] = 0x00;
        }
    }
    return write_idx;
}

}  // namespace cobs

/**
 * @brief Stateful byte-stream decoder that extracts complete frames delimited by 0x00.
 */
template <std::size_t MaxEncodedSize = 256>
class CobsStreamDecoder {
public:
    /// Feed one raw byte from UART/serial. Returns decoded length (>0) when a full frame arrives.
    template <std::size_t OutCap>
    std::size_t feed_byte(std::uint8_t byte, std::array<std::uint8_t, OutCap>& out_frame) {
        if (byte == 0x00) {
            if (overflow_) {
                reset();
                return 0;
            }
            if (len_ == 0) {
                return 0;  // empty delimiter
            }
            const std::size_t decoded_len = cobs::decode(buf_.data(), len_, out_frame.data(), OutCap);
            len_ = 0;
            return decoded_len;
        }

        if (overflow_) {
            return 0;
        }
        if (len_ >= MaxEncodedSize) {
            overflow_ = true;
            ++overflow_errors_;
            return 0;
        }
        buf_[len_++] = byte;
        return 0;
    }

    void reset() noexcept {
        len_ = 0;
        overflow_ = false;
    }

    std::size_t overflow_errors() const noexcept { return overflow_errors_; }

private:
    std::array<std::uint8_t, MaxEncodedSize> buf_{};
    std::size_t len_ = 0;
    bool overflow_ = false;
    std::size_t overflow_errors_ = 0;
};

}  // namespace iot

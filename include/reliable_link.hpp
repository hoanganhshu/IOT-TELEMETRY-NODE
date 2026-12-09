#pragma once

#include "binary_protocol.hpp"
#include "telemetry_node.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace iot {

/// Bidirectional link interface supporting ACK reception for Stop-and-Wait ARQ.
class IAckCapableTransport : public INetworkTransport {
public:
    virtual bool wait_for_ack(std::uint16_t expected_seq, std::uint32_t timeout_ms) = 0;
};

struct LinkStats {
    std::uint32_t tx_attempts = 0;
    std::uint32_t acks_received = 0;
    std::uint32_t retransmissions = 0;
    std::uint32_t tx_failures = 0;
};

/**
 * @brief Stop-and-Wait ARQ reliable link layer with bounded retries.
 */
class ReliableLink {
public:
    explicit ReliableLink(
        IAckCapableTransport& transport,
        std::uint8_t max_retries = 3,
        std::uint32_t ack_timeout_ms = 100)
        : transport_(transport), max_retries_(max_retries), ack_timeout_ms_(ack_timeout_ms) {}

    bool send_reliable(std::uint16_t seq_num, const std::uint8_t* frame, std::size_t frame_len) {
        if (!transport_.is_connected()) {
            return false;
        }

        for (std::uint8_t attempt = 0; attempt <= max_retries_; ++attempt) {
            ++stats_.tx_attempts;
            if (attempt > 0) {
                ++stats_.retransmissions;
            }

            if (!transport_.send_bytes(frame, frame_len)) {
                continue;
            }

            if (transport_.wait_for_ack(seq_num, ack_timeout_ms_)) {
                ++stats_.acks_received;
                return true;
            }
        }

        ++stats_.tx_failures;
        return false;
    }

    LinkStats stats() const noexcept { return stats_; }

private:
    IAckCapableTransport& transport_;
    std::uint8_t max_retries_;
    std::uint32_t ack_timeout_ms_;
    LinkStats stats_{};
};

}  // namespace iot

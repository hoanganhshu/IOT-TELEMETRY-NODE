#pragma once

#include "binary_protocol.hpp"
#include "moving_average.hpp"
#include "ring_buffer.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>

namespace iot {

/// Abstract sensor interface (e.g. I2C/SPI driver on ESP32/STM32 or mock in tests).
class ISensorDriver {
public:
    virtual ~ISensorDriver() = default;
    virtual bool read_sample(TelemetrySample& out_sample) = 0;
};

/// Abstract network transport interface (e.g. MQTT/TCP socket or mock in tests).
class INetworkTransport {
public:
    virtual ~INetworkTransport() = default;
    virtual bool is_connected() const = 0;
    virtual bool send_bytes(const std::uint8_t* data, std::size_t len) = 0;
};

struct NodeStats {
    std::uint32_t samples_acquired = 0;
    std::uint32_t sensor_errors = 0;
    std::uint32_t frames_sent = 0;
    std::uint32_t frames_buffered_offline = 0;
    std::uint32_t frames_dropped_overflow = 0;
};

/**
 * @brief Multi-stage telemetry node pipeline:
 *  1. Sample acquisition -> 2. Moving-average filtering -> 3. Static RingBuffer -> 4. Binary frame TX.
 *
 * Thread-safe so acquisition, processing, and network tasks can run concurrently
 * (e.g. across FreeRTOS tasks or std::thread workers).
 */
template <std::size_t QueueCapacity = 32, std::size_t FilterWindow = 4>
class TelemetryNode {
public:
    TelemetryNode(ISensorDriver& sensor, INetworkTransport& transport)
        : sensor_(sensor), transport_(transport) {}

    /// Stage 1 & 2: Acquire a raw sample, smooth temp/humidity, and enqueue into the RingBuffer.
    bool acquire_and_enqueue() {
        TelemetrySample raw{};
        if (!sensor_.read_sample(raw)) {
            std::lock_guard<std::mutex> lock(mutex_);
            ++stats_.sensor_errors;
            return false;
        }

        std::lock_guard<std::mutex> lock(mutex_);
        const double avg_temp = temp_filter_.update(raw.temp_centi_c);
        const double avg_hum = hum_filter_.update(raw.humidity_centi);

        TelemetrySample filtered = raw;
        filtered.temp_centi_c = static_cast<std::int16_t>(avg_temp);
        filtered.humidity_centi = static_cast<std::uint16_t>(avg_hum);

        ++stats_.samples_acquired;
        if (queue_.full()) {
            ++stats_.frames_dropped_overflow;
            queue_.push_overwrite(filtered);
        } else {
            queue_.push(filtered);
        }
        return true;
    }

    /// Stage 3 & 4: Flush queued samples as binary frames when transport is connected.
    std::size_t flush_network(std::size_t max_frames = 8) {
        std::size_t sent_count = 0;
        for (std::size_t i = 0; i < max_frames; ++i) {
            TelemetrySample sample{};
            std::uint16_t seq = 0;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (queue_.empty()) {
                    break;
                }
                if (!transport_.is_connected()) {
                    stats_.frames_buffered_offline = static_cast<std::uint32_t>(queue_.size());
                    break;
                }
                if (!queue_.peek().has_value()) {
                    break;
                }
                sample = *queue_.peek();
                seq = next_seq_;
            }

            std::array<std::uint8_t, 16> payload{};
            const std::size_t payload_len =
                protocol::serialize_telemetry(sample, payload.data(), payload.size());
            std::array<std::uint8_t, protocol::kMaxFrameSize> frame{};
            const std::size_t frame_len = protocol::encode_frame(
                MsgType::Telemetry,
                seq,
                payload.data(),
                static_cast<std::uint16_t>(payload_len),
                frame.data(),
                frame.size());

            if (frame_len == 0 || !transport_.send_bytes(frame.data(), frame_len)) {
                std::lock_guard<std::mutex> lock(mutex_);
                stats_.frames_buffered_offline = static_cast<std::uint32_t>(queue_.size());
                break;
            }

            {
                std::lock_guard<std::mutex> lock(mutex_);
                TelemetrySample discarded{};
                queue_.pop(discarded);
                ++next_seq_;
                ++stats_.frames_sent;
                stats_.frames_buffered_offline = static_cast<std::uint32_t>(queue_.size());
            }
            ++sent_count;
        }
        return sent_count;
    }

    std::size_t pending_count() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.size();
    }

    NodeStats stats() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return stats_;
    }

private:
    ISensorDriver& sensor_;
    INetworkTransport& transport_;

    mutable std::mutex mutex_;
    RingBuffer<TelemetrySample, QueueCapacity> queue_;
    MovingAverageFilter<std::int16_t, FilterWindow> temp_filter_;
    MovingAverageFilter<std::uint16_t, FilterWindow> hum_filter_;
    std::uint16_t next_seq_ = 1;
    NodeStats stats_{};
};

}  // namespace iot

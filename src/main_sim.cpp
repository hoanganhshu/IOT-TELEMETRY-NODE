#include "cobs_framer.hpp"
#include "task_scheduler.hpp"
#include "telemetry_node.hpp"
#include "watchdog.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <iostream>

namespace {

class SimulatedI2CSensor : public iot::ISensorDriver {
public:
    bool read_sample(iot::TelemetrySample& out_sample) override {
        ++tick_;
        out_sample.timestamp_ms = tick_ * 50;
        out_sample.temp_centi_c = static_cast<std::int16_t>(2500 + (tick_ % 5) * 15);
        out_sample.humidity_centi = static_cast<std::uint16_t>(6000 + (tick_ % 4) * 25);
        out_sample.battery_mv = 3780;
        return true;
    }

private:
    std::uint32_t tick_ = 0;
};

/// Simulates a serial/UART link using COBS byte-stuffing over a fragmented stream.
class SimulatedCobsSerialTransport : public iot::INetworkTransport {
public:
    void set_connected(bool state) { connected_.store(state); }
    bool is_connected() const override { return connected_.load(); }

    bool send_bytes(const std::uint8_t* data, std::size_t len) override {
        if (!is_connected()) {
            return false;
        }
        std::array<std::uint8_t, 128> cobs_buf{};
        const std::size_t enc_len = iot::cobs::encode(data, len, cobs_buf.data(), cobs_buf.size());
        if (enc_len == 0) {
            return false;
        }

        // Receiver side feeds bytes one by one (simulating UART ISR RX)
        std::array<std::uint8_t, 128> rx_frame{};
        for (std::size_t i = 0; i < enc_len; ++i) {
            decoder_.feed_byte(cobs_buf[i], rx_frame);
        }
        const std::size_t rx_len = decoder_.feed_byte(0x00, rx_frame);
        if (rx_len == 0) {
            return false;
        }

        iot::DecodedFrame frame{};
        if (!iot::protocol::decode_frame(rx_frame.data(), rx_len, frame)) {
            return false;
        }
        iot::TelemetrySample sample{};
        if (!iot::protocol::deserialize_telemetry(frame.payload.data(), frame.payload_len, sample)) {
            return false;
        }
        std::cout << "[COBS-TX] seq=" << frame.seq_num
                  << " ts=" << sample.timestamp_ms << "ms"
                  << " temp=" << (sample.temp_centi_c / 100.0) << "C"
                  << " hum=" << (sample.humidity_centi / 100.0) << "%\n";
        return true;
    }

private:
    std::atomic<bool> connected_{true};
    iot::CobsStreamDecoder<128> decoder_;
};

}  // namespace

int main() {
    SimulatedI2CSensor sensor;
    SimulatedCobsSerialTransport transport;
    iot::TelemetryNode<16, 4> node(sensor, transport);
    iot::TaskScheduler<4> scheduler;
    iot::Watchdog<4> watchdog;

    const int wd_sensor = watchdog.register_task("SensorTask", 150, 0);
    const int wd_net = watchdog.register_task("NetworkTask", 250, 0);
    std::uint32_t now_ms = 0;

    scheduler.add_task("SensorTask", 50, 10, 5, [&]() -> std::uint32_t {
        node.acquire_and_enqueue();
        watchdog.kick(wd_sensor, now_ms);
        return 2;
    });

    scheduler.add_task("NetworkTask", 100, 20, 3, [&]() -> std::uint32_t {
        if (now_ms == 200) {
            std::cout << "[NET] Link dropped! Buffering offline...\n";
            transport.set_connected(false);
        } else if (now_ms == 400) {
            std::cout << "[NET] Link restored! Flushing offline RingBuffer...\n";
            transport.set_connected(true);
        }
        node.flush_network(8);
        watchdog.kick(wd_net, now_ms);
        return 5;
    });

    for (now_ms = 0; now_ms <= 600; now_ms += 50) {
        scheduler.step(now_ms);
        if (watchdog.check_timeouts(now_ms) > 0) {
            std::cerr << "[WD] Task timeout detected at " << now_ms << "ms\n";
        }
    }

    const iot::NodeStats stats = node.stats();
    std::cout << "\n--- Node Summary ---\n"
              << "Acquired: " << stats.samples_acquired
              << ", Sent: " << stats.frames_sent
              << ", Dropped: " << stats.frames_dropped_overflow << "\n";
    return 0;
}

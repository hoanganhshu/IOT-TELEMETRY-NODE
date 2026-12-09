#include "cobs_framer.hpp"
#include "reliable_link.hpp"
#include "task_scheduler.hpp"
#include "telemetry_node.hpp"
#include "watchdog.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <thread>
#include <vector>

namespace {

class MockSensor : public iot::ISensorDriver {
public:
    bool healthy = true;
    std::vector<iot::TelemetrySample> samples;
    std::size_t idx = 0;

    bool read_sample(iot::TelemetrySample& out_sample) override {
        if (!healthy || idx >= samples.size()) {
            return false;
        }
        out_sample = samples[idx++];
        return true;
    }
};

class MockTransport : public iot::INetworkTransport {
public:
    bool connected = true;
    bool fail_send = false;
    std::vector<std::vector<std::uint8_t>> sent_frames;

    bool is_connected() const override { return connected; }

    bool send_bytes(const std::uint8_t* data, std::size_t len) override {
        if (!connected || fail_send) {
            return false;
        }
        sent_frames.emplace_back(data, data + len);
        return true;
    }
};

class LossyAckTransport : public iot::IAckCapableTransport {
public:
    bool connected = true;
    int drop_first_n_acks = 2;
    int send_calls = 0;

    bool is_connected() const override { return connected; }

    bool send_bytes(const std::uint8_t*, std::size_t) override {
        ++send_calls;
        return connected;
    }

    bool wait_for_ack(std::uint16_t, std::uint32_t) override {
        if (drop_first_n_acks > 0) {
            --drop_first_n_acks;
            return false;
        }
        return true;
    }
};

void test_ring_buffer_fifo_and_wraparound() {
    iot::RingBuffer<int, 3> rb;
    assert(rb.empty());
    assert(!rb.full());

    assert(rb.push(10));
    assert(rb.push(20));
    assert(rb.push(30));
    assert(rb.full());
    assert(!rb.push(40));

    int out = 0;
    assert(rb.pop(out) && out == 10);
    assert(rb.push(40));
    assert(rb.full());

    assert(rb.pop(out) && out == 20);
    assert(rb.pop(out) && out == 30);
    assert(rb.pop(out) && out == 40);
    assert(rb.empty());
    assert(!rb.pop(out));

    rb.push_overwrite(1);
    rb.push_overwrite(2);
    rb.push_overwrite(3);
    rb.push_overwrite(4);
    assert(rb.size() == 3);
    assert(rb.pop(out) && out == 2);
    assert(rb.pop(out) && out == 3);
    assert(rb.pop(out) && out == 4);
    std::cout << "[PASS] test_ring_buffer_fifo_and_wraparound\n";
}

void test_moving_average_filter() {
    iot::MovingAverageFilter<int, 3> filter;
    assert(std::abs(filter.update(10) - 10.0) < 1e-6);
    assert(std::abs(filter.update(20) - 15.0) < 1e-6);
    assert(std::abs(filter.update(30) - 20.0) < 1e-6);
    assert(std::abs(filter.update(40) - 30.0) < 1e-6);
    filter.reset();
    assert(filter.count() == 0);
    std::cout << "[PASS] test_moving_average_filter\n";
}

void test_binary_protocol_roundtrip_and_corruption() {
    const std::uint8_t check_vec[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    assert(iot::protocol::crc16_ccitt(check_vec, sizeof(check_vec)) == 0x29B1);

    iot::TelemetrySample original{123456, -425, 7850, 3650};
    std::array<std::uint8_t, 16> payload{};
    const std::size_t plen = iot::protocol::serialize_telemetry(original, payload.data(), payload.size());
    assert(plen == 10);

    std::array<std::uint8_t, iot::protocol::kMaxFrameSize> frame{};
    const std::size_t flen = iot::protocol::encode_frame(
        iot::MsgType::Telemetry, 42, payload.data(), static_cast<std::uint16_t>(plen), frame.data(), frame.size());
    assert(flen == 20);

    iot::DecodedFrame decoded{};
    assert(iot::protocol::decode_frame(frame.data(), flen, decoded));
    assert(decoded.type == iot::MsgType::Telemetry);
    assert(decoded.seq_num == 42);
    assert(decoded.payload_len == 10);

    iot::TelemetrySample recovered{};
    assert(iot::protocol::deserialize_telemetry(decoded.payload.data(), decoded.payload_len, recovered));
    assert(recovered.timestamp_ms == original.timestamp_ms);
    assert(recovered.temp_centi_c == original.temp_centi_c);
    assert(recovered.humidity_centi == original.humidity_centi);
    assert(recovered.battery_mv == original.battery_mv);

    auto corrupted = frame;
    corrupted[10] ^= 0x01;
    assert(!iot::protocol::decode_frame(corrupted.data(), flen, decoded));

    auto bad_magic = frame;
    bad_magic[0] = 0x00;
    assert(!iot::protocol::decode_frame(bad_magic.data(), flen, decoded));
    assert(!iot::protocol::decode_frame(frame.data(), flen - 1, decoded));
    std::cout << "[PASS] test_binary_protocol_roundtrip_and_corruption\n";
}

void test_cobs_encode_decode_and_fragmented_stream() {
    const std::array<std::uint8_t, 7> raw = {0xAA, 0x00, 0x55, 0x00, 0x00, 0x12, 0x34};
    std::array<std::uint8_t, 32> encoded{};
    const std::size_t enc_len = iot::cobs::encode(raw.data(), raw.size(), encoded.data(), encoded.size());
    assert(enc_len == 8);

    // Ensure zero delimiter bytes never appear inside COBS payload
    for (std::size_t i = 0; i < enc_len; ++i) {
        assert(encoded[i] != 0x00);
    }

    // Feed byte-by-byte through stream decoder with leading noise delimiter 0x00
    iot::CobsStreamDecoder<64> decoder;
    std::array<std::uint8_t, 32> out{};
    assert(decoder.feed_byte(0x00, out) == 0);
    for (std::size_t i = 0; i < enc_len; ++i) {
        assert(decoder.feed_byte(encoded[i], out) == 0);
    }
    const std::size_t dec_len = decoder.feed_byte(0x00, out);
    assert(dec_len == raw.size());
    for (std::size_t i = 0; i < raw.size(); ++i) {
        assert(out[i] == raw[i]);
    }
    std::cout << "[PASS] test_cobs_encode_decode_and_fragmented_stream\n";
}

void test_reliable_link_arq_retransmission() {
    LossyAckTransport transport;
    transport.drop_first_n_acks = 2;
    iot::ReliableLink link(transport, 3, 50);

    const std::array<std::uint8_t, 4> dummy = {1, 2, 3, 4};
    assert(link.send_reliable(1, dummy.data(), dummy.size()));
    const auto stats = link.stats();
    assert(stats.tx_attempts == 3);
    assert(stats.retransmissions == 2);
    assert(stats.acks_received == 1);
    assert(stats.tx_failures == 0);

    // Exceed max retries -> fail
    transport.drop_first_n_acks = 10;
    assert(!link.send_reliable(2, dummy.data(), dummy.size()));
    assert(link.stats().tx_failures == 1);
    std::cout << "[PASS] test_reliable_link_arq_retransmission\n";
}

void test_task_scheduler_priority_and_watchdog() {
    iot::TaskScheduler<4> sched;
    std::vector<int> exec_order;

    assert(sched.add_task("low_prio", 100, 10, 1, [&]() -> std::uint32_t {
        exec_order.push_back(1);
        return 15;  // exceeds deadline 10ms -> overrun
    }));
    assert(sched.add_task("high_prio", 100, 10, 5, [&]() -> std::uint32_t {
        exec_order.push_back(5);
        return 4;
    }));

    assert(sched.step(0) == 2);
    assert(exec_order.size() == 2);
    assert(exec_order[0] == 5 && exec_order[1] == 1);
    assert(sched.find_task(0)->overrun_count == 1);
    assert(sched.find_task(1)->overrun_count == 0);

    iot::Watchdog<4> wd;
    const int t1 = wd.register_task("SensorTask", 100, 0);
    const int t2 = wd.register_task("NetworkTask", 200, 0);
    assert(wd.kick(t1, 80));
    assert(wd.check_timeouts(150) == 0);
    assert(wd.check_timeouts(220) == 2);  // both timed out (220-80=140 > 100, 220-0=220 > 200)
    assert(wd.is_timed_out(t1) && wd.is_timed_out(t2));
    std::cout << "[PASS] test_task_scheduler_priority_and_watchdog\n";
}

void test_telemetry_node_offline_buffering_and_recovery() {
    MockSensor sensor;
    sensor.samples = {
        {100, 2000, 5000, 3700},
        {200, 2200, 5200, 3700},
        {300, 2400, 5400, 3700},
        {400, 2600, 5600, 3700},
    };
    MockTransport transport;
    iot::TelemetryNode<8, 2> node(sensor, transport);

    transport.connected = false;
    assert(node.acquire_and_enqueue());
    assert(node.acquire_and_enqueue());
    assert(node.acquire_and_enqueue());
    assert(node.flush_network(8) == 0);
    assert(node.pending_count() == 3);

    transport.connected = true;
    assert(node.acquire_and_enqueue());
    const std::size_t flushed = node.flush_network(8);
    assert(flushed == 4);
    assert(node.pending_count() == 0);
    assert(transport.sent_frames.size() == 4);

    const std::vector<std::int16_t> expected_temps = {2000, 2100, 2300, 2500};
    for (std::size_t i = 0; i < 4; ++i) {
        iot::DecodedFrame df{};
        assert(iot::protocol::decode_frame(
            transport.sent_frames[i].data(), transport.sent_frames[i].size(), df));
        assert(df.seq_num == static_cast<std::uint16_t>(i + 1));

        iot::TelemetrySample s{};
        assert(iot::protocol::deserialize_telemetry(df.payload.data(), df.payload_len, s));
        assert(s.temp_centi_c == expected_temps[i]);
    }
    std::cout << "[PASS] test_telemetry_node_offline_buffering_and_recovery\n";
}

void test_multithreaded_concurrent_access() {
    MockSensor sensor;
    for (std::uint32_t i = 0; i < 50; ++i) {
        sensor.samples.push_back({i * 10, 2500, 6000, 3800});
    }
    MockTransport transport;
    iot::TelemetryNode<16, 4> node(sensor, transport);

    std::thread producer([&]() {
        for (int i = 0; i < 50; ++i) {
            node.acquire_and_enqueue();
        }
    });

    std::thread consumer([&]() {
        for (int i = 0; i < 50; ++i) {
            node.flush_network(4);
        }
    });

    producer.join();
    consumer.join();
    node.flush_network(32);

    const iot::NodeStats stats = node.stats();
    assert(stats.samples_acquired == 50);
    assert(stats.frames_sent + stats.frames_dropped_overflow == 50);
    assert(node.pending_count() == 0);
    std::cout << "[PASS] test_multithreaded_concurrent_access\n";
}

}  // namespace

int main() {
    test_ring_buffer_fifo_and_wraparound();
    test_moving_average_filter();
    test_binary_protocol_roundtrip_and_corruption();
    test_cobs_encode_decode_and_fragmented_stream();
    test_reliable_link_arq_retransmission();
    test_task_scheduler_priority_and_watchdog();
    test_telemetry_node_offline_buffering_and_recovery();
    test_multithreaded_concurrent_access();
    std::cout << "\nAll Project 1 (iot-telemetry-node) tests passed!\n";
    return 0;
}

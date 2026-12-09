# Real-Time Multi-Tasking IoT Telemetry Node (C++17 / FreeRTOS)

A deterministic, zero-heap-allocation embedded telemetry pipeline written in **C++17**, designed for **ESP32 FreeRTOS** and host-side multi-threaded simulation & testing.

## Architecture
- **`RingBuffer<T, Capacity>`** (`include/ring_buffer.hpp`): Static circular buffer (`std::array`) for deterministic memory usage and offline buffering during network outages.
- **`MovingAverageFilter<T, WindowSize>`** (`include/moving_average.hpp`): Sliding-window sensor smoothing without dynamic allocation.
- **`BinaryProtocol`** (`include/binary_protocol.hpp`): Compact big-endian binary framing (`0xAA55` magic, version, message type, sequence number, payload length, CRC16-CCITT).
- **`TelemetryNode`** (`include/telemetry_node.hpp`): Thread-safe orchestrator decoupling sensor acquisition, filtering, buffering, and network transmission.
- **ESP32 FreeRTOS Firmware** (`firmware/esp32_freertos_main.cpp` + `platformio.ini`): Ready for dual-core ESP32 / Wokwi simulation.

## Build & Run Tests
### Windows (MSVC)
```bat
build_and_test.bat
```

### Linux / WSL (g++)
```bash
g++ -std=c++17 -Wall -Wextra -pthread -Iinclude tests/test_telemetry_node.cpp -o test_telemetry_node && ./test_telemetry_node
g++ -std=c++17 -Wall -Wextra -pthread -Iinclude src/main_sim.cpp -o telemetry_sim && ./telemetry_sim
```

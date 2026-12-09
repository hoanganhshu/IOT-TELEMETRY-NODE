cmake_minimum_required(VERSION 3.16)
project(iot_telemetry_node LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(telemetry_sim src/main_sim.cpp)
add_executable(test_telemetry_node tests/test_telemetry_node.cpp)

enable_testing()
add_test(NAME TelemetryNodeTests COMMAND test_telemetry_node)

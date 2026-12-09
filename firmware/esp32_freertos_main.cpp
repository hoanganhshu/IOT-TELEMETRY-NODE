#include "telemetry_node.hpp"

#ifdef ARDUINO
#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// ESP32 FreeRTOS firmware entrypoint using the shared zero-heap core headers.
namespace {

class Esp32SensorDriver : public iot::ISensorDriver {
public:
    bool read_sample(iot::TelemetrySample& out_sample) override {
        // Replace with real I2C/SPI read (e.g., DHT22 / BME280 / MPU6050)
        out_sample.timestamp_ms = millis();
        out_sample.temp_centi_c = 2550;
        out_sample.humidity_centi = 6200;
        out_sample.battery_mv = 3750;
        return true;
    }
};

class Esp32MqttTransport : public iot::INetworkTransport {
public:
    explicit Esp32MqttTransport(PubSubClient& client) : mqtt_(client) {}

    bool is_connected() const override {
        return WiFi.status() == WL_CONNECTED && const_cast<PubSubClient&>(mqtt_).connected();
    }

    bool send_bytes(const std::uint8_t* data, std::size_t len) override {
        return mqtt_.publish("iot/telemetry/bin", data, static_cast<unsigned int>(len));
    }

private:
    PubSubClient& mqtt_;
};

WiFiClient g_wifi_client;
PubSubClient g_mqtt_client(g_wifi_client);
Esp32SensorDriver g_sensor;
Esp32MqttTransport g_transport(g_mqtt_client);
iot::TelemetryNode<32, 4> g_node(g_sensor, g_transport);

void sensor_task(void*) {
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        g_node.acquire_and_enqueue();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(100));
    }
}

void network_task(void*) {
    for (;;) {
        g_mqtt_client.loop();
        g_node.flush_network(8);
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);
    xTaskCreatePinnedToCore(sensor_task, "SensorTask", 4096, nullptr, 2, nullptr, 1);
    xTaskCreatePinnedToCore(network_task, "NetworkTask", 4096, nullptr, 1, nullptr, 0);
}

void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}
#endif

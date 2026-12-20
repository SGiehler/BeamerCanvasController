#include <Arduino.h>
#include <esp_task_wdt.h>
#include "ConfigManager.h"
#include "MotionController.h"
#include "NetworkManager.h"
#include "MqttManager.h"

static constexpr uint32_t NETWORK_TASK_WDT_TIMEOUT_S = 30;

QueueHandle_t commandQueue = nullptr;
TaskHandle_t networkTaskHandle = nullptr;

static void networkTask(void* pvParameters) {
    Serial.println("[MAIN] NetworkTask started and pinned to Core 0");
    esp_task_wdt_add(NULL);
    while (true) {
        // Network, Wi-Fi Watchdog, WebSockets, REST API, Native OTA
        networkManager.loop();

        // MQTT Pub/Sub & HA Auto-Discovery
        mqttManager.loop();

        // Feed hardware Task Watchdog for NetworkTask
        esp_task_wdt_reset();

        // Small yield to feed the Core 0 idle watchdog and preserve CPU cycles
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n==============================================");
    Serial.println("  BeamerShutter v2 - ESP32 4-Axis Controller  ");
    Serial.println("==============================================");

    // Configure 30s hardware Task Watchdog (recovers automatically if lwIP/TLS/Wi-Fi stalls Core 0)
    esp_task_wdt_init(NETWORK_TASK_WDT_TIMEOUT_S, true);

    // Create FreeRTOS inter-core command queue
    commandQueue = xQueueCreate(16, sizeof(MotionCommand));
    if (!commandQueue) {
        Serial.println("[MAIN] FATAL: Failed to create FreeRTOS commandQueue!");
    }

    // Initialize Configuration (Preferences / NVS)
    configManager.begin();

    // Initialize Motion Engine (Pinned to Core 1 with hardware timer / FastAccelStepper)
    motion.begin(commandQueue);

    // Initialize Networking & WebServer
    networkManager.begin(commandQueue);

    // Initialize MQTT Client
    mqttManager.begin(commandQueue);

    // Dedicated Network & MQTT Task pinned to Core 0
    xTaskCreatePinnedToCore(
        networkTask,
        "NetworkTask",
        8192,
        NULL,
        1, // Priority
        &networkTaskHandle,
        0 // Core 0
    );

    Serial.println("[MAIN] System setup complete. Motion on Core 1, Network on Core 0.");
}

void loop() {
    // Process serial debug commands (? or newline prints status)
    if (Serial.available()) {
        String line = Serial.readStringUntil('\n');
        line.trim();
        if (line == "?" || line.equalsIgnoreCase("status") || line.length() == 0) {
            MotionTelemetry t = motion.getTelemetry();
            Serial.printf("[STATUS] State: %s | Pos: %.1f mm | Homed: %s | Heap: %u (min %u, maxBlk %u) | WS: %u | IP: %s | RSSI: %d | WiFiDisc: %u (last %u) | WiFiReconn: %u | MQTT: %s (reconn %u) | Reset: %s\n",
                          t.stateString.c_str(), t.currentPosition, t.homed ? "YES" : "NO",
                          ESP.getFreeHeap(), ESP.getMinFreeHeap(), ESP.getMaxAllocHeap(),
                          (unsigned)networkManager.getWsClientCount(), networkManager.getIpAddress().c_str(),
                          networkManager.isWifiConnected() ? WiFi.RSSI() : 0,
                          (unsigned)networkManager.getWifiDisconnectCount(),
                          (unsigned)networkManager.getLastDisconnectReason(),
                          (unsigned)networkManager.getWifiReconnectCount(),
                          mqttManager.isConnected() ? "UP" : "DOWN",
                          (unsigned)mqttManager.getReconnectCount(),
                          networkManager.getResetReasonString());
        } else if (line.equalsIgnoreCase("restart")) {
            ESP.restart();
        } else if (line.equalsIgnoreCase("stop")) {
            motion.stop();
            Serial.println("[SERIAL] Stop triggered");
        }
    }
    vTaskDelay(pdMS_TO_TICKS(100));
}

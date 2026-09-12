#include <Arduino.h>
#include "ConfigManager.h"
#include "MotionController.h"
#include "NetworkManager.h"
#include "MqttManager.h"

QueueHandle_t commandQueue = nullptr;
TaskHandle_t networkTaskHandle = nullptr;

static void networkTask(void* pvParameters) {
    Serial.println("[MAIN] NetworkTask started and pinned to Core 0");
    while (true) {
        // Network, WebSockets, REST API, ElegantOTA
        networkManager.loop();

        // MQTT Pub/Sub & HA Auto-Discovery
        mqttManager.loop();

        // Small yield to feed the Core 0 watchdog and preserve CPU cycles
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n==============================================");
    Serial.println("  BeamerShutter v2 - ESP32 4-Axis Controller  ");
    Serial.println("==============================================");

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
    // Core 1 Arduino loop task yields to leave Core 1 for MotionTask
    vTaskDelay(pdMS_TO_TICKS(1000));
}

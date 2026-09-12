#include <Arduino.h>
#include "ConfigManager.h"
#include "MotionController.h"
#include "NetworkManager.h"
#include "MqttManager.h"

QueueHandle_t commandQueue = nullptr;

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

    // Initialize Networking & WebServer (Core 0)
    networkManager.begin(commandQueue);

    // Initialize MQTT Client (Core 0)
    mqttManager.begin(commandQueue);

    Serial.println("[MAIN] System setup complete. Entering main loop on Core 0.");
}

void loop() {
    // Network, WebSockets, REST API, ElegantOTA
    networkManager.loop();

    // MQTT Pub/Sub & HA Auto-Discovery
    mqttManager.loop();

    // Small yield to feed the Core 0 watchdog and preserve CPU cycles
    vTaskDelay(pdMS_TO_TICKS(2));
}

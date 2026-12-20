#include "MqttManager.h"
#include "NetworkManager.h"
#include <ArduinoJson.h>

#ifndef FIRMWARE_VERSION
#define FIRMWARE_VERSION "2.0.0"
#endif

MqttManager mqttManager;

MqttManager::MqttManager() :
    _client(_wifiClient),
    _commandQueue(nullptr),
    _configDirty(false),
    _lastReconnectAttempt(0),
    _lastStatusCheck(0),
    _lastHeartbeat(0),
    _lastPublishTime(0),
    _mqttOfflineSinceMs(0),
    _reconnectCount(0),
    _hasConnectedOnce(false),
    _wasWifiConnected(false),
    _lastPublishedPosition(-999.0f),
    _lastPublishedHomed(false),
    _lastPublishedMoving(false),
    _lastPublishedState(""),
    _lastPublishedError(""),
    _lastPublishedPreset("")
{}

void MqttManager::begin(QueueHandle_t cmdQueue) {
    _commandQueue = cmdQueue;
    _cachedConfig = configManager.getConfig();
    _configDirty = false;
    _client.setBufferSize(2048); // Ample buffer for Home Assistant discovery payloads
    _client.setKeepAlive(30);    // 30s keepalive tolerates brief 2.4 GHz Wi-Fi jitter
    _client.setSocketTimeout(2); // 2s socket timeout prevents hanging Core 0 on unreachable brokers

    _client.setCallback([this](char* topic, byte* payload, unsigned int length) {
        this->onMessage(topic, payload, length);
    });

    Serial.println("[MqttManager] Initialized.");
}

void MqttManager::reloadConfig() {
    // Thread-safe signal: actual ConfigManager read happens in MqttManager::loop() on Core 0
    _configDirty = true;
}

bool MqttManager::isConnected() {
    return _client.connected();
}

unsigned long MqttManager::getOfflineDurationMs() const {
    if (!_cachedConfig.mqttEnabled || _cachedConfig.mqttHost.length() == 0 || _mqttOfflineSinceMs == 0) {
        return 0;
    }
    return millis() - _mqttOfflineSinceMs;
}

void MqttManager::loop() {
    unsigned long now = millis();

    if (_configDirty) {
        _configDirty = false;
        DeviceConfig newCfg = configManager.getConfig();
        bool connChanged = (newCfg.mqttEnabled != _cachedConfig.mqttEnabled) ||
                           (newCfg.mqttUseTls != _cachedConfig.mqttUseTls) ||
                           (newCfg.mqttHost != _cachedConfig.mqttHost) ||
                           (newCfg.mqttPort != _cachedConfig.mqttPort) ||
                           (newCfg.mqttUser != _cachedConfig.mqttUser) ||
                           (newCfg.mqttPassword != _cachedConfig.mqttPassword) ||
                           (newCfg.mqttClientId != _cachedConfig.mqttClientId) ||
                           (newCfg.mqttTopic != _cachedConfig.mqttTopic);
        bool discoveryChanged = (newCfg.haDiscovery != _cachedConfig.haDiscovery) ||
                                (newCfg.deviceName != _cachedConfig.deviceName) ||
                                (newCfg.maxTravelMm != _cachedConfig.maxTravelMm) ||
                                (newCfg.presets.size() != _cachedConfig.presets.size());
        _cachedConfig = newCfg;

        if (connChanged) {
            if (_client.connected()) {
                _client.disconnect();
            }
            _wifiClient.stop();
            _wifiClientSecure.stop();
            _lastReconnectAttempt = 0;
            _mqttOfflineSinceMs = 0;
        } else if (discoveryChanged && _client.connected() && _cachedConfig.haDiscovery) {
            publishDiscovery();
        }
    }

    if (!_cachedConfig.mqttEnabled || _cachedConfig.mqttHost.length() == 0) {
        if (_client.connected()) {
            _client.disconnect();
            _wifiClient.stop();
            _wifiClientSecure.stop();
        }
        _mqttOfflineSinceMs = 0;
        return;
    }

    if (!networkManager.isWifiConnected()) {
        if (_wasWifiConnected || _client.connected()) {
            _client.disconnect();
            _wifiClient.stop();
            _wifiClientSecure.stop();
        }
        _wasWifiConnected = false;
        _mqttOfflineSinceMs = 0;
        return;
    }

    if (!_wasWifiConnected) {
        _wasWifiConnected = true;
        // Reconnect quickly (~1.5s) once Wi-Fi comes back instead of waiting a full 10s interval
        _lastReconnectAttempt = (now > 8500UL) ? (now - 8500UL) : 0;
    }

    if (!_client.connected()) {
        if (_mqttOfflineSinceMs == 0) {
            _mqttOfflineSinceMs = now ? now : 1;
        }
        if (_lastReconnectAttempt == 0 || (now - _lastReconnectAttempt >= 10000UL)) {
            _lastReconnectAttempt = now ? now : 1;
            connect();
        }
    } else {
        _mqttOfflineSinceMs = 0;
        _client.loop();
        // Throttle telemetry polling to 4 Hz (instead of 500 Hz) to eliminate mutex contention & heap churn
        if (now - _lastStatusCheck >= 250UL) {
            _lastStatusCheck = now;
            publishStatus(false);
        }
    }
}

void MqttManager::connect() {
    DeviceConfig& cfg = _cachedConfig;

    // Ensure no stale half-open TCP/TLS sockets linger in lwIP
    _wifiClient.stop();
    _wifiClientSecure.stop();

    bool useTls = cfg.mqttUseTls || (cfg.mqttPort == 8883);
    if (useTls) {
        _wifiClientSecure.setInsecure(); // Support self-signed / local broker certs without hardcoded expiration
        _client.setClient(_wifiClientSecure);
    } else {
        _client.setClient(_wifiClient);
    }

    _client.setKeepAlive(30);
    _client.setSocketTimeout(2); // 2 second timeout to prevent hanging Core 0 on unreachable brokers
    _client.setServer(cfg.mqttHost.c_str(), cfg.mqttPort);

    String clientId = cfg.mqttClientId;
    if (clientId.length() == 0) {
        clientId = "BeamerShutter-" + String((uint32_t)ESP.getEfuseMac(), HEX);
    }

    String availTopic = cfg.mqttTopic + "/availability";

    Serial.printf("[MqttManager] Connecting to broker %s:%d (TLS: %s) as %s...\n",
                  cfg.mqttHost.c_str(), cfg.mqttPort, useTls ? "YES" : "NO", clientId.c_str());

    bool success = false;
    if (cfg.mqttUser.length() > 0) {
        success = _client.connect(
            clientId.c_str(),
            cfg.mqttUser.c_str(),
            cfg.mqttPassword.c_str(),
            availTopic.c_str(),
            1,
            true,
            "offline"
        );
    } else {
        success = _client.connect(
            clientId.c_str(),
            availTopic.c_str(),
            1,
            true,
            "offline"
        );
    }

    if (success) {
        if (_hasConnectedOnce) {
            _reconnectCount++;
        }
        _hasConnectedOnce = true;
        _mqttOfflineSinceMs = 0;
        Serial.println("[MqttManager] MQTT connected successfully!");

        // Publish availability online
        _client.publish(availTopic.c_str(), "online", true);

        // Subscribe to control topics
        _client.subscribe((cfg.mqttTopic + "/set").c_str());
        _client.subscribe((cfg.mqttTopic + "/move").c_str());
        _client.subscribe((cfg.mqttTopic + "/preset/set").c_str());
        _client.subscribe((cfg.mqttTopic + "/home").c_str());
        _client.subscribe((cfg.mqttTopic + "/stop").c_str());
        _client.subscribe((cfg.mqttTopic + "/command").c_str());

        // Publish Home Assistant auto-discovery if enabled
        if (cfg.haDiscovery) {
            publishDiscovery();
        }

        // Force initial status publish
        publishStatus(true);
    } else {
        Serial.printf("[MqttManager] Connection failed, rc=%d\n", _client.state());
    }
}

void MqttManager::onMessage(char* topic, byte* payload, unsigned int length) {
    char message[257];
    size_t copyLen = (length < sizeof(message) - 1) ? length : (sizeof(message) - 1);
    memcpy(message, payload, copyLen);
    message[copyLen] = '\0';
    String msg = String(message);
    msg.trim();

    String topicStr = String(topic);
    Serial.printf("[MqttManager] Received [%s]: %s\n", topic, msg.c_str());

    DeviceConfig& cfg = _cachedConfig;
    MotionCommand cmd = {CMD_NONE, 0.0f, ""};

    if (topicStr.endsWith("/preset/set")) {
        cmd.type = CMD_MOVE_PRESET;
        strncpy(cmd.preset, msg.c_str(), sizeof(cmd.preset) - 1);
    } else if (topicStr.endsWith("/set") || topicStr.endsWith("/move")) {
        if (msg.equalsIgnoreCase("OPEN")) {
            cmd.type = CMD_MOVE_POS;
            cmd.value = 0.0f;
        } else if (msg.equalsIgnoreCase("CLOSE")) {
            cmd.type = CMD_MOVE_POS;
            cmd.value = cfg.maxTravelMm;
        } else if (msg.equalsIgnoreCase("STOP")) {
            cmd.type = CMD_STOP;
        } else if (msg.equalsIgnoreCase("HOME")) {
            cmd.type = CMD_HOME;
        } else if (configManager.getPresetPosition(msg) >= 0.0f) {
            cmd.type = CMD_MOVE_PRESET;
            strncpy(cmd.preset, msg.c_str(), sizeof(cmd.preset) - 1);
        } else {
            cmd.type = CMD_MOVE_POS;
            cmd.value = msg.toFloat();
        }
    } else if (topicStr.endsWith("/home")) {
        cmd.type = CMD_HOME;
    } else if (topicStr.endsWith("/stop")) {
        cmd.type = CMD_STOP;
    } else if (topicStr.endsWith("/command")) {
        if (msg.equalsIgnoreCase("home")) {
            cmd.type = CMD_HOME;
        } else if (msg.equalsIgnoreCase("stop")) {
            cmd.type = CMD_STOP;
        } else if (msg.equalsIgnoreCase("open")) {
            cmd.type = CMD_MOVE_POS;
            cmd.value = 0.0f;
        } else if (msg.equalsIgnoreCase("close")) {
            cmd.type = CMD_MOVE_POS;
            cmd.value = cfg.maxTravelMm;
        } else if (msg.startsWith("move:")) {
            cmd.type = CMD_MOVE_POS;
            cmd.value = msg.substring(5).toFloat();
        } else if (msg.startsWith("preset:")) {
            cmd.type = CMD_MOVE_PRESET;
            strncpy(cmd.preset, msg.substring(7).c_str(), sizeof(cmd.preset) - 1);
        } else if (msg.startsWith("jog:")) {
            // Format: jog:<axis>:<steps>[:<speed>]
            int firstColon = msg.indexOf(':', 4);
            if (firstColon > 0) {
                String axisPart = msg.substring(4, firstColon);
                axisPart.trim();
                int axis = -1;
                if (axisPart.equalsIgnoreCase("X") || axisPart == "0") axis = 0;
                else if (axisPart.equalsIgnoreCase("Y") || axisPart == "1") axis = 1;
                else if (axisPart.equalsIgnoreCase("Z") || axisPart == "2") axis = 2;
                else if (axisPart.equalsIgnoreCase("A") || axisPart == "3") axis = 3;

                if (axis >= 0) {
                    int secondColon = msg.indexOf(':', firstColon + 1);
                    int32_t steps = 0;
                    uint32_t speed = 0;
                    if (secondColon > 0) {
                        steps = msg.substring(firstColon + 1, secondColon).toInt();
                        speed = msg.substring(secondColon + 1).toInt();
                    } else {
                        steps = msg.substring(firstColon + 1).toInt();
                    }
                    cmd.type = CMD_JOG;
                    cmd.axisIndex = axis;
                    cmd.steps = steps;
                    cmd.speed = speed;
                }
            }
        }
    }

    if (cmd.type != CMD_NONE && _commandQueue) {
        xQueueSend(_commandQueue, &cmd, 0);
    }
}

void MqttManager::publishStatus(bool force) {
    if (!_client.connected()) return;

    MotionTelemetry t = motion.getTelemetry();
    unsigned long now = millis();

    bool posChanged = (fabs(t.currentPosition - _lastPublishedPosition) >= 0.5f);
    bool homedChanged = (t.homed != _lastPublishedHomed);
    bool movingChanged = (t.moving != _lastPublishedMoving);
    bool stateChanged = (t.stateString != _lastPublishedState);
    bool errorChanged = (t.errorString != _lastPublishedError);
    bool presetChanged = (t.activePreset != _lastPublishedPreset);
    bool heartbeat = (now - _lastHeartbeat >= 30000);
    bool throttleOk = (now - _lastPublishTime >= 500);

    bool shouldPublish = force || homedChanged || movingChanged || stateChanged || errorChanged || presetChanged || heartbeat || (posChanged && throttleOk);

    if (shouldPublish) {
        _lastPublishTime = now;
        if (heartbeat || force) _lastHeartbeat = now;
        _lastPublishedPosition = t.currentPosition;
        _lastPublishedHomed = t.homed;
        _lastPublishedMoving = t.moving;
        _lastPublishedState = t.stateString;
        _lastPublishedError = t.errorString;
        _lastPublishedPreset = t.activePreset;

        DeviceConfig& cfg = _cachedConfig;

        // 1. Publish JSON Status
        JsonDocument doc;
        doc["position"] = t.currentPosition;
        doc["target"] = t.targetPosition;
        doc["homed"] = t.homed;
        doc["moving"] = t.moving;
        doc["state"] = t.stateString;
        doc["preset"] = t.activePreset.length() > 0 ? t.activePreset : "None";
        doc["error"] = t.errorString.length() > 0 ? t.errorString : "NONE";

        String jsonOut;
        serializeJson(doc, jsonOut);
        _client.publish((cfg.mqttTopic + "/status").c_str(), jsonOut.c_str(), false);

        // 2. Publish Raw Position
        char posStr[16];
        dtostrf(t.currentPosition, 1, 1, posStr);
        _client.publish((cfg.mqttTopic + "/position").c_str(), posStr, false);
    }
}

void MqttManager::publishDiscovery() {
    DeviceConfig& cfg = _cachedConfig;
    String baseTopic = cfg.mqttTopic;
    String devId = cfg.deviceName;
    devId.toLowerCase();
    devId.replace(" ", "_");

    // Common device object
    auto addDeviceInfo = [&](JsonObject& dev) {
        JsonArray ids = dev["identifiers"].to<JsonArray>();
        ids.add("beamershutter_" + String((uint32_t)ESP.getEfuseMac(), HEX));
        dev["name"] = cfg.deviceName;
        dev["model"] = "BeamerShutter v2";
        dev["manufacturer"] = "BeamerCanvas";
        dev["sw_version"] = FIRMWARE_VERSION;
    };

    // 1. Cover Entity (Shutter Masking)
    {
        JsonDocument doc;
        doc["name"] = "Masking Cover";
        doc["unique_id"] = devId + "_cover";
        doc["device_class"] = "blind";
        doc["command_topic"] = baseTopic + "/set";
        doc["position_topic"] = baseTopic + "/position";
        doc["set_position_topic"] = baseTopic + "/set";
        doc["payload_open"] = "OPEN";
        doc["payload_close"] = "CLOSE";
        doc["payload_stop"] = "STOP";
        doc["position_open"] = 0;
        doc["position_closed"] = (int)roundf(cfg.maxTravelMm);
        doc["availability_topic"] = baseTopic + "/availability";

        JsonObject dev = doc["device"].to<JsonObject>();
        addDeviceInfo(dev);

        String topic = "homeassistant/cover/" + devId + "/config";
        String payload;
        serializeJson(doc, payload);
        _client.publish(topic.c_str(), payload.c_str(), true);
    }

    // 2. Select Entity (Presets)
    {
        JsonDocument doc;
        doc["name"] = "Preset";
        doc["unique_id"] = devId + "_preset";
        doc["command_topic"] = baseTopic + "/preset/set";
        doc["state_topic"] = baseTopic + "/status";
        doc["value_template"] = "{{ value_json.preset }}";
        doc["availability_topic"] = baseTopic + "/availability";

        JsonArray opts = doc["options"].to<JsonArray>();
        for (const auto& p : cfg.presets) {
            opts.add(p.name);
        }

        JsonObject dev = doc["device"].to<JsonObject>();
        addDeviceInfo(dev);

        String topic = "homeassistant/select/" + devId + "_preset/config";
        String payload;
        serializeJson(doc, payload);
        _client.publish(topic.c_str(), payload.c_str(), true);
    }

    // 3. Home Button
    {
        JsonDocument doc;
        doc["name"] = "Home Blinds";
        doc["unique_id"] = devId + "_btn_home";
        doc["command_topic"] = baseTopic + "/home";
        doc["availability_topic"] = baseTopic + "/availability";
        doc["icon"] = "mdi:home-floor-b";

        JsonObject dev = doc["device"].to<JsonObject>();
        addDeviceInfo(dev);

        String topic = "homeassistant/button/" + devId + "_home/config";
        String payload;
        serializeJson(doc, payload);
        _client.publish(topic.c_str(), payload.c_str(), true);
    }

    // 4. Stop Button
    {
        JsonDocument doc;
        doc["name"] = "Emergency Stop";
        doc["unique_id"] = devId + "_btn_stop";
        doc["command_topic"] = baseTopic + "/stop";
        doc["availability_topic"] = baseTopic + "/availability";
        doc["icon"] = "mdi:stop-circle";

        JsonObject dev = doc["device"].to<JsonObject>();
        addDeviceInfo(dev);

        String topic = "homeassistant/button/" + devId + "_stop/config";
        String payload;
        serializeJson(doc, payload);
        _client.publish(topic.c_str(), payload.c_str(), true);
    }

    // 5. Position Sensor (mm)
    {
        JsonDocument doc;
        doc["name"] = "Position";
        doc["unique_id"] = devId + "_sensor_pos";
        doc["state_topic"] = baseTopic + "/position";
        doc["unit_of_measurement"] = "mm";
        doc["availability_topic"] = baseTopic + "/availability";
        doc["icon"] = "mdi:arrow-expand-vertical";

        JsonObject dev = doc["device"].to<JsonObject>();
        addDeviceInfo(dev);

        String topic = "homeassistant/sensor/" + devId + "_pos/config";
        String payload;
        serializeJson(doc, payload);
        _client.publish(topic.c_str(), payload.c_str(), true);
    }

    // 6. State Sensor
    {
        JsonDocument doc;
        doc["name"] = "State";
        doc["unique_id"] = devId + "_sensor_state";
        doc["state_topic"] = baseTopic + "/status";
        doc["value_template"] = "{{ value_json.state }}";
        doc["availability_topic"] = baseTopic + "/availability";
        doc["icon"] = "mdi:information";

        JsonObject dev = doc["device"].to<JsonObject>();
        addDeviceInfo(dev);

        String topic = "homeassistant/sensor/" + devId + "_state/config";
        String payload;
        serializeJson(doc, payload);
        _client.publish(topic.c_str(), payload.c_str(), true);
    }

    // 7. Homed Binary Sensor
    {
        JsonDocument doc;
        doc["name"] = "Homed";
        doc["unique_id"] = devId + "_sensor_homed";
        doc["state_topic"] = baseTopic + "/status";
        doc["value_template"] = "{{ 'ON' if value_json.homed else 'OFF' }}";
        doc["payload_on"] = "ON";
        doc["payload_off"] = "OFF";
        doc["availability_topic"] = baseTopic + "/availability";
        doc["icon"] = "mdi:home-check";

        JsonObject dev = doc["device"].to<JsonObject>();
        addDeviceInfo(dev);

        String topic = "homeassistant/binary_sensor/" + devId + "_homed/config";
        String payload;
        serializeJson(doc, payload);
        _client.publish(topic.c_str(), payload.c_str(), true);
    }

    // 8. Error Diagnostic Sensor
    {
        JsonDocument doc;
        doc["name"] = "Error";
        doc["unique_id"] = devId + "_sensor_error";
        doc["state_topic"] = baseTopic + "/status";
        doc["value_template"] = "{{ value_json.error }}";
        doc["availability_topic"] = baseTopic + "/availability";
        doc["icon"] = "mdi:alert-circle-outline";
        doc["entity_category"] = "diagnostic";

        JsonObject dev = doc["device"].to<JsonObject>();
        addDeviceInfo(dev);

        String topic = "homeassistant/sensor/" + devId + "_error/config";
        String payload;
        serializeJson(doc, payload);
        _client.publish(topic.c_str(), payload.c_str(), true);
    }

    Serial.println("[MqttManager] Home Assistant MQTT discovery topics published.");
}

#include "NetworkManager.h"
#include "MqttManager.h"
#include <ESPmDNS.h>
#include <AsyncJson.h>
#include <Update.h>

#ifndef FIRMWARE_VERSION
#define FIRMWARE_VERSION "2.0.0"
#endif

#define RTC_DOUBLE_RESET_MAGIC 0xBEA05E77
RTC_DATA_ATTR uint32_t rtcMagic = 0;
RTC_DATA_ATTR uint32_t rtcResetCount = 0;

static constexpr unsigned long WIFI_BOOT_CONNECT_TIMEOUT_MS = 15000UL;
static constexpr unsigned long WIFI_WATCHDOG_REBOOT_MS = 600000UL;      // 10 min continuous Wi-Fi outage while idle
static constexpr unsigned long WIFI_ZOMBIE_MQTT_OFFLINE_MS = 120000UL;  // 2 min MQTT unreachable with no HTTP/WS traffic
static constexpr unsigned long WIFI_ZOMBIE_COOLDOWN_MS = 180000UL;      // Min 3 min between zombie Wi-Fi reconnects

NetworkManager networkManager;

NetworkManager::NetworkManager() :
    _server(80),
    _ws("/ws"),
    _commandQueue(nullptr),
    _isApMode(false),
    _forceApMode(false),
    _tempFallbackApActive(false),
    _wasMoving(false),
    _lastBroadcast(0),
    _lastWsCleanup(0),
    _bootTime(0),
    _resetMarkerCleared(false),
    _shouldRestart(false),
    _restartTime(0),
    _resetReason(ESP_RST_UNKNOWN),
    _netConfigDirty(false),
    _wifiGotIp(false),
    _justConnected(false),
    _justDisconnected(false),
    _justLostIp(false),
    _mdnsRestartNeeded(false),
    _stopTempApNeeded(false),
    _lastDisconnectReason(0),
    _wifiDisconnectCount(0),
    _wifiLostIpCount(0),
    _wifiDisconnectStartMs(0),
    _wifiReconnectCount(0),
    _consecutiveReconnectFails(0),
    _lastReconnectAttemptMs(0),
    _lastHttpActivityMs(0),
    _lastZombieRecoveryMs(0)
{}

const char* NetworkManager::getResetReasonString() const {
    switch (_resetReason) {
        case ESP_RST_POWERON:   return "POWERON";
        case ESP_RST_EXT:       return "EXT";
        case ESP_RST_SW:        return "SW";
        case ESP_RST_PANIC:     return "PANIC";
        case ESP_RST_INT_WDT:   return "INT_WDT";
        case ESP_RST_TASK_WDT:  return "TASK_WDT";
        case ESP_RST_WDT:       return "WDT";
        case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
        case ESP_RST_BROWNOUT:  return "BROWNOUT";
        case ESP_RST_SDIO:      return "SDIO";
        default:                return "UNKNOWN";
    }
}

void NetworkManager::checkDoubleReset() {
    _resetReason = esp_reset_reason();
    Serial.printf("[NetworkManager] Boot reset reason: %s (%d)\n", getResetReasonString(), (int)_resetReason);

    // Only count intentional hardware resets / power-cycles. Never let brownouts,
    // watchdog reboots, panics, or software restarts trap the controller in Recovery AP.
    bool isManualHardwareReset = (_resetReason == ESP_RST_POWERON || _resetReason == ESP_RST_EXT);
    if (!isManualHardwareReset) {
        rtcMagic = 0;
        rtcResetCount = 0;
        _resetMarkerCleared = true;
        return;
    }

    if (rtcMagic == RTC_DOUBLE_RESET_MAGIC) {
        rtcResetCount++;
        if (rtcResetCount >= 2) {
            Serial.println("[NetworkManager] Quick double-reset detected! Forcing AP recovery mode.");
            _forceApMode = true;
            rtcMagic = 0;
            rtcResetCount = 0;
            _resetMarkerCleared = true;
            return;
        }
    } else {
        rtcMagic = RTC_DOUBLE_RESET_MAGIC;
        rtcResetCount = 1;
    }
}

void NetworkManager::loadCachedNetworkConfig() {
    DeviceConfig cfg = configManager.getConfig();
    _deviceName = cfg.deviceName.length() > 0 ? cfg.deviceName : "BeamerShutter";
    _wifiSsid = cfg.wifiSsid;
    _wifiPassword = cfg.wifiPassword;
    _apPassword = cfg.apPassword.length() >= 8 ? cfg.apPassword : "t3trEfqRfGC";
}

void NetworkManager::onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
    unsigned long now = millis();
    if (now == 0) now = 1;

    switch (event) {
        case ARDUINO_EVENT_WIFI_STA_GOT_IP:
            _wifiGotIp = true;
            _justConnected = true;
            _mdnsRestartNeeded = true;
            _wifiDisconnectStartMs = 0;
            _consecutiveReconnectFails = 0;
            if (_tempFallbackApActive) {
                _stopTempApNeeded = true;
            }
            break;

        case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
            _wifiGotIp = false;
            _lastDisconnectReason = info.wifi_sta_disconnected.reason;
            _wifiDisconnectCount++;
            _justDisconnected = true;
            if (_wifiDisconnectStartMs == 0) {
                _wifiDisconnectStartMs = now;
            }
            break;

        case ARDUINO_EVENT_WIFI_STA_LOST_IP:
            _wifiGotIp = false;
            _wifiLostIpCount++;
            _justLostIp = true;
            if (_wifiDisconnectStartMs == 0) {
                _wifiDisconnectStartMs = now;
            }
            break;

        default:
            break;
    }
}

void NetworkManager::startMdns() {
    MDNS.end();
    if (MDNS.begin("beamershutter")) {
        MDNS.addService("http", "tcp", 80);
        Serial.println("[NetworkManager] mDNS responder active: http://beamershutter.local");
    } else {
        Serial.println("[NetworkManager] WARNING: mDNS responder failed to start.");
    }
}

void NetworkManager::begin(QueueHandle_t cmdQueue) {
    _commandQueue = cmdQueue;
    _bootTime = millis();
    _lastHttpActivityMs = _bootTime;

    // Check for double-reset AP recovery without blocking boot
    checkDoubleReset();

    // Mount LittleFS
    if (!LittleFS.begin(true)) {
        Serial.println("[NetworkManager] LittleFS Mount Failed!");
    } else {
        Serial.println("[NetworkManager] LittleFS Mounted successfully.");
    }

    // Cache network credentials once
    loadCachedNetworkConfig();

    // Register Wi-Fi event handler & configure hardened radio defaults
    WiFi.persistent(false);
    WiFi.setAutoReconnect(false); // Managed deterministically by handleWiFiWatchdog()
    WiFi.setSleep(false);         // Disable WIFI_PS_MIN_MODEM for 24/7 mains-powered stability
    WiFi.onEvent([this](WiFiEvent_t event, WiFiEventInfo_t info) {
        this->onWiFiEvent(event, info);
    });

    // Connect to WiFi or initialize AP
    connectWiFi();

    // Setup WebSockets and WebServer
    setupWebSocket();
    setupWebServer();

    // Start Server
    _server.begin();
    Serial.println("[NetworkManager] HTTP & WebSocket Server started on port 80.");
}

void NetworkManager::connectWiFi() {
    if (_forceApMode) {
        Serial.println("[NetworkManager] Starting forced recovery AP...");
        WiFi.mode(WIFI_AP);
        WiFi.softAP("BeamerShutter-Recovery", _apPassword.c_str());
        _isApMode = true;
        _tempFallbackApActive = false;
        Serial.print("[NetworkManager] Recovery AP IP: ");
        Serial.println(WiFi.softAPIP());
        return;
    }

    if (_wifiSsid.length() > 0) {
        Serial.printf("[NetworkManager] Connecting to WiFi SSID: %s\n", _wifiSsid.c_str());
        WiFi.mode(WIFI_STA);
        WiFi.setSleep(false);
        WiFi.setHostname(_deviceName.c_str());
        WiFi.begin(_wifiSsid.c_str(), _wifiPassword.c_str());

        unsigned long startAttempt = millis();
        while (!isWifiConnected() && (millis() - startAttempt < WIFI_BOOT_CONNECT_TIMEOUT_MS)) {
            delay(250);
            Serial.print(".");
            // Clear double-reset RTC marker after 4s even while still waiting for Wi-Fi
            if (!_resetMarkerCleared && (millis() - _bootTime > 4000UL)) {
                rtcMagic = 0;
                rtcResetCount = 0;
                _resetMarkerCleared = true;
            }
        }
        Serial.println();

        if (isWifiConnected()) {
            _isApMode = false;
            _tempFallbackApActive = false;
            _justConnected = false;
            _mdnsRestartNeeded = false;
            WiFi.setSleep(false);
            Serial.printf("[NetworkManager] WiFi connected! IP: %s | RSSI: %d dBm | Ch: %d | BSSID: %s\n",
                          WiFi.localIP().toString().c_str(), WiFi.RSSI(), WiFi.channel(), WiFi.BSSIDstr().c_str());
            startMdns();
            return;
        } else {
            Serial.println("[NetworkManager] Boot WiFi timeout — starting temporary Setup AP (WIFI_AP_STA) while retrying STA in background.");
            WiFi.mode(WIFI_AP_STA);
            String apName = _deviceName + "-Setup";
            WiFi.softAP(apName.c_str(), _apPassword.c_str());
            WiFi.setHostname(_deviceName.c_str());
            _isApMode = true;
            _tempFallbackApActive = true;
            unsigned long now = millis();
            _wifiDisconnectStartMs = now ? now : 1;
            _lastReconnectAttemptMs = now;
            Serial.printf("[NetworkManager] Temporary SoftAP '%s' started. IP: %s\n",
                          apName.c_str(), WiFi.softAPIP().toString().c_str());
            return;
        }
    }

    // No SSID configured: pure SoftAP setup mode
    WiFi.mode(WIFI_AP);
    String apName = _deviceName + "-Setup";
    WiFi.softAP(apName.c_str(), _apPassword.c_str());
    _isApMode = true;
    _tempFallbackApActive = false;
    Serial.printf("[NetworkManager] SoftAP '%s' started (no SSID configured). IP: ", apName.c_str());
    Serial.println(WiFi.softAPIP());
}

bool NetworkManager::isWifiConnected() const {
    return _wifiGotIp && (WiFi.status() == WL_CONNECTED) && (WiFi.localIP()[0] != 0);
}

String NetworkManager::getIpAddress() const {
    if (_isApMode && !isWifiConnected()) {
        return WiFi.softAPIP().toString();
    }
    return WiFi.localIP().toString();
}

void NetworkManager::setupWebSocket() {
    _ws.onEvent([this](AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
        this->onWsEvent(server, client, type, arg, data, len);
    });
    _server.addHandler(&_ws);
}

void NetworkManager::onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
    switch (type) {
        case WS_EVT_CONNECT:
            _lastHttpActivityMs = millis();
            client->setCloseClientOnQueueFull(false);
            _ws.cleanupClients(2);
            Serial.printf("[WS] Client #%u connected from %s\n", client->id(), client->remoteIP().toString().c_str());
            // Immediately send current state to newly connected client
            broadcastTelemetry(motion.getTelemetry());
            break;
        case WS_EVT_DISCONNECT:
            Serial.printf("[WS] Client #%u disconnected\n", client->id());
            break;
        case WS_EVT_DATA:
            _lastHttpActivityMs = millis();
            handleWsMessage(arg, data, len, client);
            break;
        case WS_EVT_PONG:
        case WS_EVT_ERROR:
            break;
    }
}

void NetworkManager::handleWsMessage(void *arg, uint8_t *data, size_t len, AsyncWebSocketClient *client) {
    AwsFrameInfo *info = (AwsFrameInfo*)arg;
    if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, reinterpret_cast<const char*>(data), len);
        if (err) return;

        if (doc["cmd"].is<const char*>()) {
            String cmd = doc["cmd"].as<String>();
            if (cmd.equalsIgnoreCase("home")) {
                MotionCommand mc = {CMD_HOME, 0.0f, ""};
                if (_commandQueue) xQueueSend(_commandQueue, &mc, 0);
            } else if (cmd.equalsIgnoreCase("move")) {
                if (doc["pos"].is<float>()) {
                    MotionCommand mc = {CMD_MOVE_POS, doc["pos"].as<float>(), ""};
                    if (_commandQueue) xQueueSend(_commandQueue, &mc, 0);
                }
            } else if (cmd.equalsIgnoreCase("preset")) {
                if (doc["name"].is<const char*>()) {
                    MotionCommand mc = {CMD_MOVE_PRESET, 0.0f, ""};
                    strncpy(mc.preset, doc["name"].as<const char*>(), sizeof(mc.preset) - 1);
                    if (_commandQueue) xQueueSend(_commandQueue, &mc, 0);
                }
            } else if (cmd.equalsIgnoreCase("stop")) {
                MotionCommand mc = {CMD_STOP, 0.0f, ""};
                if (_commandQueue) xQueueSend(_commandQueue, &mc, 0);
            } else if (cmd.equalsIgnoreCase("jog")) {
                int axis = doc["axis"] | 0;
                int32_t steps = doc["steps"] | 0;
                uint32_t speed = doc["speed"] | 0;
                MotionCommand mc = {CMD_JOG, 0.0f, "", axis, steps, speed};
                if (_commandQueue) xQueueSend(_commandQueue, &mc, 0);
            }
        }
    }
}

void NetworkManager::broadcastTelemetry(const MotionTelemetry& t) {
    if (_ws.count() == 0) return;

    // Buffer congestion & OOM protection: skip broadcast if socket buffers are full
    if (!_ws.availableForWriteAll() || ESP.getFreeHeap() < 25000) {
        _ws.cleanupClients(2);
        return;
    }

    JsonDocument doc;
    doc["type"] = "telemetry";
    doc["position"] = t.currentPosition;
    doc["target"] = t.targetPosition;
    doc["homed"] = t.homed;
    doc["moving"] = t.moving;
    doc["state"] = t.stateString;
    doc["preset"] = t.activePreset;
    doc["error"] = t.errorString;

    JsonArray sgArr = doc["sg"].to<JsonArray>();
    JsonArray diagArr = doc["diag"].to<JsonArray>();
    for (int i = 0; i < 4; i++) {
        sgArr.add(t.sgValues[i]);
        diagArr.add(t.diagStates[i]);
    }

    doc["rssi"] = isWifiConnected() ? WiFi.RSSI() : 0;
    doc["ip"] = getIpAddress();

    String json;
    serializeJson(doc, json);
    _ws.textAll(json);
}

void NetworkManager::setupWebServer() {
    // Serve WebUI from LittleFS
    _server.on("/", HTTP_GET, [this](AsyncWebServerRequest *request) {
        _lastHttpActivityMs = millis();
        if (LittleFS.exists("/index.html")) {
            request->send(LittleFS, "/index.html", "text/html");
        } else {
            request->send(200, "text/html",
                "<!DOCTYPE html><html><head><title>BeamerShutter</title></head>"
                "<body style='background:#121212;color:#eee;font-family:sans-serif;padding:2rem;text-align:center;'>"
                "<h1>BeamerShutter v2</h1>"
                "<p>Filesystem image not found. Please upload LittleFS image via <a href='/update' style='color:#4ecdc4'>OTA Update</a>.</p>"
                "</body></html>");
        }
    });

    // Native OTA Update Page
    _server.on("/update", HTTP_GET, [](AsyncWebServerRequest *request) {
        if (LittleFS.exists("/update.html")) {
            request->send(LittleFS, "/update.html", "text/html");
        } else {
            request->send(404, "text/plain", "update.html not found on LittleFS");
        }
    });

    // Native OTA Update Handler (Firmware & Filesystem, matching Paketkasten)
    _server.on("/update", HTTP_POST, [this](AsyncWebServerRequest *request) {
        bool success = !Update.hasError();
        AsyncWebServerResponse *response = request->beginResponse(200, "text/plain", success ? "OK" : "FAIL");
        response->addHeader("Connection", "close");
        request->send(response);
        if (success) {
            _shouldRestart = true;
            _restartTime = millis() + 1500;
        }
    }, [this](AsyncWebServerRequest *request, String filename, size_t index, uint8_t *data, size_t len, bool final) {
        if (!index) {
            int cmd = U_FLASH; // Default to firmware update
            if (request->hasParam("type")) {
                String type = request->getParam("type")->value();
                if (type == "filesystem" || type == "littlefs" || type == "spiffs") {
                    cmd = U_SPIFFS;
                }
            }
            
            Serial.printf("[OTA] Update Start: %s (Type: %s)\n", filename.c_str(), cmd == U_SPIFFS ? "Filesystem" : "Firmware");
            if (!Update.begin(UPDATE_SIZE_UNKNOWN, cmd)) {
                Update.printError(Serial);
            }
        }
        if (!Update.hasError()) {
            if (Update.write(data, len) != len) {
                Update.printError(Serial);
            }
        }
        if (final) {
            if (Update.end(true)) {
                Serial.printf("[OTA] Update Success: %u Bytes\n", (unsigned)(index + len));
            } else {
                Update.printError(Serial);
            }
        }
    });

    // API Status
    _server.on("/api/status", HTTP_GET, [this](AsyncWebServerRequest *request) {
        _lastHttpActivityMs = millis();
        MotionTelemetry t = motion.getTelemetry();
        JsonDocument doc;

        bool wifiOk = isWifiConnected();
        doc["firmware_version"] = FIRMWARE_VERSION;
        doc["position"] = t.currentPosition;
        doc["target"] = t.targetPosition;
        doc["homed"] = t.homed;
        doc["moving"] = t.moving;
        doc["state"] = t.stateString;
        doc["preset"] = t.activePreset;
        doc["error"] = t.errorString;
        doc["uptime_sec"] = millis() / 1000;
        doc["wifi_rssi"] = wifiOk ? WiFi.RSSI() : 0;
        doc["wifi_channel"] = wifiOk ? WiFi.channel() : 0;
        doc["wifi_bssid"] = wifiOk ? WiFi.BSSIDstr() : "";
        doc["wifi_disconnects"] = (uint32_t)_wifiDisconnectCount;
        doc["wifi_reconnects"] = _wifiReconnectCount;
        doc["wifi_lost_ip"] = (uint32_t)_wifiLostIpCount;
        doc["last_wifi_reason"] = (uint8_t)_lastDisconnectReason;
        doc["last_wifi_reason_str"] = _lastDisconnectReason ? WiFi.disconnectReasonName((wifi_err_reason_t)_lastDisconnectReason) : "NONE";
        doc["reset_reason"] = getResetReasonString();
        doc["free_heap"] = ESP.getFreeHeap();
        doc["min_free_heap"] = ESP.getMinFreeHeap();
        doc["max_alloc_heap"] = ESP.getMaxAllocHeap();
        doc["mqtt_connected"] = mqttManager.isConnected();
        doc["mqtt_reconnects"] = mqttManager.getReconnectCount();
        doc["ip"] = getIpAddress();
        doc["ap_mode"] = _isApMode;
        doc["forced_ap"] = _forceApMode;

        JsonArray sgArr = doc["sg_values"].to<JsonArray>();
        JsonArray diagArr = doc["diag_states"].to<JsonArray>();
        for (int i = 0; i < 4; i++) {
            sgArr.add(t.sgValues[i]);
            diagArr.add(t.diagStates[i]);
        }

        JsonArray psArr = doc["presets"].to<JsonArray>();
        auto presets = configManager.getPresets();
        for (const auto& p : presets) {
            JsonObject obj = psArr.add<JsonObject>();
            obj["name"] = p.name;
            obj["pos"] = p.position;
        }

        String response;
        serializeJson(doc, response);
        request->send(200, "application/json", response);
    });

    // API Home
    _server.on("/api/home", HTTP_POST, [this](AsyncWebServerRequest *request) {
        _lastHttpActivityMs = millis();
        MotionCommand cmd = {CMD_HOME, 0.0f, ""};
        if (_commandQueue) xQueueSend(_commandQueue, &cmd, 0);
        request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Homing initiated\"}");
    });

    // API Stop
    _server.on("/api/stop", HTTP_POST, [this](AsyncWebServerRequest *request) {
        _lastHttpActivityMs = millis();
        MotionCommand cmd = {CMD_STOP, 0.0f, ""};
        if (_commandQueue) xQueueSend(_commandQueue, &cmd, 0);
        request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Motion stopped\"}");
    });

    // API Move (via Query, Form, or JSON)
    _server.on("/api/move", HTTP_POST, [this](AsyncWebServerRequest *request) {
        _lastHttpActivityMs = millis();
        MotionCommand cmd = {CMD_NONE, 0.0f, ""};
        if (request->hasParam("pos", true)) {
            cmd.type = CMD_MOVE_POS;
            cmd.value = request->getParam("pos", true)->value().toFloat();
        } else if (request->hasParam("pos")) {
            cmd.type = CMD_MOVE_POS;
            cmd.value = request->getParam("pos")->value().toFloat();
        } else if (request->hasParam("preset", true)) {
            cmd.type = CMD_MOVE_PRESET;
            strncpy(cmd.preset, request->getParam("preset", true)->value().c_str(), sizeof(cmd.preset) - 1);
        } else if (request->hasParam("preset")) {
            cmd.type = CMD_MOVE_PRESET;
            strncpy(cmd.preset, request->getParam("preset")->value().c_str(), sizeof(cmd.preset) - 1);
        } else if (request->hasParam("name", true)) {
            cmd.type = CMD_MOVE_PRESET;
            strncpy(cmd.preset, request->getParam("name", true)->value().c_str(), sizeof(cmd.preset) - 1);
        } else if (request->hasParam("name")) {
            cmd.type = CMD_MOVE_PRESET;
            strncpy(cmd.preset, request->getParam("name")->value().c_str(), sizeof(cmd.preset) - 1);
        }

        if (cmd.type != CMD_NONE && _commandQueue) {
            xQueueSend(_commandQueue, &cmd, 0);
            request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Move command dispatched\"}");
        } else {
            request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Missing pos or preset parameter\"}");
        }
    });

    // API Jog (Pre-Homing Axis Verification & Bench Testing)
    auto handleJog = [this](AsyncWebServerRequest *request) {
        auto getParamVal = [request](const String& name) -> String {
            if (request->hasParam(name, true)) return request->getParam(name, true)->value();
            if (request->hasParam(name)) return request->getParam(name)->value();
            return "";
        };

        String axisStr = getParamVal("axis");
        String stepsStr = getParamVal("steps");
        String speedStr = getParamVal("speed");

        if (axisStr.length() == 0 || stepsStr.length() == 0) {
            request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Missing axis or steps parameter\"}");
            return;
        }

        int axis = -1;
        if (axisStr.equalsIgnoreCase("X") || axisStr == "0") axis = 0;
        else if (axisStr.equalsIgnoreCase("Y") || axisStr == "1") axis = 1;
        else if (axisStr.equalsIgnoreCase("Z") || axisStr == "2") axis = 2;
        else if (axisStr.equalsIgnoreCase("A") || axisStr == "3") axis = 3;

        int32_t steps = stepsStr.toInt();
        uint32_t speed = (speedStr.length() > 0) ? speedStr.toInt() : 0;

        if (axis < 0) {
            request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid axis (must be X, Y, Z, A or 0-3)\"}");
            return;
        }

        if (motion.getState() == STATE_ERROR && motion.getErrorString() == "DRIVER_INIT_FAILED") {
            request->send(500, "application/json", "{\"status\":\"error\",\"message\":\"Rejected: TMC2209 driver init failed\"}");
            return;
        }

        if (motion.isMoving()) {
            request->send(409, "application/json", "{\"status\":\"error\",\"message\":\"Rejected: Controller is busy moving\"}");
            return;
        }

        if (motion.jogAxis(axis, steps, speed)) {
            char resp[96];
            snprintf(resp, sizeof(resp), "{\"status\":\"ok\",\"message\":\"Jogging Axis %s (%d steps)\"}", getAxisName(axis), (int)steps);
            request->send(200, "application/json", resp);
        } else {
            request->send(503, "application/json", "{\"status\":\"error\",\"message\":\"Failed to queue jog command (busy or queue full)\"}");
        }
    };

    _server.on("/api/jog", HTTP_GET, handleJog);
    _server.on("/api/jog", HTTP_POST, handleJog);

    // API Config Export (Download as JSON file)
    _server.on("/api/config/export", HTTP_GET, [](AsyncWebServerRequest *request) {
        String json = configManager.exportJson();
        AsyncWebServerResponse *response = request->beginResponse(200, "application/json", json);
        response->addHeader("Content-Disposition", "attachment; filename=\"beamershutter-config.json\"");
        request->send(response);
    });

    // API Config GET
    _server.on("/api/config", HTTP_GET, [](AsyncWebServerRequest *request) {
        String json = configManager.exportJson();
        request->send(200, "application/json", json);
    });

    // API Config POST & /api/config/import (Import / Update JSON)
    auto handleConfigImport = [this](AsyncWebServerRequest *request, JsonVariant &json) {
        String jsonStr;
        serializeJson(json, jsonStr);
        String err;
        String oldSsid = configManager.getConfig().wifiSsid;
        String oldPass = configManager.getConfig().wifiPassword;
        if (configManager.importJson(jsonStr, err)) {
            MotionCommand cmd = {CMD_RELOAD_CONFIG, 0.0f, ""};
            if (_commandQueue) xQueueSend(_commandQueue, &cmd, 0);
            mqttManager.reloadConfig();

            bool wifiChanged = (configManager.getConfig().wifiSsid != oldSsid) ||
                               (configManager.getConfig().wifiPassword != oldPass);
            _netConfigDirty = true;
            _lastHttpActivityMs = millis();

            if (wifiChanged) {
                request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Configuration saved. WiFi settings changed - restarting controller...\",\"restart\":true}");
                _shouldRestart = true;
                _restartTime = millis() + 1500;
            } else {
                request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Configuration saved\"}");
            }
        } else {
            request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"" + err + "\"}");
        }
    };

    auto configHandler = new AsyncCallbackJsonWebHandler("/api/config", handleConfigImport);
    configHandler->setMaxContentLength(4096);
    _server.addHandler(configHandler);

    auto configImportHandler = new AsyncCallbackJsonWebHandler("/api/config/import", handleConfigImport);
    configImportHandler->setMaxContentLength(4096);
    _server.addHandler(configImportHandler);

    // API Presets GET
    _server.on("/api/presets", HTTP_GET, [](AsyncWebServerRequest *request) {
        auto presets = configManager.getPresets();
        JsonDocument doc;
        JsonArray arr = doc.to<JsonArray>();
        for (const auto& p : presets) {
            JsonObject obj = arr.add<JsonObject>();
            obj["name"] = p.name;
            obj["pos"] = p.position;
        }
        String resp;
        serializeJson(doc, resp);
        request->send(200, "application/json", resp);
    });

    // API Presets POST (Add or Update)
    _server.on("/api/presets", HTTP_POST, [](AsyncWebServerRequest *request) {
        if (request->hasParam("name", true) && request->hasParam("pos", true)) {
            String name = request->getParam("name", true)->value();
            float pos = request->getParam("pos", true)->value().toFloat();
            if (configManager.addOrUpdatePreset(name, pos)) {
                mqttManager.reloadConfig();
                request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Preset saved\"}");
                return;
            }
        }
        request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Missing name or pos\"}");
    });

    // API Presets DELETE
    _server.on("/api/presets/delete", HTTP_POST, [](AsyncWebServerRequest *request) {
        if (request->hasParam("name", true)) {
            String name = request->getParam("name", true)->value();
            if (configManager.deletePreset(name)) {
                mqttManager.reloadConfig();
                request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Preset deleted\"}");
                return;
            }
        }
        request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Preset not found or missing name\"}");
    });

    // API Factory Reset
    _server.on("/api/factory_reset", HTTP_POST, [this](AsyncWebServerRequest *request) {
        configManager.factoryReset();
        request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Factory reset complete. Restarting...\"}");
        _shouldRestart = true;
        _restartTime = millis() + 1000;
    });

    // API Restart
    _server.on("/api/restart", HTTP_POST, [this](AsyncWebServerRequest *request) {
        request->send(200, "application/json", "{\"status\":\"ok\",\"message\":\"Restarting device...\"}");
        _shouldRestart = true;
        _restartTime = millis() + 1000;
    });
}

void NetworkManager::handleWiFiWatchdog() {
    unsigned long now = millis();

    // 1. Handle asynchronous Wi-Fi event flags safely in NetworkTask context
    if (_justDisconnected) {
        _justDisconnected = false;
        uint8_t reason = _lastDisconnectReason;
        Serial.printf("[NetworkManager] WiFi disconnected (reason %u: %s | total: %u)\n",
                      reason, WiFi.disconnectReasonName((wifi_err_reason_t)reason), (unsigned)_wifiDisconnectCount);
    }

    if (_justLostIp) {
        _justLostIp = false;
        Serial.printf("[NetworkManager] WiFi lost IP / DHCP lease (total: %u)\n", (unsigned)_wifiLostIpCount);
    }

    if (_stopTempApNeeded) {
        _stopTempApNeeded = false;
        WiFi.softAPdisconnect(true);
        WiFi.mode(WIFI_STA);
        WiFi.setSleep(false);
        _isApMode = false;
        _tempFallbackApActive = false;
        Serial.println("[NetworkManager] STA connected — stopped temporary Setup SoftAP and disabled WiFi sleep.");
    }

    if (_justConnected) {
        _justConnected = false;
        if (!_tempFallbackApActive) {
            WiFi.setSleep(false);
        }
        Serial.printf("[NetworkManager] WiFi connected! IP: %s | RSSI: %d dBm | Ch: %d | BSSID: %s\n",
                      WiFi.localIP().toString().c_str(), WiFi.RSSI(), WiFi.channel(), WiFi.BSSIDstr().c_str());
    }

    if (_mdnsRestartNeeded && isWifiConnected()) {
        _mdnsRestartNeeded = false;
        startMdns();
    }

    // 2. Skip STA watchdog in intentional Recovery/Unconfigured AP mode or during active OTA
    if (_forceApMode || _wifiSsid.length() == 0 || Update.isRunning()) {
        return;
    }

    // 3. Monitor STA connectivity and recover deterministically
    if (!isWifiConnected()) {
        if (_wifiDisconnectStartMs == 0) {
            _wifiDisconnectStartMs = now ? now : 1;
        }
        unsigned long offlineMs = now - _wifiDisconnectStartMs;
        bool hasApClients = _tempFallbackApActive && (WiFi.softAPgetStationNum() > 0);

        unsigned long backoffMs = 5000UL;
        if (hasApClients) {
            backoffMs = 60000UL; // Avoid disrupting active SoftAP setup session
        } else if (_consecutiveReconnectFails >= 3) {
            backoffMs = 30000UL;
        } else if (_consecutiveReconnectFails == 2) {
            backoffMs = 15000UL;
        } else if (_consecutiveReconnectFails == 1) {
            backoffMs = 10000UL;
        }

        if (now - _lastReconnectAttemptMs >= backoffMs) {
            _lastReconnectAttemptMs = now;
            _consecutiveReconnectFails++;
            _wifiReconnectCount++;

            bool doHardRadioReset = (_consecutiveReconnectFails % 3 == 0) && !hasApClients;
            if (doHardRadioReset) {
                Serial.printf("[NetworkManager] Hard WiFi radio reset (attempt #%u, offline %lu s)...\n",
                              (unsigned)_consecutiveReconnectFails, offlineMs / 1000UL);
                WiFi.disconnect(false, false);
                WiFi.mode(WIFI_OFF);
                vTaskDelay(pdMS_TO_TICKS(250));
                if (_tempFallbackApActive) {
                    WiFi.mode(WIFI_AP_STA);
                    String apName = _deviceName + "-Setup";
                    WiFi.softAP(apName.c_str(), _apPassword.c_str());
                } else {
                    WiFi.mode(WIFI_STA);
                    WiFi.setSleep(false);
                }
                WiFi.setHostname(_deviceName.c_str());
                WiFi.begin(_wifiSsid.c_str(), _wifiPassword.c_str());
            } else {
                Serial.printf("[NetworkManager] WiFi reconnect attempt #%u (offline %lu s)...\n",
                              (unsigned)_consecutiveReconnectFails, offlineMs / 1000UL);
                WiFi.disconnect(false, false);
                if (!_tempFallbackApActive) {
                    WiFi.setSleep(false);
                }
                WiFi.setHostname(_deviceName.c_str());
                WiFi.begin(_wifiSsid.c_str(), _wifiPassword.c_str());
            }
        }

        // Last-resort safe self-healing reboot if Wi-Fi stays dead for >= 10 minutes while idle
        if (offlineMs >= WIFI_WATCHDOG_REBOOT_MS &&
            !motion.isMoving() &&
            !hasApClients &&
            _ws.count() == 0 &&
            !_shouldRestart) {
            Serial.printf("[NetworkManager] WiFi offline for %lu s while idle — triggering safe watchdog reboot.\n",
                          offlineMs / 1000UL);
            _shouldRestart = true;
            _restartTime = now + 200UL;
        }
        return;
    }

    // 4. Zombie-WiFi check: STA reports connected, but MQTT has been unreachable >2 min
    //    with zero HTTP/WS traffic -> force a clean STA re-association (preserves homing state).
    unsigned long mqttOfflineMs = mqttManager.getOfflineDurationMs();
    if (mqttOfflineMs >= WIFI_ZOMBIE_MQTT_OFFLINE_MS &&
        _ws.count() == 0 &&
        (now - _lastHttpActivityMs >= WIFI_ZOMBIE_MQTT_OFFLINE_MS) &&
        (now - _lastZombieRecoveryMs >= WIFI_ZOMBIE_COOLDOWN_MS)) {
        Serial.printf("[NetworkManager] Zombie WiFi suspected (MQTT offline %lu s, no HTTP/WS traffic) — forcing STA reconnect.\n",
                      mqttOfflineMs / 1000UL);
        _lastZombieRecoveryMs = now;
        _wifiGotIp = false;
        _wifiDisconnectStartMs = now ? now : 1;
        _lastReconnectAttemptMs = now;
        _wifiReconnectCount++;
        WiFi.disconnect(false, false);
        WiFi.setSleep(false);
        WiFi.setHostname(_deviceName.c_str());
        WiFi.begin(_wifiSsid.c_str(), _wifiPassword.c_str());
    }
}

void NetworkManager::loop() {
    unsigned long now = millis();

    // Reload cached network credentials safely in NetworkTask context
    if (_netConfigDirty) {
        _netConfigDirty = false;
        loadCachedNetworkConfig();
    }

    // Clear double-reset RTC marker after 4 seconds of stable uptime
    if (!_resetMarkerCleared && (now - _bootTime > 4000UL)) {
        rtcMagic = 0;
        rtcResetCount = 0;
        _resetMarkerCleared = true;
    }

    // Handle scheduled restarts (rollover-safe)
    if (_shouldRestart && (long)(now - _restartTime) >= 0) {
        Serial.println("[NetworkManager] Restarting now...");
        delay(100);
        ESP.restart();
    }

    // Active Wi-Fi watchdog & reconnect state machine
    handleWiFiWatchdog();

    // Throttle WebSocket client cleanup to 1 Hz (instead of 500 Hz)
    if (now - _lastWsCleanup >= 1000UL) {
        _lastWsCleanup = now;
        _ws.cleanupClients(2);
    }

    // Periodic telemetry WebSocket broadcast ONLY when at least one WS client is connected
    if (_ws.count() > 0) {
        unsigned long interval = _wasMoving ? 100UL : 500UL;
        if (now - _lastBroadcast >= interval) {
            MotionTelemetry t = motion.getTelemetry();
            _wasMoving = t.moving;
            _lastBroadcast = now;
            broadcastTelemetry(t);
        }
    }
}

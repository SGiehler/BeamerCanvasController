#include "ConfigManager.h"
#include <Preferences.h>
#include <algorithm>

ConfigManager configManager;

ConfigManager::ConfigManager() {
    _mutex = xSemaphoreCreateMutex();
    setDefaults();
}

void ConfigManager::setDefaults() {
    _config.deviceName = "BeamerShutter";
    _config.wifiSsid = "";
    _config.wifiPassword = "";
    _config.apPassword = "t3trEfqRfGC";

    _config.mqttEnabled = false;
    _config.mqttUseTls = false;
    _config.mqttHost = "";
    _config.mqttPort = 1883;
    _config.mqttUser = "";
    _config.mqttPassword = "";
    _config.mqttClientId = "BeamerShutter";
    _config.mqttTopic = "beamershutter";
    _config.haDiscovery = true;

    _config.maxTravelMm = 180.0f;
    _config.maxSpeedMmS = 12.0f;
    _config.accelerationMmS2 = 6.0f;
    _config.homingSpeedMmS = 9.0f;
    _config.homingBackoffMm = 3.0f;
    _config.disableOnStandstill = true;

    const uint8_t defaultSgThrs[4] = {3, 3, 5, 5};
    for (int i = 0; i < 4; i++) {
        _config.steppers[i].sgThrs = defaultSgThrs[i];
        _config.steppers[i].current = 600;
        _config.steppers[i].microsteps = 16;
        _config.steppers[i].invertDir = false; // 180° mirrored motor mounting means all 4 motors rotate in identical direction
    }

    _config.presets.clear();
    _config.presets.push_back({"16:9", 0.0f});
    _config.presets.push_back({"VistaVision 1.85:1", 22.0f});
    _config.presets.push_back({"VistaVision 2:1", 65.0f});
    _config.presets.push_back({"21:9", 140.0f});
    _config.presets.push_back({"Cinescope 2.35:1", 143.0f});
    _config.presets.push_back({"Cinescope 2.4:1", 152.0f});
}

void ConfigManager::begin() {
    load();
}

void ConfigManager::load() {
    if (xSemaphoreTake(_mutex, portMAX_DELAY) == pdTRUE) {
        Preferences prefs;
        if (prefs.begin("bshutter", true)) { // read-only
            _config.deviceName = prefs.getString("devName", _config.deviceName);
            _config.wifiSsid = prefs.getString("wifiSsid", _config.wifiSsid);
            _config.wifiPassword = prefs.getString("wifiPass", _config.wifiPassword);
            _config.apPassword = prefs.getString("apPass", _config.apPassword);

            _config.mqttEnabled = prefs.getBool("mqttEn", _config.mqttEnabled);
            _config.mqttUseTls = prefs.getBool("mqttTls", _config.mqttUseTls);
            _config.mqttHost = prefs.getString("mqttHost", _config.mqttHost);
            _config.mqttPort = prefs.getUShort("mqttPort", _config.mqttPort);
            _config.mqttUser = prefs.getString("mqttUser", _config.mqttUser);
            _config.mqttPassword = prefs.getString("mqttPass", _config.mqttPassword);
            _config.mqttClientId = prefs.getString("mqttId", _config.mqttClientId);
            _config.mqttTopic = prefs.getString("mqttTopic", _config.mqttTopic);
            _config.haDiscovery = prefs.getBool("haDisc", _config.haDiscovery);

            _config.maxTravelMm = prefs.getFloat("maxTravel", _config.maxTravelMm);
            _config.maxSpeedMmS = prefs.getFloat("maxSpeed", _config.maxSpeedMmS);
            _config.accelerationMmS2 = prefs.getFloat("accel", _config.accelerationMmS2);
            _config.homingSpeedMmS = prefs.getFloat("homeSpd", _config.homingSpeedMmS);
            _config.homingBackoffMm = prefs.getFloat("homeBoff", _config.homingBackoffMm);
            _config.disableOnStandstill = prefs.getBool("disStand", _config.disableOnStandstill);

            for (int i = 0; i < 4; i++) {
                char key[16];
                snprintf(key, sizeof(key), "sg_%d", i);
                _config.steppers[i].sgThrs = prefs.getUChar(key, _config.steppers[i].sgThrs);

                snprintf(key, sizeof(key), "cur_%d", i);
                _config.steppers[i].current = prefs.getUShort(key, _config.steppers[i].current);

                snprintf(key, sizeof(key), "ms_%d", i);
                _config.steppers[i].microsteps = prefs.getUShort(key, _config.steppers[i].microsteps);

                snprintf(key, sizeof(key), "inv_%d", i);
                _config.steppers[i].invertDir = prefs.getBool(key, _config.steppers[i].invertDir);
            }

            String presetsJson = prefs.getString("presets", "");
            if (presetsJson.length() > 0) {
                JsonDocument doc;
                DeserializationError err = deserializeJson(doc, presetsJson);
                if (!err && doc.is<JsonArray>()) {
                    _config.presets.clear();
                    JsonArray arr = doc.as<JsonArray>();
                    for (JsonObject p : arr) {
                        Preset preset;
                        preset.name = p["name"].as<String>();
                        preset.position = p["pos"].as<float>();
                        _config.presets.push_back(preset);
                    }
                    std::sort(_config.presets.begin(), _config.presets.end(), [](const Preset& a, const Preset& b) {
                        return a.position < b.position;
                    });
                }
            }

            prefs.end();
        }
        xSemaphoreGive(_mutex);
    }
}

void ConfigManager::save() {
    if (xSemaphoreTake(_mutex, portMAX_DELAY) == pdTRUE) {
        Preferences prefs;
        if (prefs.begin("bshutter", false)) { // read-write
            prefs.putString("devName", _config.deviceName);
            prefs.putString("wifiSsid", _config.wifiSsid);
            prefs.putString("wifiPass", _config.wifiPassword);
            prefs.putString("apPass", _config.apPassword);

            prefs.putBool("mqttEn", _config.mqttEnabled);
            prefs.putBool("mqttTls", _config.mqttUseTls);
            prefs.putString("mqttHost", _config.mqttHost);
            prefs.putUShort("mqttPort", _config.mqttPort);
            prefs.putString("mqttUser", _config.mqttUser);
            prefs.putString("mqttPass", _config.mqttPassword);
            prefs.putString("mqttId", _config.mqttClientId);
            prefs.putString("mqttTopic", _config.mqttTopic);
            prefs.putBool("haDisc", _config.haDiscovery);

            prefs.putFloat("maxTravel", _config.maxTravelMm);
            prefs.putFloat("maxSpeed", _config.maxSpeedMmS);
            prefs.putFloat("accel", _config.accelerationMmS2);
            prefs.putFloat("homeSpd", _config.homingSpeedMmS);
            prefs.putFloat("homeBoff", _config.homingBackoffMm);
            prefs.putBool("disStand", _config.disableOnStandstill);

            for (int i = 0; i < 4; i++) {
                char key[16];
                snprintf(key, sizeof(key), "sg_%d", i);
                prefs.putUChar(key, _config.steppers[i].sgThrs);

                snprintf(key, sizeof(key), "cur_%d", i);
                prefs.putUShort(key, _config.steppers[i].current);

                snprintf(key, sizeof(key), "ms_%d", i);
                prefs.putUShort(key, _config.steppers[i].microsteps);

                snprintf(key, sizeof(key), "inv_%d", i);
                prefs.putBool(key, _config.steppers[i].invertDir);
            }

            // Save presets as JSON
            JsonDocument doc;
            JsonArray arr = doc.to<JsonArray>();
            for (const auto& p : _config.presets) {
                JsonObject obj = arr.add<JsonObject>();
                obj["name"] = p.name;
                obj["pos"] = p.position;
            }
            String presetsJson;
            serializeJson(doc, presetsJson);
            prefs.putString("presets", presetsJson);

            prefs.end();
        }
        xSemaphoreGive(_mutex);
    }
}

void ConfigManager::factoryReset() {
    if (xSemaphoreTake(_mutex, portMAX_DELAY) == pdTRUE) {
        Preferences prefs;
        if (prefs.begin("bshutter", false)) {
            prefs.clear();
            prefs.end();
        }
        setDefaults();
        xSemaphoreGive(_mutex);
    }
    save();
}

DeviceConfig ConfigManager::getConfig() {
    DeviceConfig copy;
    if (xSemaphoreTake(_mutex, portMAX_DELAY) == pdTRUE) {
        copy = _config;
        xSemaphoreGive(_mutex);
    }
    return copy;
}

void ConfigManager::setConfig(const DeviceConfig& newConfig) {
    DeviceConfig validated = newConfig;
    validated.homingSpeedMmS = constrain(validated.homingSpeedMmS, 5.0f, 25.0f);
    validated.maxSpeedMmS = constrain(validated.maxSpeedMmS, 5.0f, 30.0f);
    validated.accelerationMmS2 = constrain(validated.accelerationMmS2, 1.0f, 50.0f);
    validated.homingBackoffMm = constrain(validated.homingBackoffMm, 1.0f, 20.0f);
    validated.maxTravelMm = constrain(validated.maxTravelMm, 10.0f, 1000.0f);
    for (int i = 0; i < 4; i++) {
        validated.steppers[i].current = constrain(validated.steppers[i].current, (uint16_t)100, (uint16_t)1500);
    }
    if (xSemaphoreTake(_mutex, portMAX_DELAY) == pdTRUE) {
        _config = validated;
        xSemaphoreGive(_mutex);
    }
    save();
}

String ConfigManager::exportJson() {
    DeviceConfig c = getConfig();
    JsonDocument doc;

    doc["device_name"] = c.deviceName;

    JsonObject wifi = doc["wifi"].to<JsonObject>();
    wifi["ssid"] = c.wifiSsid;
    wifi["password"] = "";
    wifi["has_password"] = c.wifiPassword.length() > 0;
    wifi["ap_password"] = "";
    wifi["has_ap_password"] = c.apPassword.length() > 0;

    JsonObject mqtt = doc["mqtt"].to<JsonObject>();
    mqtt["enabled"] = c.mqttEnabled;
    mqtt["use_tls"] = c.mqttUseTls;
    mqtt["host"] = c.mqttHost;
    mqtt["port"] = c.mqttPort;
    mqtt["user"] = c.mqttUser;
    mqtt["password"] = "";
    mqtt["has_password"] = c.mqttPassword.length() > 0;
    mqtt["client_id"] = c.mqttClientId;
    mqtt["topic"] = c.mqttTopic;
    mqtt["ha_discovery"] = c.haDiscovery;

    JsonObject mechanics = doc["mechanics"].to<JsonObject>();
    mechanics["max_travel"] = c.maxTravelMm;
    mechanics["max_speed"] = c.maxSpeedMmS;
    mechanics["accel"] = c.accelerationMmS2;
    mechanics["homing_speed"] = c.homingSpeedMmS;
    mechanics["homing_backoff"] = c.homingBackoffMm;
    mechanics["disable_on_standstill"] = c.disableOnStandstill;

    JsonArray stArr = doc["steppers"].to<JsonArray>();
    for (int i = 0; i < 4; i++) {
        JsonObject st = stArr.add<JsonObject>();
        st["sg_thrs"] = c.steppers[i].sgThrs;
        st["current"] = c.steppers[i].current;
        st["microsteps"] = c.steppers[i].microsteps;
        st["invert_dir"] = c.steppers[i].invertDir;
    }

    JsonArray psArr = doc["presets"].to<JsonArray>();
    std::vector<Preset> sortedPresets = c.presets;
    std::sort(sortedPresets.begin(), sortedPresets.end(), [](const Preset& a, const Preset& b) {
        return a.position < b.position;
    });
    for (const auto& p : sortedPresets) {
        JsonObject obj = psArr.add<JsonObject>();
        obj["name"] = p.name;
        obj["pos"] = p.position;
    }

    String output;
    serializeJsonPretty(doc, output);
    return output;
}

bool ConfigManager::importJson(const String& jsonString, String& errorOut) {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, jsonString);
    if (err) {
        errorOut = String("JSON parse error: ") + err.c_str();
        return false;
    }

    DeviceConfig c = getConfig();

    if (!doc["device_name"].isNull()) {
        c.deviceName = doc["device_name"].as<String>();
    }

    if (doc["wifi"].is<JsonObject>()) {
        JsonObject wifi = doc["wifi"].as<JsonObject>();
        if (!wifi["ssid"].isNull()) c.wifiSsid = wifi["ssid"].as<String>();
        if (!wifi["password"].isNull()) {
            String pw = wifi["password"].as<String>();
            if (pw.length() > 0 && pw != "******") {
                c.wifiPassword = pw;
            }
        }
        if (!wifi["ap_password"].isNull()) {
            String apPw = wifi["ap_password"].as<String>();
            if (apPw.length() > 0 && apPw != "******") {
                c.apPassword = apPw;
            }
        }
    }

    if (doc["mqtt"].is<JsonObject>()) {
        JsonObject mqtt = doc["mqtt"].as<JsonObject>();
        if (!mqtt["enabled"].isNull()) c.mqttEnabled = mqtt["enabled"].as<bool>();
        if (!mqtt["use_tls"].isNull()) c.mqttUseTls = mqtt["use_tls"].as<bool>();
        if (!mqtt["host"].isNull()) c.mqttHost = mqtt["host"].as<String>();
        if (!mqtt["port"].isNull()) c.mqttPort = mqtt["port"].as<uint16_t>();
        if (!mqtt["user"].isNull()) c.mqttUser = mqtt["user"].as<String>();
        if (!mqtt["password"].isNull()) {
            String mqttPw = mqtt["password"].as<String>();
            if (mqttPw.length() > 0 && mqttPw != "******") {
                c.mqttPassword = mqttPw;
            }
        }
        if (!mqtt["client_id"].isNull()) c.mqttClientId = mqtt["client_id"].as<String>();
        if (!mqtt["topic"].isNull()) c.mqttTopic = mqtt["topic"].as<String>();
        if (!mqtt["ha_discovery"].isNull()) c.haDiscovery = mqtt["ha_discovery"].as<bool>();
    }

    if (doc["mechanics"].is<JsonObject>()) {
        JsonObject mechanics = doc["mechanics"].as<JsonObject>();
        if (!mechanics["max_travel"].isNull()) c.maxTravelMm = constrain(mechanics["max_travel"].as<float>(), 10.0f, 1000.0f);
        if (!mechanics["max_speed"].isNull()) c.maxSpeedMmS = constrain(mechanics["max_speed"].as<float>(), 5.0f, 30.0f);
        if (!mechanics["accel"].isNull()) c.accelerationMmS2 = constrain(mechanics["accel"].as<float>(), 1.0f, 50.0f);
        if (!mechanics["homing_speed"].isNull()) c.homingSpeedMmS = constrain(mechanics["homing_speed"].as<float>(), 5.0f, 25.0f);
        if (!mechanics["homing_backoff"].isNull()) c.homingBackoffMm = constrain(mechanics["homing_backoff"].as<float>(), 1.0f, 20.0f);
        if (!mechanics["disable_on_standstill"].isNull()) c.disableOnStandstill = mechanics["disable_on_standstill"].as<bool>();
    }

    if (doc["steppers"].is<JsonArray>()) {
        JsonArray arr = doc["steppers"].as<JsonArray>();
        for (size_t i = 0; i < arr.size() && i < 4; i++) {
            JsonObject st = arr[i].as<JsonObject>();
            if (!st["sg_thrs"].isNull()) c.steppers[i].sgThrs = st["sg_thrs"].as<uint8_t>();
            if (!st["current"].isNull()) c.steppers[i].current = st["current"].as<uint16_t>();
            if (!st["microsteps"].isNull()) c.steppers[i].microsteps = st["microsteps"].as<uint16_t>();
            if (!st["invert_dir"].isNull()) c.steppers[i].invertDir = st["invert_dir"].as<bool>();
        }
    }

    if (doc["presets"].is<JsonArray>()) {
        JsonArray arr = doc["presets"].as<JsonArray>();
        c.presets.clear();
        for (JsonObject p : arr) {
            Preset preset;
            preset.name = p["name"].as<String>();
            preset.position = !p["pos"].isNull() ? p["pos"].as<float>() : (!p["position"].isNull() ? p["position"].as<float>() : 0.0f);
            c.presets.push_back(preset);
        }
        std::sort(c.presets.begin(), c.presets.end(), [](const Preset& a, const Preset& b) {
            return a.position < b.position;
        });
    }

    setConfig(c);
    return true;
}

std::vector<Preset> ConfigManager::getPresets() {
    std::vector<Preset> list;
    if (xSemaphoreTake(_mutex, portMAX_DELAY) == pdTRUE) {
        list = _config.presets;
        xSemaphoreGive(_mutex);
    }
    std::sort(list.begin(), list.end(), [](const Preset& a, const Preset& b) {
        return a.position < b.position;
    });
    return list;
}

bool ConfigManager::addOrUpdatePreset(const String& name, float position) {
    if (name.length() == 0) return false;
    bool found = false;
    if (xSemaphoreTake(_mutex, portMAX_DELAY) == pdTRUE) {
        for (auto& p : _config.presets) {
            if (p.name.equalsIgnoreCase(name)) {
                p.position = position;
                found = true;
                break;
            }
        }
        if (!found) {
            _config.presets.push_back({name, position});
        }
        std::sort(_config.presets.begin(), _config.presets.end(), [](const Preset& a, const Preset& b) {
            return a.position < b.position;
        });
        xSemaphoreGive(_mutex);
    }
    save();
    return true;
}

bool ConfigManager::deletePreset(const String& name) {
    bool removed = false;
    if (xSemaphoreTake(_mutex, portMAX_DELAY) == pdTRUE) {
        for (auto it = _config.presets.begin(); it != _config.presets.end(); ++it) {
            if (it->name.equalsIgnoreCase(name)) {
                _config.presets.erase(it);
                removed = true;
                break;
            }
        }
        xSemaphoreGive(_mutex);
    }
    if (removed) {
        save();
    }
    return removed;
}

float ConfigManager::getPresetPosition(const String& name) {
    float pos = -1.0f;
    if (xSemaphoreTake(_mutex, portMAX_DELAY) == pdTRUE) {
        for (const auto& p : _config.presets) {
            if (p.name.equalsIgnoreCase(name)) {
                pos = p.position;
                break;
            }
        }
        xSemaphoreGive(_mutex);
    }
    return pos;
}

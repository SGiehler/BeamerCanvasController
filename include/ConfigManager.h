#ifndef CONFIG_MANAGER_H
#define CONFIG_MANAGER_H

#include <Arduino.h>
#include <vector>
#include <ArduinoJson.h>

struct Preset {
    String name;
    float position; // mm
};

struct StepperAxisConfig {
    uint8_t sgThrs;      // StallGuard threshold (0-255)
    uint16_t current;    // RMS current in mA (e.g. 600)
    uint16_t microsteps; // Microsteps: 16, 32, 64, etc.
    bool invertDir;      // Direction invert flag
};

struct DeviceConfig {
    // Network & Device
    String deviceName;
    String wifiSsid;
    String wifiPassword;
    String apPassword;

    // MQTT
    bool mqttEnabled;
    bool mqttUseTls;
    String mqttHost;
    uint16_t mqttPort;
    String mqttUser;
    String mqttPassword;
    String mqttClientId;
    String mqttTopic;
    bool haDiscovery;

    // Mechanics & Motion Limits
    float maxTravelMm;
    float maxSpeedMmS;
    float accelerationMmS2;
    float homingSpeedMmS;
    float homingBackoffMm;
    bool disableOnStandstill;

    // 4 Stepper Axes: 0: X (Top Left), 1: Y (Top Right), 2: Z (Bottom Left), 3: A (Bottom Right)
    StepperAxisConfig steppers[4];

    // Presets
    std::vector<Preset> presets;
};

class ConfigManager {
public:
    ConfigManager();
    void begin();
    void load();
    void save();
    void factoryReset();

    DeviceConfig getConfig();
    void setConfig(const DeviceConfig& newConfig);

    // JSON export / import
    String exportJson();
    bool importJson(const String& jsonString, String& errorOut);

    // Preset management helpers
    std::vector<Preset> getPresets();
    bool addOrUpdatePreset(const String& name, float position);
    bool deletePreset(const String& name);
    float getPresetPosition(const String& name); // returns -1 if not found

private:
    void setDefaults();
    void savePresetsToPrefs();
    void loadPresetsFromPrefs();

    DeviceConfig _config;
    SemaphoreHandle_t _mutex;
};

extern ConfigManager configManager;

#endif // CONFIG_MANAGER_H

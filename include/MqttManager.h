#ifndef MQTT_MANAGER_H
#define MQTT_MANAGER_H

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include "ConfigManager.h"
#include "Commands.h"
#include "MotionController.h"

class MqttManager {
public:
    MqttManager();
    void begin(QueueHandle_t cmdQueue);
    void loop();
    void reloadConfig();

    void publishStatus(bool force = false);
    bool isConnected();
    unsigned long getOfflineDurationMs() const;
    uint32_t getReconnectCount() const { return _reconnectCount; }

private:
    void connect();
    void publishDiscovery();
    void onMessage(char* topic, byte* payload, unsigned int length);

    WiFiClient _wifiClient;
    WiFiClientSecure _wifiClientSecure;
    PubSubClient _client;
    QueueHandle_t _commandQueue;

    DeviceConfig _cachedConfig;
    volatile bool _configDirty;

    unsigned long _lastReconnectAttempt;
    unsigned long _lastStatusCheck;
    unsigned long _lastHeartbeat;
    unsigned long _lastPublishTime;
    unsigned long _mqttOfflineSinceMs;
    uint32_t _reconnectCount;
    bool _hasConnectedOnce;
    bool _wasWifiConnected;
    float _lastPublishedPosition;
    bool _lastPublishedHomed;
    bool _lastPublishedMoving;
    String _lastPublishedState;
    String _lastPublishedError;
    String _lastPublishedPreset;
};

extern MqttManager mqttManager;

#endif // MQTT_MANAGER_H

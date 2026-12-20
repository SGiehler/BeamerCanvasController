#ifndef NETWORK_MANAGER_H
#define NETWORK_MANAGER_H

#include <Arduino.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <AsyncTCP.h>
#include <LittleFS.h>
#include <esp_system.h>
#include "ConfigManager.h"
#include "Commands.h"
#include "MotionController.h"

class NetworkManager {
public:
    NetworkManager();
    void begin(QueueHandle_t cmdQueue);
    void loop();

    bool isApMode() const { return _isApMode; }
    bool isForcedAp() const { return _forceApMode; }
    bool isWifiConnected() const;
    String getIpAddress() const;
    size_t getWsClientCount() const { return _ws.count(); }
    void broadcastTelemetry(const MotionTelemetry& t);

    // Diagnostics
    const char* getResetReasonString() const;
    uint32_t getWifiDisconnectCount() const { return _wifiDisconnectCount; }
    uint32_t getWifiReconnectCount() const { return _wifiReconnectCount; }
    uint8_t getLastDisconnectReason() const { return _lastDisconnectReason; }

private:
    void checkDoubleReset();
    void loadCachedNetworkConfig();
    void connectWiFi();
    void startMdns();
    void handleWiFiWatchdog();
    void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info);
    void setupWebServer();
    void setupWebSocket();
    void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len);
    void handleWsMessage(void *arg, uint8_t *data, size_t len, AsyncWebSocketClient *client);

    AsyncWebServer _server;
    AsyncWebSocket _ws;
    QueueHandle_t _commandQueue;

    // Cached network credentials/settings (avoids repeated ConfigManager deep copies)
    String _deviceName;
    String _wifiSsid;
    String _wifiPassword;
    String _apPassword;

    bool _isApMode;
    bool _forceApMode;
    bool _tempFallbackApActive;
    bool _wasMoving;
    unsigned long _lastBroadcast;
    unsigned long _lastWsCleanup;
    unsigned long _bootTime;
    bool _resetMarkerCleared;
    volatile bool _shouldRestart;
    volatile unsigned long _restartTime;
    esp_reset_reason_t _resetReason;

    // Wi-Fi event & watchdog state (event flags written from sys_evt / AsyncTCP tasks)
    volatile bool _netConfigDirty;
    volatile bool _wifiGotIp;
    volatile bool _justConnected;
    volatile bool _justDisconnected;
    volatile bool _justLostIp;
    volatile bool _mdnsRestartNeeded;
    volatile bool _stopTempApNeeded;
    volatile uint8_t _lastDisconnectReason;
    volatile uint32_t _wifiDisconnectCount;
    volatile uint32_t _wifiLostIpCount;
    volatile unsigned long _wifiDisconnectStartMs;

    uint32_t _wifiReconnectCount;
    uint32_t _consecutiveReconnectFails;
    unsigned long _lastReconnectAttemptMs;
    volatile unsigned long _lastHttpActivityMs;
    unsigned long _lastZombieRecoveryMs;
};

extern NetworkManager networkManager;

#endif // NETWORK_MANAGER_H

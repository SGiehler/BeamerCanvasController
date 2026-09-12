#ifndef NETWORK_MANAGER_H
#define NETWORK_MANAGER_H

#include <Arduino.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <AsyncTCP.h>
#include <LittleFS.h>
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
    String getIpAddress() const;
    size_t getWsClientCount() const { return _ws.count(); }
    void broadcastTelemetry(const MotionTelemetry& t);

private:
    void checkDoubleReset();
    void connectWiFi();
    void setupWebServer();
    void setupWebSocket();
    void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len);
    void handleWsMessage(void *arg, uint8_t *data, size_t len, AsyncWebSocketClient *client);

    AsyncWebServer _server;
    AsyncWebSocket _ws;
    QueueHandle_t _commandQueue;

    bool _isApMode;
    bool _forceApMode;
    bool _wasMoving;
    unsigned long _lastBroadcast;
    unsigned long _bootTime;
    bool _resetMarkerCleared;
    bool _shouldRestart;
    unsigned long _restartTime;
};

extern NetworkManager networkManager;

#endif // NETWORK_MANAGER_H

# BeamerShutter v2

Next-generation ESP32-based 4-axis motorized masking controller for projection screens.

## Features

- **Hardware-Timed Step Generation**: Powered by `FastAccelStepper` on Core 1, completely eliminating CPU jitter caused by WiFi, MQTT, and WebSockets.
- **Sensorless Homing & Auto-Squaring**: Independent axis latching with TMC2209 StallGuard4. Each axis stops instantly upon hitting its physical mechanical stop while remaining axes continue to home.
- **Collision Protection**: Active StallGuard monitoring during travel immediately emergency-stops all axes upon unexpected resistance or obstruction.
- **Dual-Core Architecture**:
  - **Core 1**: Real-time motion engine, sub-millisecond DIAG pin sampling, and state machine.
  - **Core 0**: WiFi, AsyncWebServer, WebSockets, PubSubClient MQTT, and Preferences storage.
- **Smart Home Integration**:
  - Home Assistant MQTT Auto-Discovery (Cover, Presets Select, Action Buttons, Diagnostic Sensors).
  - Comprehensive MQTT topics with backward compatibility (`set`, `move`, `preset/set`, `home`, `stop`).
- **Single-Page WebUI & Telemetry**:
  - Real-time WebSocket telemetry with polling fallback.
  - Live StallGuard `SG_RESULT` gauge and multi-axis graph.
  - Interactive visual screen masking animation.
  - Preset manager (create, modify, delete format presets).
  - JSON configuration export and import.
  - Non-blocking double-reset AP recovery mode.
  - Web-based OTA update for firmware and LittleFS filesystem.

---

## Hardware Pinout

| Function | ESP32 GPIO | Mode | Description |
| :--- | :--- | :--- | :--- |
| **UART RX** | GPIO 16 | Hardware Serial2 RX | Shared TMC2209 single-wire UART |
| **UART TX** | GPIO 17 | Hardware Serial2 TX | Shared TMC2209 single-wire UART |
| **ENABLE** | GPIO 4 | Output (Active LOW) | Shared driver enable (disabled during idle) |
| **Axis X (Top Left)** | | | **TMC2209 Address: `0b00` (0)** |
| ↳ Step | GPIO 25 | Output | Hardware Step Pulse |
| ↳ Dir | GPIO 5 | Output | Direction |
| ↳ DIAG | GPIO 39 | Input (GPI) | StallGuard4 active HIGH |
| **Axis Y (Top Right)** | | | **TMC2209 Address: `0b01` (1)** |
| ↳ Step | GPIO 27 | Output | Hardware Step Pulse |
| ↳ Dir | GPIO 23 | Output | Direction |
| ↳ DIAG | GPIO 36 | Input (GPI) | StallGuard4 active HIGH |
| **Axis Z (Bottom Left)** | | | **TMC2209 Address: `0b10` (2)** |
| ↳ Step | GPIO 14 | Output | Hardware Step Pulse |
| ↳ Dir | GPIO 19 | Output | Direction |
| ↳ DIAG | GPIO 34 | Input (GPI) | StallGuard4 active HIGH |
| **Axis A (Bottom Right)** | | | **TMC2209 Address: `0b11` (3)** |
| ↳ Step | GPIO 26 | Output | Hardware Step Pulse |
| ↳ Dir | GPIO 18 | Output | Direction |
| ↳ DIAG | GPIO 35 | Input (GPI) | StallGuard4 active HIGH |

> **Note**: GPIO 34, 35, 36, and 39 are input-only (GPI) pins without internal pullups/pulldowns. The TMC2209 drives DIAG actively HIGH on stall.

---

## Mechanics

- **Lead Screw**: 4x T8x8 trapezoidal lead screws (8 mm pitch per revolution).
- **Stepper Motor**: 1.8° step angle (200 full steps per revolution).
- **Base Resolution**: 25 full steps / mm.
- **Microstepping**: Default 16x microsteps &rarr; 400 steps/mm.

---

## MQTT API

Base Topic default: `beamershutter`

### Subscribe Topics
- `beamershutter/set`: Target position in mm (e.g. `120.0`)
- `beamershutter/move`: Target position in mm (legacy support)
- `beamershutter/preset/set`: Preset name (e.g. `"16:9"`, `"21:9"`, `"Max"`)
- `beamershutter/home`: Initiates auto-squaring homing sequence
- `beamershutter/stop`: Emergency stop

### Publish Topics
- `beamershutter/status`: JSON object:
  ```json
  {
    "position": 120.0,
    "target": 120.0,
    "homed": true,
    "moving": false,
    "state": "IDLE",
    "preset": "16:9",
    "error": "NONE"
  }
  ```
- `beamershutter/position`: Raw position string (e.g. `120.0`)
- `beamershutter/availability`: `online` or `offline`

---

## REST & WebSocket API

- `GET /api/status`: Returns system telemetry, motor positions, DIAG pin states, SG values, and presets.
- `POST /api/home`: Triggers homing.
- `POST /api/stop`: Emergency stop.
- `POST /api/move`: Move by position (`pos=XX`) or preset (`preset=NAME`).
- `GET /api/config`: Export configuration as JSON.
- `POST /api/config`: Import / save configuration JSON.
- `GET /api/config/export`: Download configuration file attachment.
- `POST /api/config/import`: Upload / import configuration JSON.
- `POST /api/presets`: Add or update a format preset.
- `POST /api/presets/delete`: Delete a preset.
- `POST /api/factory_reset`: Reset all parameters to defaults and restart.
- `POST /api/restart`: Restart ESP32.
- `WS /ws`: Real-time bidirectional WebSocket telemetry and control.

---

## Build & CI/CD

```bash
# Build firmware binary
pio run

# Build LittleFS filesystem image
pio run -t buildfs

# Flash firmware and LittleFS to connected ESP32
pio run -t upload
pio run -t uploadfs
```

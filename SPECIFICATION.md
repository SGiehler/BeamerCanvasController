# BeamerCanvas v2 — Technische Spezifikation & Systemarchitektur

## 1. Übersicht & Zielsetzung

**BeamerCanvas** ist eine intelligente, ESP32-basierte Motorsteuerung für eine motorisierte 4-Achsen-Beamerleinwand-Maskierung (symmetrische Horizontal- bzw. Vertikalblenden). 

Das System treibt über 4 unabhängige TMC2209-Schrittmotortreiber (im UART-Modus) 4 Trapezgewindespindeln (T8x8) mit Linearschlitten an:
- **Obere Blende**: Angetrieben durch 2 Motoren (Links & Rechts), magnetisch an U-Blechen befestigt.
- **Untere Blende**: Angetrieben durch 2 Motoren (Links & Rechts), magnetisch an U-Blechen befestigt.

### Kernziele des Redesigns (v2)
1. **Beseitigung von Schrittverlusten & Stall-Fehlern**:
   - Ablösung von softwarebasiertem Step-Pulsing (`SpeedyStepper` in `loop()`) durch hardware-timer-gesteuertes Step-Pulsing (`FastAccelStepper` oder hardwareunterstützter FreeRTOS-Task).
   - Beseitigung von CPU-Timing-Jitter, der durch WLAN, MQTT und WebServer verursacht wurde und zu falschen StallGuard-Auslösungen führte.
2. **Zuverlässiges sensorloses Homing (StallGuard4)**:
   - Gleichzeitiger Start aller 4 Motoren in Richtung mechanischer Endanschlag.
   - **Individuelles Stoppen & Einrasten**: Sobald eine Achse den Anschlag erreicht (DIAG-Puls = HIGH), stoppt diese Achse sofort mikroschrittgenau, während die verbleibenden Achsen weiterlaufen, bis alle 4 Achsen ihren Anschlag erreicht haben (Auto-Squaring).
   - Einstellbare Homing-Geschwindigkeit (mit ausreichender Drehzahl für verlässliche Gegen-EMK / Back-EMF).
   - Frei konfigurierbare Backoff-Distanz (z. B. 2–5 mm freifahren) und Nullpunkt-Kalibrierung.
3. **Symmetrischer Normalbetrieb**:
   - Absolut synchrone Fahrt aller 4 Motoren auf eine gemeinsame mm-Position bzw. auf formatbasierte Presets (z. B. 16:9, 21:9).
   - Not-Halt bei Hindernissen (Stall während Normalfahrt): Sofortiger Stopp aller Achsen, Fehlerstatus "STALL_ERROR", Alarm via MQTT/WebUI, erneutes Homing erforderlich.
4. **Smart Home & MQTT (Primäre Steuerung)**:
   - Preset-Auswahl (z. B. "16:9", "21:9", "Custom").
   - Millimetergenaue Positionierung (z. B. `0.0` bis `max_travel`).
   - Home Assistant Auto-Discovery (Cover & Select / Button Entitäten).
   - Abwärtskompatible Topics für bestehende Automationen (`/beamershutter/move`, `/beamershutter/home`, `/beamershutter/stop`).
5. **WebUI für Setup & Diagnose**:
   - Modernes, aufgeräumtes Interface für Kalibrierung, Tastersteuerung und Diagnose (Live SG-Werte, DIAG-Pins).
   - WebSocket-Kommunikation für latenzfreie Datenübertragung, mit Polling-Fallback.
   - Config-Export & Import als JSON-Datei (analog zu *paketkasten-modern-mainboard*).
   - Factory Reset & sicherer Double-Reset Recovery Modus (AP-Fallback ohne Boot-Blockierung).
6. **Entwicklung & CI/CD**:
   - GitHub Actions Workflow zur automatischen Erstellung von `firmware.bin`, `littlefs.bin` und `complete-firmware.bin` (merged Flash-Image) sowie GitHub-Releases bei Tags (`v*`).

---

## 2. Hardware-Spezifikation & Pin-Belegung

### 2.1 Mikrocontroller & Board
- **Plattform**: ESP32 VN IoT UNO / ESP32-WROOM-32 (240 MHz Dual-Core, 4 MB Flash).
- **Dateisystem**: LittleFS (`min_spiffs.csv` oder custom 4MB OTA-Partitionierung mit 2x 1.4MB App + LittleFS).
- **Spannungsversorgung**: 12V / 24V für Stepper-Treiber; 5V/3.3V Step-Down für ESP32.

### 2.2 Pinout-Tabelle

| Funktion | ESP32 GPIO | Richtung / Modus | Beschreibung |
| :--- | :--- | :--- | :--- |
| **UART RX** | GPIO 16 | Hardware Serial2 RX | Shared UART Bus für alle 4x TMC2209 |
| **UART TX** | GPIO 17 | Hardware Serial2 TX | Shared UART Bus für alle 4x TMC2209 |
| **ENABLE** | GPIO 4 | Ausgang (Active LOW) | Gemeinsamer Treiber-Enable (konfigurierbar für Standstill) |
| **Achse X** (Oben Links) | | | **TMC2209 UART-Adresse: `0b00` (0)** |
| ↳ Step | GPIO 25 | Ausgang | Hardware Step Puls |
| ↳ Dir | GPIO 5 | Ausgang | Richtung (per Software invertierbar) |
| ↳ DIAG / Stall | GPIO 39 | Eingang (GPI) | StallGuard4 Ausgang (Aktiv HIGH bei Stall) |
| **Achse Y** (Oben Rechts) | | | **TMC2209 UART-Adresse: `0b01` (1)** |
| ↳ Step | GPIO 27 | Ausgang | Hardware Step Puls |
| ↳ Dir | GPIO 23 | Ausgang | Richtung (per Software invertierbar) |
| ↳ DIAG / Stall | GPIO 36 | Eingang (GPI) | StallGuard4 Ausgang (Aktiv HIGH bei Stall) |
| **Achse Z** (Unten Links) | | | **TMC2209 UART-Adresse: `0b10` (2)** |
| ↳ Step | GPIO 14 | Ausgang | Hardware Step Puls |
| ↳ Dir | GPIO 19 | Ausgang | Richtung (per Software invertierbar) |
| ↳ DIAG / Stall | GPIO 34 | Eingang (GPI) | StallGuard4 Ausgang (Aktiv HIGH bei Stall) |
| **Achse A** (Unten Rechts) | | | **TMC2209 UART-Adresse: `0b11` (3)** |
| ↳ Step | GPIO 26 | Ausgang | Hardware Step Puls |
| ↳ Dir | GPIO 18 | Ausgang | Richtung (per Software invertierbar) |
| ↳ DIAG / Stall | GPIO 35 | Eingang (GPI) | StallGuard4 Ausgang (Aktiv HIGH bei Stall) |

> [!NOTE]
> Die ESP32-Pins 34, 35, 36 und 39 sind reine Eingangspins (GPI) ohne interne Pull-Up/Pull-Down-Widerstände. Der TMC2209 treibt seinen DIAG-Pin als Push-Pull-Ausgang aktiv auf HIGH, wenn ein Stall erkannt wird.

---

## 3. Kinematik & Mechanische Parameter

- **Spindel**: Trapezgewindespindel T8x8 (Steigung = 8,0 mm pro Umdrehung).
- **Schrittmotor**: 1,8° Schrittwinkel (200 Vollschritte / Umdrehung).
- **Basisschritte**: `200 Schritte / 8 mm = 25 Vollschritte/mm`.
- **Mikroschritte**: Standard 16 oder 64 Mikroschritte (z. B. bei 64 Mikroschritten: `25 * 64 = 1600 Schritte/mm`).
- **Verfahrweg**: `0.0 mm` bis `max_travel` (Standard: 180,0 mm).
- **Geschwindigkeiten & Beschleunigung**:
  - Max. Fahrgeschwindigkeit: 12.0 mm/s (konfigurierbar).
  - Beschleunigung: 6.0 mm/s² (konfigurierbar).
  - Homing-Geschwindigkeit: 8.0 – 10.0 mm/s (ausreichend für StallGuard-Erkennung).
  - Homing-Backoff: 3.0 mm (Freifahren vom Anschlag).

---

## 4. TMC2209 & StallGuard4 Sensorless Homing

### 4.1 Ursachenanalyse der Fehler im alten System
1. **SpeedyStepper im Polling-Loop**: Step-Erzeugung hing vom Haupt-Loop ab. WLAN-Traffic, HTTP-Handling und JSON-Parsing verzögerten die Mikroschritte, was zu instantanen Geschwindigkeitsabbrüchen führte. Dadurch brach die Gegen-EMK ein und der TMC2209 meldete einen falschen Lastsprung (False Stall).
2. **Flüchtiger DIAG-Puls**: Sobald ein Motor blockiert oder stoppt (Drehzahl = 0), verschwindet die Gegen-EMK und der DIAG-Pin springt wieder auf LOW. Wenn das System den Stall nicht als verriegelten Zustand im Speicher festhält (`stalled[i] = true`), glaubt das System, der Motor sei wieder frei.
3. **Zu geringe Homing-Drehzahl**: Bei 3 mm/s (Viertel-Geschwindigkeit) erzeugen kleine NEMA 17 Motoren nicht genug Gegen-EMK für StallGuard4.
4. **Driver Disable im Stillstand**: Das unüberlegte Abschalten des Enable-Pins trennte den Haltestrom, wodurch die Achsen unter Eigengewicht oder Vorspannung Mikroschritte verloren.

### 4.2 Neue Treiber-Konfiguration (pro Achse)
- **Modus**: StealthChop aktiviert (`en_spreadCycle(false)` – Voraussetzung für StallGuard4).
- **Strom**:
  - `rms_current(irun)`: Fahrstrom (Standard: 600 mA).
  - `ihold(ihold)`: Standby-Haltestrom über TMC2209-Registersatz (z. B. 30–50% von `irun`), falls Treiber aktiv bleibt.
- **TCOOLTHRS**: Geschwindigkeitsgrenze, ab der CoolStep / StallGuard aktiv ist (auf passenden TSTEP-Wert zur Homing-Geschwindigkeit gesetzt).
- **SGTHRS**: StallGuard-Schwelle (0–255; 0 = geringste Empfindlichkeit, 255 = höchste Empfindlichkeit; separat konfigurierbar für X, Y, Z, A).
- **Enable-Pin Logik**:
  - Im Fahrbetrieb immer aktiv (LOW).
  - Im Stillstand: Konfigurierbare Option *"Treiber im Leerlauf abschalten"* (Default: Aktiv/Abschalten, da Spindeln selbsthemmend sind).

### 4.3 Multi-Achsen Homing-Sequenz (Auto-Squaring)
1. Alle 4 Achsen starten synchron mit definierter Homing-Geschwindigkeit (Richtung -1).
2. Trefferprüfung per DIAG-Pin (mit anfänglicher Maskierung von ca. 200 ms gegen Anfahrspitzen).
3. Sobald Achse `i` anschlägt, wird Achse `i` sofort gestoppt und als `stalled` verriegelt.
4. Alle anderen Achsen laufen weiter, bis jede einzelne Achse ihren Endanschlag erreicht hat.
5. Nach Erreichen aller Anschläge fahren alle Achsen gemeinsam um `backoff_distance` frei.
6. Die Position wird als 0.0 mm kalibriert. Status wird auf `homed = true` gesetzt.

### 4.4 StallGuard im normalen Fahrbetrieb (Kollisionsschutz)
- Tritt während einer Fahrt auf Ziel-mm oder ein Preset ein Stall auf:
  - Sofortiger Not-Halt aller 4 Motoren.
  - Status `homed = false`, Fehlerflag `STALL_COLLISION_DETECTED`.
  - Alarm via MQTT und WebUI. Erneute Fahrt erst nach Re-Homing möglich.

---

## 5. Software-Architektur (FreeRTOS & ESP32)

### 5.1 Dual-Core Aufteilung
- **Core 1 (Echtzeit / Motion Core)**:
  - Hardware-Timer / FastAccelStepper Schrittgenerierung.
  - DIAG-Pin-Überwachung im Millisekunden-Takt.
  - Kollisionserkennung und Zustandsmaschine (IDLE, HOMING, MOVING, ERROR).
- **Core 0 (Netzwerk & System Core)**:
  - WiFi Management (STA mit Fallback auf AP).
  - AsyncWebServer & WebSocket-Server.
  - PubSubClient MQTT-Client.
  - ConfigManager (Preferences / NVS).
- **Thread-Safety**: Kommunikation zwischen Core 0 und Core 1 über FreeRTOS `QueueHandle_t commandQueue` und Mutex-geschützte Statusobjekte.

---

## 6. MQTT-Schnittstelle & Smart Home

### 6.1 Topics (Basis-Topic konfigurierbar, Default: `beamershutter`)
- **Status (Publish)**:
  - `beamershutter/status`: JSON mit `{ "position": 120.0, "homed": true, "moving": false, "state": "IDLE", "preset": "16:9", "error": "NONE" }`
  - `beamershutter/position`: Float (mm)
- **Steuerung (Subscribe)**:
  - `beamershutter/set` oder `/move`: Fährt auf mm-Position (0 bis maxTravel).
  - `beamershutter/preset/set`: Fährt auf Preset-Namen (z. B. `"16:9"`, `"21:9"`).
  - `beamershutter/home`: Startet Homing.
  - `beamershutter/stop`: Not-Halt.

### 6.2 Home Assistant MQTT Auto-Discovery
- Automatische Erkennung als:
  - **Cover**: Position 0–100%, Auf / Ab / Stop.
  - **Select**: Dropdown aller konfigurierten Presets.
  - **Button**: Homing starten, Not-Halt.
  - **Sensoren**: Diagnose, Position mm, Homed Status.

---

## 7. WebUI, Diagnose & System-Features

- **Frontend**: Schlankes Single-Page-UI in LittleFS mit WebSockets für Live-Telemetrie und REST-Endpoints.
- **Presets-Verwaltung**: Hinzufügen, Bearbeiten, Löschen von Presets mit Namen und mm-Werten.
- **TMC-Diagnose**: Anzeige der Live-StallGuard-Werte und DIAG-Pin-Zustände.
- **Config Backup / Restore**:
  - GET `/api/config/export`: Download der gesamten Konfiguration als JSON-Datei.
  - POST `/api/config/import`: Upload einer JSON-Datei zur Wiederherstellung.
- **Double-Reset Recovery**: Schneller 2-fach Klick auf Reset bootet im Notfall-AP ohne blockierende Boot-Verzögerung.
- **OTA Updates**: Web-basiertes Firmware- und LittleFS-Update.
- **Factory Reset**: Sicheres Zurücksetzen aller Einstellungen auf Werkswerte.

---

## 8. GitHub Actions CI/CD (Release-Pipeline)

Entspricht dem Standard des Flagship-Projekts `paketkasten-modern-mainboard`:
- `.github/workflows/release.yml`:
  - Automatische Erstellung bei Git-Tags (`v*`).
  - Kompilierung von Firmware (`pio run`) und Filesystem (`pio run -t buildfs`).
  - Erzeugung des merged Flash-Images `complete-firmware.bin` via `esptool.py merge_bin`.
  - Automatisches Release auf GitHub mit:
    - `firmware-vX.X.X.bin`
    - `littlefs-vX.X.X.bin`
    - `complete-firmware-vX.X.X.bin` (All-in-One Image für 1-Klick-Flash).

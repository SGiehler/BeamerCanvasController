# BeamerCanvas & BeamerShutter v2 — Technische Spezifikation & Systemarchitektur

## 1. Übersicht & Zielsetzung

**BeamerShutter v2** ist eine intelligente, ESP32-basierte Motorsteuerung für eine motorisierte 4-Achsen-Beamerleinwand-Maskierung (symmetrische Horizontal- bzw. Vertikalblenden). 

Das System treibt über 4 unabhängige TMC2209-Schrittmotortreiber (im UART-Modus) 4 Trapezgewindespindeln (T8x8) mit Linearschlitten an:
- **Obere Blende**: Angetrieben durch 2 Motoren (Achse X: Links, Achse Y: Rechts), magnetisch an U-Blechen befestigt.
- **Untere Blende**: Angetrieben durch 2 Motoren (Achse Z: Links, Achse A: Rechts), magnetisch an U-Blechen befestigt.

### Kernziele des Redesigns (v2)
1. **Beseitigung von Schrittverlusten & Stall-Fehlern**:
   - Ablösung von softwarebasiertem Step-Pulsing (`SpeedyStepper` in `loop()`) durch hardware-timer-gesteuertes Step-Pulsing (`FastAccelStepper` auf Core 1).
   - Beseitigung von CPU-Timing-Jitter, der durch WLAN, MQTT und WebServer verursacht wurde und zu falschen StallGuard-Auslösungen führte.
2. **Zuverlässiges sensorloses Homing (StallGuard4) mit Auto-Squaring**:
   - Gleichzeitiger Start aller 4 Motoren in Richtung mechanischer Endanschlag.
   - **Individuelles Stoppen & Einrasten**: Sobald eine Achse den Anschlag erreicht (DIAG-Puls = HIGH mit digitaler 3-Tick-Entprellung), stoppt diese Achse sofort mikroschrittgenau, während die verbleibenden Achsen weiterlaufen, bis alle 4 Achsen ihren Anschlag erreicht haben (Auto-Squaring).
   - Einstellbare Homing-Geschwindigkeit (mit ausreichender Drehzahl für verlässliche Gegen-EMK / Back-EMF).
   - Berücksichtigung der Schwerkraft-Asymmetrie zwischen oberer und unterer Blende.
   - Frei konfigurierbare Backoff-Distanz (z. B. 3.0 mm freifahren) und Nullpunkt-Kalibrierung.
3. **Symmetrischer Normalbetrieb**:
   - Absolut synchrone Fahrt aller 4 Motoren auf eine gemeinsame mm-Position bzw. auf formatbasierte Presets (z. B. 16:9, 21:9).
   - Not-Halt bei Hindernissen (Stall während Normalfahrt): Sofortiger Stopp aller Achsen, Fehlerstatus "STALL_ERROR", Alarm via MQTT/WebUI, erneutes Homing erforderlich.
4. **Smart Home & MQTT (Primäre Steuerung)**:
   - Preset-Auswahl (z. B. "16:9", "21:9", "Custom").
   - Millimetergenaue Positionierung (z. B. `0.0` bis `max_travel`).
   - Home Assistant Auto-Discovery (Cover mit OPEN/CLOSE/STOP, Select-Presets, Button- und Sensor-Entitäten).
   - Abwärtskompatible Topics für bestehende Automationen (`/beamershutter/move`, `/beamershutter/home`, `/beamershutter/stop`).
5. **WebUI für Setup & Diagnose**:
   - Modernes, aufgeräumtes Interface für Kalibrierung, Tastersteuerung und Diagnose (Live SG-Werte im Standstill, DIAG-Pins).
   - Einzelachsen-Jogging (`/api/jog`) für gefahrlose Werkbank-Tests mit Klebefähnchen.
   - WebSocket-Kommunikation für latenzfreie Datenübertragung, mit Polling-Fallback.
   - Config-Export & Import als JSON-Datei (analog zu *paketkasten-modern-mainboard*).
   - Factory Reset & sicherer Double-Reset Recovery Modus (AP-Fallback ohne Boot-Blockierung).
6. **Entwicklung & CI/CD**:
   - GitHub Actions Workflow zur automatischen Erstellung von `firmware.bin`, `littlefs.bin` und `complete-firmware.bin` (merged Flash-Image) sowie GitHub-Releases bei Tags (`v*`).

---

## 2. Hardware-Spezifikation & Pin-Belegung

### 2.1 Mikrocontroller & Board
- **Plattform**: ESP32 VN IoT UNO / ESP32-WROOM-32 (240 MHz Dual-Core, 4 MB Flash).
- **Dateisystem**: LittleFS (`partitions_4m.csv` mit 2x 1.3 MB App + LittleFS).
- **Spannungsversorgung**: 12V / 24V für Stepper-Treiber; 5V/3.3V Step-Down für ESP32.

### 2.2 Pinout-Tabelle

| Funktion | ESP32 GPIO | Richtung / Modus | Beschreibung |
| :--- | :--- | :--- | :--- |
| **UART RX** | GPIO 16 | Hardware Serial2 RX | Shared UART Bus für alle 4x TMC2209 |
| **UART TX** | GPIO 17 | Hardware Serial2 TX | Shared UART Bus für alle 4x TMC2209 (mit 1k Vorwiderstand) |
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
> Die ESP32-Pins 34, 35, 36 und 39 sind reine Eingangspins (GPI) ohne interne Pull-Up/Pull-Down-Widerstände. Der TMC2209 treibt seinen DIAG-Pin als Push-Pull-Ausgang aktiv auf HIGH, wenn ein Stall erkannt wird. Die Firmware implementiert eine 3-Millisekunden-Digital-Filterung, um induktive Chopper-Spikes zuverlässig zu unterdrücken.

---

## 3. Kinematik & Mechanische Parameter

### 3.1 Mechanischer Aufbau & Spindelausrichtung
- **Spindeltyp**: Trapezgewindespindel T8x8 (Steigung = 8,0 mm pro Umdrehung, 4 Gänge, 2 mm Teilung).
- **Selbsthemmung**: Die Trapezspindeln sind **zu 100% selbsthemmend**. Bei stromlosem Zustand (`ENABLE = HIGH`) bewegen sich die Schlitten und Maskenblenden durch Eigengewicht oder Tuchspannung absolut nicht. Das Abschalten im Stillstand (`disableOnStandstill = true`) ist daher mechanisch vollkommen sicher, spart Strom und verhindert Spulenfiepen.
- **Einbaugeometrie (Gespiegelt)**:
  - **Obere Motoren (X & Y)**: Die Motorwelle und Spindel zeigen nach **OBEN**.
  - **Untere Motoren (Z & A)**: Die Motoren sind um 180° vertikal gespiegelt montiert; die Motorwelle und Spindel zeigen nach **UNTEN**.
  - **Konsequenz**: Da beide Spindeln ein Rechtsgewinde besitzen und die Motoren zueinander um 180° gedreht sind, bewegen sich beide Blenden bei **identischer Motordrehrichtung** symmetrisch nach innen (zur Bildmitte / Endanschlag Homing 0.0 mm) bzw. nach außen (zum 16:9 Vollbild 180.0 mm)!
  - **Richtungs-Default**: Für alle 4 Achsen (X, Y, Z, A) gilt standardmäßig `invertDir = false`. Die Drehrichtung jeder Achse bleibt jedoch in der WebUI einzeln invertierbar.
- **Schrittmotor**: 1,8° Schrittwinkel (200 Vollschritte / Umdrehung).
- **Basisschritte**: `200 Schritte / 8 mm = 25 Vollschritte/mm`.
- **Mikroschritte**: Standard 64 Mikroschritte (`25 * 64 = 1600 Schritte/mm`).
- **Verfahrweg & Kinematik**:
  - `0.0 mm` (**Gehomter Zustand / 16:9 Vollbild**): Die Maskenblenden sind maximal geöffnet (volle Bildhöhe / keine Maskierung, 0 mm ist 16:9).
  - `180.0 mm / 185.0 mm` (**Maximal maskiert**): Die Maskenblenden fahren zur Bildmitte zusammen.
- **Format-Presets**:
  - **0 mm**: `16:9` (1.78:1 – volle Bildöffnung)
  - **22 mm**: `VistaVision 1.85:1`
  - **65 mm**: `VistaVision 2:1`
  - **140 mm**: `21:9` (2.33:1)
  - **143 mm**: `Cinescope 2.35:1`
  - **152 mm**: `Cinescope 2.4:1` (flachste Bildöffnung)
- **Geschwindigkeiten & Beschleunigung**:
  - Max. Fahrgeschwindigkeit: 12.0 mm/s (konfigurierbar).
  - Beschleunigung: 6.0 mm/s² (konfigurierbar).
  - Homing-Geschwindigkeit: 8.0 – 10.0 mm/s (ausreichend für StallGuard-Gegen-EMK).
  - Homing-Backoff: 3.0 mm (Freifahren vom Anschlag).

---

## 4. Schwerkraft-Asymmetrie & TMC2209 StallGuard4 Tuning

### 4.1 Einfluss der Schwerkraft
1. **Obere Blende (X & Y)**:
   - Fährt beim Homing nach unten (zur Bildmitte) **mit der Schwerkraft** ($F_{\text{Reibung}} - m \cdot g$).
   - Die Grundlast ist minimal, der `SG_RESULT` höher.
2. **Untere Blende (Z & A)**:
   - Fährt beim Homing nach oben (zur Bildmitte) **gegen die Schwerkraft** ($F_{\text{Reibung}} + m \cdot g$).
   - Die Grundlast ist höher, die Gegen-EMK entsprechend geringer (niedrigerer `SG_RESULT`).
   - Eine zu empfindliche Schwelle führt zum vorzeitigen Fehl-Stopp in der Luft.
3. **Erprobte Default-Werte**:
   - `sgThrs` Achse X (Oben Links): `3`
   - `sgThrs` Achse Y (Oben Rechts): `3`
   - `sgThrs` Achse Z (Unten Links): `5`
   - `sgThrs` Achse A (Unten Rechts): `5`
   - RMS-Strom: 600 mA (konfigurierbar pro Achse).
   - Standstill-Haltestrom: 50% via TMC2209 `rms_current(cur, 0.5f)` und `iholddelay(10)`.

### 4.2 Treiber-Konfiguration, TCOOLTHRS & StallGuard-Kalibrierung
- **Modus**: StealthChop aktiviert (`en_spreadCycle(false)` – zwingend für StallGuard4).
- **Dynamisches TCOOLTHRS (Abschaltung bei Kriechgang & Stillstand)**:
  - StallGuard4 basiert auf der coil-induzierten Gegen-EMK (Back-EMF). Bei Geschwindigkeiten $\approx 0$ bzw. im Stillstand ist die Gegen-EMK physikalisch bedingt **gleich 0** &rarr; `SG_RESULT = 0`.
  - Wenn `TCOOLTHRS` auf `0xFFFFF` stünde, würde der TMC2209 bei Stillstand sofort einen Stall erkennen und den DIAG-Pin dauerhaft auf HIGH ziehen!
  - Daher berechnet die Firmware `TCOOLTHRS` dynamisch bezogen auf die minimale Grenzgeschwindigkeit von **4.0 mm/s** (bei 400 Schritten/mm = 1.600 Schritte/s &rarr; $TSTEP \approx 7.500$):
    $$\text{TCOOLTHRS} = \frac{f_{\text{CLK}}}{\text{Schritte/s bei } 4.0\text{ mm/s}} = \frac{12\,000\,000}{1\,600} = 7\,500$$
  - Liegt die Geschwindigkeit unter 4.0 mm/s oder steht der Motor still ($TSTEP > TCOOLTHRS$), schaltet der TMC2209 StallGuard **in Hardware automatisch ab**. Der DIAG-Pin bleibt auf **LOW (OK)**, und Fehl-Stalls im Stillstand sind physikalisch ausgeschlossen.
- **SGTHRS-Kalibrierungsformel**:
  - Der Treiber löst einen Stall aus, sobald $SG\_RESULT \le 2 \times SGTHRS$ ist.
  - Im freien Lauf (bei 8–10 mm/s) liegt $SG\_RESULT$ je nach Motor und Last z. B. bei **80 bis 160**.
  - Am mechanischen Anschlag bricht die Rotation ab &rarr; $SG\_RESULT \to 0$.
  - Die optimale Schwelle für den Praxisbetrieb lautet:
    $$SGTHRS \approx \frac{SG\_RESULT_{\text{Normalfahrt}}}{3 \dots 4}$$
    *(Bei $SG\_RESULT \approx 100$ ist ein Wert von $SGTHRS \approx 15 \dots 25$ optimal).*
- **Driver Init Guard**: Meldet ein Treiber beim Booten nicht Version `0x21` (z. B. fehlende 12V/24V-Motorspannung oder defekter UART-Kontakt), wechselt das System sofort in `STATE_ERROR` mit `DRIVER_INIT_FAILED`. Homing und Fahrten werden gesperrt, um ein ungebremstes Crash-Fahren zu verhindern. *(Hinweis: TMC2209-Module beziehen ihre interne Logik/UART-Transceiver aus VMOT; 12V/24V müssen anliegen, damit die Treiber antworten).*

### 4.3 Multi-Achsen Homing-Sequenz (Auto-Squaring)
1. Alle 4 Achsen starten synchron mit definierter Homing-Geschwindigkeit (Richtung -1).
2. Prüfung der DIAG-Pins mit 250 ms Anfahr-Maskierung und 3-Tick-Digitalentprellung.
3. Sobald eine Achse mechanisch anschlägt, stoppt sie sofort mikroschrittgenau (`forceStopAndNewPosition(0)`) und verriegelt als `stalled`.
4. Alle anderen Achsen laufen weiter, bis jede Achse ihren Endanschlag erreicht hat (automatisches Geraderichten der U-Bleche).
5. Alle 4 Achsen fahren gemeinsam synchron die Backoff-Distanz (3.0 mm) frei.
6. Position wird auf `0.0 mm` kalibriert, Status wird `homed = true`.

### 4.4 Kollisionsschutz im Fahrbetrieb
- Tritt während einer normalen Fahrt ein Stall auf:
  - Sofortiger Not-Halt aller 4 Motoren.
  - Status `homed = false`, Fehlerflag `STALL_COLLISION_DETECTED: Axis X` (entsprechend der betroffenen Achse `X`, `Y`, `Z` oder `A`).
  - Alarm via MQTT und WebUI. Erneute Fahrt erst nach Re-Homing möglich.

---

## 5. Software-Architektur (FreeRTOS & Dual-Core)

### 5.1 Strikte Core-Trennung & Zero-Heap Architektur
- **Core 1 (Echtzeit / Motion Engine)**:
  - Läuft in der `MotionTask` mit Priorität `configMAX_PRIORITIES - 1`.
  - `FastAccelStepper` Hardware-Timer Schrittgenerierung.
  - DIAG-Pin-Überwachung im 1 kHz Takt mit 3-Tick-Filter (ausschließlich auf aktiv fahrenden Achsen `isRunning()`, um Fehlalarme durch ruhende Achsen auszuschließen).
  - **Zero-Heap-Policy**: Alle Fahr-, Kinematik- und Treiber-Parameter (`maxTravelMm`, `homingBackoffMm`, `_steppersCfg[4]`, etc.) werden als flache primitive Variablen gehalten. Keine Malloc/Free-Zyklen oder Mutex-Sperren während der Fahrt, beim Homing oder beim Konfigurieren der Treiber.
  - **Keine blockierenden UART-Reads während der Fahrt**: `SG_RESULT()` wird nicht sequentiell im Fahr-Loop abgefragt, um die 24 ms "Blindzeit" vollständig zu eliminieren. `SG_RESULT()` wird nur in `STATE_IDLE` für Standstill-Diagnose ausgelesen.
  - **Homing-Sicherheitsüberwachung**: Sowohl Homing-Fahrt als auch Homing-Backoff (5s Safety-Timeout) sind gegen unendliches Blockieren abgesichert.
- **Core 0 (Netzwerk & System)**:
  - Läuft in einer dedizierten `NetworkTask` (Core 0, Priorität 1), abgesichert durch den ESP32 Hardware Task Watchdog (`30 s`).
  - Gehärtetes Wi-Fi Management (`WiFi.setSleep(false)`, `WiFi.persistent(false)`, Event-gesteuerter Reconnect-Watchdog mit exponentiellem Backoff, Hard-Radio-Reset, Zombie-WiFi-Erkennung, temporärem `WIFI_AP_STA`-Fallback und sicherem Idle-Selbstheilungs-Reboot nach 10 Minuten Netzausfall).
  - AsyncWebServer (`CONFIG_ASYNC_TCP_RUNNING_CORE=0`) & WebSocket-Server (Telemetrie-Broadcast nur bei aktiven WS-Clients).
  - PubSubClient MQTT-Client (30 s Keepalive, Event-gesteuertes Config-Reload, 4 Hz Status-Check ohne 500-Hz-Heap-Allokationen).
  - ConfigManager (NVS / Preferences).
- **Thread-Safety**: Kommunikation zwischen Core 0 und Core 1 über FreeRTOS `QueueHandle_t commandQueue` und Mutex-geschützte Status-Telemetry.

---

## 6. MQTT-Schnittstelle & Smart Home

### 6.1 Topics & Live-Dokumentation (Basis-Topic: `beamershutter`)
- **Status (Publish)**:
  - `<base>/status`: JSON mit `{ "position": 120.0, "target": 120.0, "homed": true, "moving": false, "state": "IDLE", "preset": "16:9", "error": "NONE" }`
  - `<base>/position`: Float als Text (z. B. `120.0`)
  - `<base>/state`: Status-String (`IDLE`, `MOVING`, `HOMING_TRAVEL`, `ERROR`)
  - `<base>/availability`: LWT-Status (`online` / `offline`)
- **Steuerung (Subscribe)**:
  - `<base>/set` oder `/move`:
    - String-Befehle: `OPEN` (fährt auf maxTravel, 16:9), `CLOSE` (fährt auf 0.0 mm, gehomt), `STOP` (Not-Halt), `HOME` (Homing starten).
    - Numerische Werte: Fährt auf Zielposition in mm.
  - `<base>/preset/set`: Fährt auf Preset-Namen (z. B. `"16:9"`, `"21:9"`, `"Max"`).
  - `<base>/home`: Startet Homing.
  - `<base>/stop`: Sofortiger Not-Halt (setzt auch Fehlerstatus zurück).
  - `<base>/command`: Universalkommandos (`home`, `stop`, `open`, `close`, `move:<pos>`, `preset:<name>`, `jog:<axis>:<steps>[:<speed>]`, wobei `<axis>` als `X`, `Y`, `Z`, `A` oder `0`–`3` übergeben werden kann).
- **Rate-Limiting**: Positions-Updates während der Fahrt werden auf 500 ms gedrosselt. Zustands- und Fehleränderungen werden sofort publiziert.
- **Integrierte Live-Dokumentation**:
  - Im Tab **„MQTT“** der Weboberfläche befindet sich eine vollständige Dokumentations- und Referenztabelle aller Topics.
  - Die Topics in der Tabelle aktualisieren sich **live in Echtzeit**, sobald der Anwender das Basis-Topic im Eingabefeld ändert.

### 6.2 TLS / MQTTS Verschlüsselung
- **Sichere Verbindung (MQTTS)**: Unterstützt verschlüsselte Verbindungen über `WiFiClientSecure` (Standardport `8883`).
- **Lokale Zertifikate & Self-Signed**: Vorkonfiguriert mit `setInsecure()` – ermöglicht reibungslose Verbindungen zu lokalen Brokern (z. B. Home Assistant Mosquitto, eigener Raspberry Pi) ohne Ablaufprobleme durch hardcodierte Root-CAs.
- **Konfiguration**: In der WebUI und im NVS über die Checkbox *„Enable TLS / MQTTS“* oder automatische Aktivierung bei Port `8883`.

### 6.3 Home Assistant MQTT Auto-Discovery
- Automatische Erkennung als:
  - **Cover**: Position 0–100%, OPEN / CLOSE / STOP.
  - **Select**: Dropdown aller in der WebUI gespeicherten Presets.
  - **Button**: Homing starten, Not-Halt.
  - **Binary Sensor**: Homed Status (`devId_homed`).
  - **Sensoren**: Diagnose, Fehleranzeige (`devId_error`), Position in mm.

---

## 7. WebUI, Diagnose & Werkbank-Test

- **Frontend**: Schlankes Single-Page-UI in LittleFS mit WebSockets für Live-Telemetrie und REST-Endpoints.
- **100% Zero-Layout-Shift Floating Notification & Alert Layer**:
  - **Keinerlei Verrutschen des Seiteninhalts (`position: fixed`)**: Alle Meldungen – sowohl flüchtige Toasts (Erfolg/Fehler beim Speichern, Homing, Joggen) als auch persistente Systemfehler (z. B. `DRIVER_INIT_FAILED`, `STALL_COLLISION_DETECTED: Axis X`) – schweben als z-index 999999 Overlay über der Seite.
  - **0 Pixel DOM-Verschiebung**: Da die Benachrichtigungselemente außerhalb des regulären HTML-Layoutflusses liegen, bleibt der gesamte Seiteninhalt (Karten, Schieberegler, Taster, Canvas) beim Ein- und Ausblenden absolut unbeweglich.
  - **Interaktiver System-Reset**: Der schwebende Fehlerbanner besitzt ein `×`-Schließsymbol; ein Klick darauf (oder auf den Banner) sendet sofort einen Not-Halt / Fehler-Reset (`/api/stop`) an den Controller.
- **Achsen-Bezeichnung (X, Y, Z, A)**:
  - Konsistente Beschriftung in der gesamten UI, den REST-APIs und den Logs (`X` = Top-Left, `Y` = Top-Right, `Z` = Bottom-Left, `A` = Bottom-Right).
- **Einzelachsen-Jogging (`/api/jog`)**:
  - Ermöglicht das schrittweise Fahren einzelner Motoren (Vorwärts / Rückwärts) auch im un-gehomten Zustand.
  - Akzeptiert Achsenparameter sowohl als Buchstaben (`X`, `Y`, `Z`, `A`) als auch numerisch (`0`–`3`).
  - Essentiell für den Werkbank-Test mit Klebefähnchen zur Drehrichtungsprüfung vor dem mechanischen Einbau.
  - **Gegen-EMK-Schutz**: Mindestgeschwindigkeit ist in Firmware und WebUI auf $\ge 5.0\text{ mm/s}$ (Standard $8.0\text{ mm/s} = 3.200\text{ Hz}$) geklemmt, damit die Treiber beim Joggen stets ausreichende Gegen-EMK für saubere StallGuard-Messung erzeugen.
- **Presets-Verwaltung**: Hinzufügen, Bearbeiten, Löschen von Presets mit Name und mm-Wert.
- **TMC-Diagnose**: Live-Anzeige der `SG_RESULT`-Werte, Min/Max-Statistiken, HTML5 Canvas Live-Graph und DIAG-Pin-Zustände.
- **Config Backup & Restore**:
  - GET `/api/config/export`: Download der gesamten Konfiguration als JSON-Datei.
  - POST `/api/config/import`: Upload einer JSON-Datei (mit 4096-Byte Puffer gegen Truncation).
- **Nativer OTA-Updater (analog zu *Paketkasten*)**:
  - Eigenständige, schlanke Web-Oberfläche `data/update.html` unter `/update`.
  - Dedizierte Drag-and-Drop Upload-Bereiche für Firmware (`/update?type=firmware`) und Dateisystem (`/update?type=filesystem`).
  - Live-Upload-Fortschrittsbalken mit Prozentanzeige via `XMLHttpRequest.upload.onprogress`.
  - Nativ über ESP32 `<Update.h>` implementiert (`U_FLASH` für Firmware, `U_SPIFFS` für LittleFS) – vollständiger Verzicht auf externe Drittanbieter-Bibliotheken (kein ElegantOTA), spart Flash-Speicher und RAM.
  - Automatischer Reboot nach erfolgreichem Update und Weiterleitung zur Hauptseite `/`.
- **WLAN-Management, Watchdog & Auto-Reboot**:
  - Konfigurierbar im WebUI-Tab "WiFi" (SSID, Passwort, AP-Passwort).
  - Wi-Fi Modem Sleep ist deaktiviert (`WiFi.setSleep(false)`), um Dauerbetrieb-Abbrüche an modernen APs zu vermeiden.
  - Beim Speichern geänderter Zugangsdaten (`/api/config`) quittiert die WebUI die Änderung und der Controller führt nach 1,5 Sekunden automatisch einen kontrollierten Neustart durch.
  - Scheitert der WLAN-Verbindungsaufbau beim Boot nach 15 Sekunden, startet ein temporärer `WIFI_AP_STA`-Setup-AP, während der STA-Reconnect im Hintergrund weiterläuft (sobald STA verbunden ist, schaltet der temporäre AP automatisch ab).
  - Im laufenden Betrieb erkennt der Wi-Fi-Watchdog sowohl echte Disconnects / DHCP-IP-Verluste als auch „Zombie-WLAN“ (STA meldet verbunden, aber MQTT > 2 Min. ohne HTTP/WS-Aktivität unerreichbar), führt gestaffelte Reconnects inklusive Hard-Radio-Reset (`WIFI_OFF` → `WIFI_STA`) durch und startet nach 10 Minuten durchgehendem Netzausfall im `STATE_IDLE` kontrolliert neu.
  - `checkDoubleReset()` wertet ausschließlich echte Hardware-/Power-On-Resets aus (`ESP_RST_POWERON` / `ESP_RST_EXT`), sodass Brownouts oder Watchdog-Neustarts niemals versehentlich den Recovery-AP auslösen.
- **Factory Reset**: Sicheres Zurücksetzen aller Einstellungen auf Werkswerte.

---

## 8. GitHub Actions CI/CD Pipeline

- `.github/workflows/release.yml`:
  - Triggert bei Git-Tags (`v*`).
  - Baut Firmware (`pio run`) und Dateisystem (`pio run -t buildfs`).
  - Erzeugt mit `esptool.py merge_bin` ein `complete-firmware.bin` (Bootloader + Partitions + App + LittleFS) für 1-Klick-Flashen via Web-Flasher oder FTDI.
  - Veröffentlicht automatisches GitHub Release mit `firmware-vX.X.X.bin`, `littlefs-vX.X.X.bin` und `complete-firmware-vX.X.X.bin`.

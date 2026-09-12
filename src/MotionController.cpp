#include "MotionController.h"

MotionController motion;

MotionController::MotionController() {
    _axes[0] = {PIN_X_STEP, PIN_X_DIR, PIN_X_DIAG, ADDR_X};
    _axes[1] = {PIN_Y_STEP, PIN_Y_DIR, PIN_Y_DIAG, ADDR_Y};
    _axes[2] = {PIN_Z_STEP, PIN_Z_DIR, PIN_Z_DIAG, ADDR_Z};
    _axes[3] = {PIN_A_STEP, PIN_A_DIR, PIN_A_DIAG, ADDR_A};

    _state = STATE_IDLE;
    _homed = false;
    _currentPositionMm = 0.0f;
    _targetPositionMm = 0.0f;
    _activePreset = "";
    _errorString = "";
    _driverEnabled = false;

    for (int i = 0; i < 4; i++) {
        _steppers[i] = nullptr;
        _drivers[i] = nullptr;
        _axisStalled[i] = false;
        _cachedSg[i] = 0;
        _cachedDiag[i] = false;
        _stepsPerMm[i] = 400.0f;
        _diagFilterCount[i] = 0;
        _steppersCfg[i].current = 600;
        _steppersCfg[i].microsteps = 16;
        _steppersCfg[i].sgThrs = (i < 2) ? 3 : 5;
        _steppersCfg[i].invertDir = false;
    }

    _homingSpeedMmS = 9.0f;
    _accelerationMmS2 = 6.0f;
    _maxSpeedMmS = 12.0f;
    _homingBackoffMm = 3.0f;
    _maxTravelMm = 180.0f;
    _disableOnStandstill = true;

    _phaseStartTime = 0;
    _lastTelemetryUpdate = 0;
    _commandQueue = nullptr;
    _telemetryMutex = xSemaphoreCreateMutex();
    _motionTaskHandle = nullptr;
    _homingTimeoutMs = 35000;
}

void MotionController::begin(QueueHandle_t cmdQueue) {
    _commandQueue = cmdQueue;
    setupHardware();

    // Spawn dedicated motion task pinned to Core 1
    xTaskCreatePinnedToCore(
        motionTask,
        "MotionTask",
        8192,
        this,
        configMAX_PRIORITIES - 1, // High priority motion task
        &_motionTaskHandle,
        1 // Core 1
    );

    Serial.println("[MotionController] Initialized and task pinned to Core 1");
}

void MotionController::updateCachedConfig(const DeviceConfig& cfg) {
    _homingSpeedMmS = cfg.homingSpeedMmS;
    _accelerationMmS2 = cfg.accelerationMmS2;
    _maxSpeedMmS = cfg.maxSpeedMmS;
    _homingBackoffMm = cfg.homingBackoffMm;
    _maxTravelMm = cfg.maxTravelMm;
    _disableOnStandstill = cfg.disableOnStandstill;
    for (int i = 0; i < 4; i++) {
        _stepsPerMm[i] = 25.0f * (float)cfg.steppers[i].microsteps;
        _steppersCfg[i] = cfg.steppers[i];
    }
}

void MotionController::setupHardware() {
    // Shared Enable Pin (Active LOW)
    pinMode(PIN_ENABLE, OUTPUT);
    digitalWrite(PIN_ENABLE, HIGH); // Disabled initially
    _driverEnabled = false;

    // Initialize TMC2209 Hardware UART
    Serial2.begin(115200, SERIAL_8N1, PIN_TMC_RX, PIN_TMC_TX);
    delay(100);

    // Initialize FastAccelStepper Engine on Core 1
    _engine.init(1);

    DeviceConfig cfg = configManager.getConfig();
    updateCachedConfig(cfg);

    bool allDriversOk = true;
    for (int i = 0; i < 4; i++) {
        // Setup Stepper
        _steppers[i] = _engine.stepperConnectToPin(_axes[i].stepPin);
        if (_steppers[i]) {
            _steppers[i]->setDirectionPin(_axes[i].dirPin, !cfg.steppers[i].invertDir);
        } else {
            Serial.printf("[MotionController] ERROR: Failed to connect stepper %d\n", i);
        }

        // Setup DIAG pin (GPI input without internal pullup)
        pinMode(_axes[i].diagPin, INPUT);

        // Setup TMC2209 driver with retries
        _drivers[i] = new TMC2209Stepper(&Serial2, TMC_R_SENSE, _axes[i].uartAddress);
        bool driverOk = false;
        for (int attempt = 0; attempt < 3 && !driverOk; attempt++) {
            configureDriver(i);
            delay(10);
            uint8_t ver = _drivers[i]->version();
            if (ver == 0x21) {
                driverOk = true;
                Serial.printf("[TMC2209] Axis %s (Addr 0x%02X) verified OK on attempt %d\n",
                              getAxisName(i), _axes[i].uartAddress, attempt + 1);
            } else {
                Serial.printf("[TMC2209] Axis %s (Addr 0x%02X) version read: 0x%02X (attempt %d)\n",
                              getAxisName(i), _axes[i].uartAddress, ver, attempt + 1);
                delay(30);
            }
        }
        if (!driverOk) {
            allDriversOk = false;
            Serial.printf("[MotionController] ERROR: Driver Axis %s failed initialization (version != 0x21)!\n", getAxisName(i));
        }
        delay(20);
    }

    if (!allDriversOk) {
        if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
            _state = STATE_ERROR;
            _errorString = "DRIVER_INIT_FAILED";
            xSemaphoreGive(_telemetryMutex);
        }
        Serial.println("[MotionController] FATAL: One or more TMC2209 drivers failed init. State set to STATE_ERROR.");
    }

    Serial.println("[MotionController] Hardware setup complete");
}

void MotionController::configureDriver(int i) {
    if (!_drivers[i] || i < 0 || i > 3) return;

    _drivers[i]->begin();
    _drivers[i]->toff(4);
    _drivers[i]->blank_time(24);
    _drivers[i]->rms_current(_steppersCfg[i].current, 0.5f); // 50% hold current in standstill
    _drivers[i]->iholddelay(10);
    _drivers[i]->microsteps(_steppersCfg[i].microsteps);
    _drivers[i]->en_spreadCycle(false); // StealthChop enabled (required for StallGuard4)
    // Dynamic TCOOLTHRS: StallGuard is active ONLY above 4.0 mm/s (TSTEP <= tcoolthrs).
    // Below 4.0 mm/s and at standstill (TSTEP > tcoolthrs), the TMC2209 automatically disables
    // StallGuard in hardware, keeping the DIAG pin LOW and preventing false stalls from 0 back-EMF.
    float stepsPerMm = _stepsPerMm[i];
    if (stepsPerMm < 1.0f) stepsPerMm = 400.0f;
    uint32_t minStallSpeedSteps = (uint32_t)(4.0f * stepsPerMm); // 1600 steps/s
    uint32_t tcoolthrs = (minStallSpeedSteps > 0) ? (12000000UL / minStallSpeedSteps) : 7500UL;
    _drivers[i]->TCOOLTHRS(tcoolthrs);

    _drivers[i]->SGTHRS(_steppersCfg[i].sgThrs);
    _drivers[i]->semin(0);
    _drivers[i]->semax(0);
}

void MotionController::enableDrivers(bool enable) {
    if (enable) {
        digitalWrite(PIN_ENABLE, LOW); // Active LOW
        _driverEnabled = true;
        delay(20); // Give drivers time to stabilize charge pumps
    } else {
        digitalWrite(PIN_ENABLE, HIGH);
        _driverEnabled = false;
    }
}

int32_t MotionController::mmToSteps(float mm, int axisIndex) {
    if (axisIndex < 0 || axisIndex > 3) return 0;
    return (int32_t)roundf(mm * _stepsPerMm[axisIndex]);
}

float MotionController::stepsToMm(int32_t steps, int axisIndex) {
    if (axisIndex < 0 || axisIndex > 3 || _stepsPerMm[axisIndex] <= 0.001f) return 0.0f;
    return (float)steps / _stepsPerMm[axisIndex];
}

void MotionController::motionTask(void* parameter) {
    MotionController* self = static_cast<MotionController*>(parameter);
    self->runMotionLoop();
}

void MotionController::runMotionLoop() {
    MotionCommand cmd;

    while (true) {
        // Check for incoming commands from Core 0
        if (_commandQueue && xQueueReceive(_commandQueue, &cmd, 0) == pdTRUE) {
            switch (cmd.type) {
                case CMD_HOME:
                    startHomingRoutine();
                    break;
                case CMD_MOVE_POS:
                    startMoveRoutine(cmd.value);
                    break;
                case CMD_MOVE_PRESET:
                    moveToPreset(String(cmd.preset));
                    break;
                case CMD_STOP:
                    stop();
                    break;
                case CMD_RELOAD_CONFIG:
                    reloadConfig();
                    break;
                case CMD_JOG:
                    executeJog(cmd.axisIndex, cmd.steps, cmd.speed);
                    break;
                default:
                    break;
            }
        }

        // Run active state machine phase
        switch (_state) {
            case STATE_HOMING_TRAVEL:
                processHomingTravel();
                break;
            case STATE_HOMING_BACKOFF:
                processHomingBackoff();
                break;
            case STATE_MOVING:
                processMovement();
                break;
            case STATE_IDLE:
            case STATE_ERROR:
            default:
                break;
        }

        // Periodic telemetry sample (every 100ms)
        unsigned long now = millis();
        if (now - _lastTelemetryUpdate >= 100) {
            _lastTelemetryUpdate = now;
            for (int i = 0; i < 4; i++) {
                _cachedDiag[i] = (digitalRead(_axes[i].diagPin) == HIGH);
                // Read SG_RESULT only in STATE_IDLE! Never during motion.
                if (_state == STATE_IDLE && _drivers[i]) {
                    _cachedSg[i] = _drivers[i]->SG_RESULT();
                } else {
                    _cachedSg[i] = 0;
                }
            }

            if (_steppers[0]) {
                if (xSemaphoreTake(_telemetryMutex, 0) == pdTRUE) {
                    if (_homed) {
                        _currentPositionMm = stepsToMm(_steppers[0]->getCurrentPosition(), 0);
                    }
                    xSemaphoreGive(_telemetryMutex);
                }
            }
        }

        // Small delay to prevent FreeRTOS watchdog trigger while maintaining 1 kHz response
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// ---------------------------------------------------------------------------
// Homing & Multi-Axis Auto-Squaring Implementation
// ---------------------------------------------------------------------------

void MotionController::startHoming() {
    MotionCommand cmd = {CMD_HOME, 0.0f, ""};
    if (_commandQueue) {
        xQueueSend(_commandQueue, &cmd, 0);
    }
}

void MotionController::startHomingRoutine() {
    if (_state == STATE_ERROR && _errorString == "DRIVER_INIT_FAILED") {
        Serial.println("[Homing] Rejected: TMC2209 driver initialization failed!");
        return;
    }
    Serial.println("[Homing] Starting multi-axis auto-squaring homing sequence...");

    if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
        _homed = false;
        _errorString = "";
        _state = STATE_HOMING_TRAVEL;
        xSemaphoreGive(_telemetryMutex);
    }

    enableDrivers(true);

    // Re-verify driver configurations
    for (int i = 0; i < 4; i++) {
        configureDriver(i);
        _axisStalled[i] = false;
        _diagFilterCount[i] = 0;
    }

    // Calculate homing distance (overshoot max travel to ensure hitting mechanical stops)
    float homingDistanceMm = _maxTravelMm + 100.0f;
    _homingTimeoutMs = (unsigned long)((homingDistanceMm / _homingSpeedMmS) * 1500.0f) + 5000;

    for (int i = 0; i < 4; i++) {
        if (!_steppers[i]) continue;
        float stepsPerMm = _stepsPerMm[i];
        uint32_t speedSteps = (uint32_t)roundf(_homingSpeedMmS * stepsPerMm);
        uint32_t accelSteps = (uint32_t)roundf(_accelerationMmS2 * stepsPerMm);

        _steppers[i]->setSpeedInHz(speedSteps);
        _steppers[i]->setAcceleration(accelSteps);

        // Zero relative to start and command move backward (-1) towards home endstop
        _steppers[i]->setCurrentPosition(0);
        int32_t travelSteps = (int32_t)roundf(homingDistanceMm * stepsPerMm);
        _steppers[i]->moveTo(-travelSteps);
    }

    _phaseStartTime = millis();
}

void MotionController::processHomingTravel() {
    unsigned long now = millis();

    // Check dynamic timeout
    if (now - _phaseStartTime > _homingTimeoutMs) {
        Serial.println("[Homing] ERROR: Homing travel timed out!");
        stop();
        if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
            _state = STATE_ERROR;
            _errorString = "HOMING_TIMEOUT";
            xSemaphoreGive(_telemetryMutex);
        }
        return;
    }

    // Mask DIAG readings during the initial acceleration ramp
    bool isMasked = (now - _phaseStartTime < HOMING_STALL_MASK_MS);

    // High frequency DIAG poll for each un-stalled axis with multi-sample digital debounce
    for (int i = 0; i < 4; i++) {
        if (_axisStalled[i] || !_steppers[i]) continue;

        if (!isMasked && digitalRead(_axes[i].diagPin) == HIGH) {
            _diagFilterCount[i]++;
            if (_diagFilterCount[i] >= DIAG_DEBOUNCE_CYCLES) {
                // Immediate microstep stop for this specific axis
                _steppers[i]->forceStopAndNewPosition(0);
                _axisStalled[i] = true;
                Serial.printf("[Homing] Axis %s reached mechanical stop (DIAG HIGH for %d ms), latched stalled.\n",
                              getAxisName(i), DIAG_DEBOUNCE_CYCLES);
            }
        } else {
            _diagFilterCount[i] = 0;
        }
    }

    // Check if all 4 axes have reached their endstops
    bool allStalled = true;
    for (int i = 0; i < 4; i++) {
        if (!_axisStalled[i]) {
            allStalled = false;
            break;
        }
    }

    // Detect if all running motors have stopped without all stalling (e.g. limit reached without stall)
    bool anyRunning = false;
    for (int i = 0; i < 4; i++) {
        if (!_axisStalled[i] && _steppers[i] && _steppers[i]->isRunning()) {
            anyRunning = true;
            break;
        }
    }
    if (!allStalled && !anyRunning && (now - _phaseStartTime > 1000)) {
        Serial.println("[Homing] ERROR: Axis stopped without detecting stall!");
        stop();
        if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
            _state = STATE_ERROR;
            _errorString = "HOMING_FAILED_NO_STALL";
            xSemaphoreGive(_telemetryMutex);
        }
        return;
    }

    if (allStalled) {
        Serial.println("[Homing] All 4 axes stalled at endstops! Initiating simultaneous backoff...");

        // All axes are at the mechanical stop. Reset positions to 0
        for (int i = 0; i < 4; i++) {
            if (_steppers[i]) {
                _steppers[i]->setCurrentPosition(0);
            }
        }

        // Move all 4 axes forward by homingBackoffMm simultaneously
        for (int i = 0; i < 4; i++) {
            if (!_steppers[i]) continue;
            float stepsPerMm = _stepsPerMm[i];
            uint32_t speedSteps = (uint32_t)roundf(_homingSpeedMmS * stepsPerMm);
            uint32_t accelSteps = (uint32_t)roundf(_accelerationMmS2 * stepsPerMm);

            _steppers[i]->setSpeedInHz(speedSteps);
            _steppers[i]->setAcceleration(accelSteps);

            int32_t backoffSteps = (int32_t)roundf(_homingBackoffMm * stepsPerMm);
            _steppers[i]->moveTo(backoffSteps);
        }

        _phaseStartTime = millis();
        if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
            _state = STATE_HOMING_BACKOFF;
            xSemaphoreGive(_telemetryMutex);
        }
    }
}

void MotionController::processHomingBackoff() {
    unsigned long now = millis();
    if (now - _phaseStartTime < 50) return; // Allow backoff move to initiate

    // Protect against hanging in backoff indefinitely
    if (now - _phaseStartTime > 5000) {
        Serial.println("[Homing] ERROR: Homing backoff timed out!");
        stop();
        if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
            _state = STATE_ERROR;
            _errorString = "HOMING_BACKOFF_TIMEOUT";
            xSemaphoreGive(_telemetryMutex);
        }
        return;
    }

    bool allDone = true;
    for (int i = 0; i < 4; i++) {
        if (_steppers[i] && _steppers[i]->isRunning()) {
            allDone = false;
            break;
        }
    }

    if (allDone) {
        // Zero all axes at the backed-off position
        for (int i = 0; i < 4; i++) {
            if (_steppers[i]) {
                _steppers[i]->setCurrentPosition(0);
            }
        }

        // Find matching preset at 0.0mm if defined (safe to query presets once upon backoff completion)
        auto presets = configManager.getPresets();
        String matchedPreset = "";
        for (const auto& p : presets) {
            if (fabs(p.position - 0.0f) < 0.1f) {
                matchedPreset = p.name;
                break;
            }
        }

        if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
            _homed = true;
            _currentPositionMm = 0.0f;
            _targetPositionMm = 0.0f;
            _activePreset = matchedPreset;
            _errorString = "";
            _state = STATE_IDLE;
            xSemaphoreGive(_telemetryMutex);
        }

        if (_disableOnStandstill) {
            enableDrivers(false);
        }

        Serial.println("[Homing] Auto-squaring homing complete! Position calibrated to 0.0 mm.");
    }
}

// ---------------------------------------------------------------------------
// Normal Movement & Collision Protection
// ---------------------------------------------------------------------------

bool MotionController::jogAxis(int axis, int32_t steps, uint32_t speed) {
    if (axis < 0 || axis > 3 || isMoving()) return false;
    MotionCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.type = CMD_JOG;
    cmd.axisIndex = axis;
    cmd.steps = steps;
    cmd.speed = speed;
    if (_commandQueue) {
        return (xQueueSend(_commandQueue, &cmd, 0) == pdTRUE);
    }
    return false;
}

void MotionController::executeJog(int axis, int32_t steps, uint32_t speed) {
    if (axis < 0 || axis > 3 || !_steppers[axis]) {
        Serial.printf("[MotionController] Jog rejected: Invalid axis %d\n", axis);
        return;
    }
    if (_state == STATE_ERROR && _errorString == "DRIVER_INIT_FAILED") {
        Serial.println("[MotionController] Jog rejected: TMC2209 driver initialization failed!");
        return;
    }
    if (_state != STATE_IDLE && _state != STATE_ERROR) {
        Serial.println("[MotionController] Jog rejected: Controller is busy!");
        return;
    }

    enableDrivers(true);

    float spm = _stepsPerMm[axis];
    if (spm <= 0.001f) spm = 400.0f;

    // Minimum jog speed clamped to at least 5.0 mm/s (2000 steps/s) so StallGuard has reliable back-EMF
    uint32_t minJogSpeed = (uint32_t)roundf(5.0f * spm);
    uint32_t jogSpeed = (speed >= minJogSpeed) ? speed : (uint32_t)roundf(_homingSpeedMmS * spm);
    uint32_t jogAccel = (uint32_t)roundf(_accelerationMmS2 * spm);
    if (jogAccel == 0) jogAccel = 2000;

    _steppers[axis]->setSpeedInHz(jogSpeed);
    _steppers[axis]->setAcceleration(jogAccel);

    for (int i = 0; i < 4; i++) {
        _diagFilterCount[i] = 0;
    }

    if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
        _homed = false; // Individual axis jog invalidates synchronized homing calibration
        _activePreset = "";
        _errorString = "";
        _state = STATE_MOVING;
        xSemaphoreGive(_telemetryMutex);
    }

    _steppers[axis]->move(steps);
    _phaseStartTime = millis();
    Serial.printf("[MotionController] Jogging axis %s: %d steps at %u Hz\n", getAxisName(axis), steps, jogSpeed);
}

void MotionController::moveToPosition(float positionMm) {
    MotionCommand cmd = {CMD_MOVE_POS, positionMm, ""};
    if (_commandQueue) {
        xQueueSend(_commandQueue, &cmd, 0);
    }
}

void MotionController::moveToPreset(const String& presetName) {
    float pos = configManager.getPresetPosition(presetName);
    if (pos >= 0.0f) {
        if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
            _activePreset = presetName;
            xSemaphoreGive(_telemetryMutex);
        }
        startMoveRoutine(pos);
    } else {
        Serial.printf("[MotionController] Preset '%s' not found!\n", presetName.c_str());
    }
}

void MotionController::startMoveRoutine(float targetMm) {
    if (!_homed) {
        Serial.println("[MotionController] Rejected move: System is not homed!");
        return;
    }

    if (_state != STATE_IDLE) {
        Serial.println("[MotionController] Rejected move: Controller is busy!");
        return;
    }

    targetMm = constrain(targetMm, 0.0f, _maxTravelMm);

    enableDrivers(true);

    for (int i = 0; i < 4; i++) {
        if (!_steppers[i]) continue;
        float stepsPerMm = _stepsPerMm[i];
        uint32_t speedSteps = (uint32_t)roundf(_maxSpeedMmS * stepsPerMm);
        uint32_t accelSteps = (uint32_t)roundf(_accelerationMmS2 * stepsPerMm);

        _steppers[i]->setSpeedInHz(speedSteps);
        _steppers[i]->setAcceleration(accelSteps);

        int32_t targetSteps = (int32_t)roundf(targetMm * stepsPerMm);
        _steppers[i]->moveTo(targetSteps);
    }

    for (int i = 0; i < 4; i++) {
        _diagFilterCount[i] = 0;
    }

    auto presets = configManager.getPresets();
    String matchPreset = "";
    for (const auto& p : presets) {
        if (fabs(p.position - targetMm) < 0.2f) {
            matchPreset = p.name;
            break;
        }
    }

    if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
        _targetPositionMm = targetMm;
        _activePreset = matchPreset;
        _state = STATE_MOVING;
        xSemaphoreGive(_telemetryMutex);
    }

    _phaseStartTime = millis();
    Serial.printf("[MotionController] Moving all 4 axes to %.1f mm\n", targetMm);
}

void MotionController::processMovement() {
    unsigned long now = millis();

    // StallGuard collision detection during normal travel
    bool isMasked = (now - _phaseStartTime < MOVE_STALL_MASK_MS);

    if (!isMasked) {
        for (int i = 0; i < 4; i++) {
            if (_steppers[i] && _steppers[i]->isRunning() && digitalRead(_axes[i].diagPin) == HIGH) {
                _diagFilterCount[i]++;
                if (_diagFilterCount[i] >= DIAG_DEBOUNCE_CYCLES) {
                    // COLLISION DETECTED!
                    Serial.printf("[MotionController] COLLISION DETECTED on Axis %s (DIAG HIGH for %d ms)! Emergency stop!\n",
                                  getAxisName(i), DIAG_DEBOUNCE_CYCLES);

                    // Stop all axes immediately
                    for (int j = 0; j < 4; j++) {
                        if (_steppers[j]) {
                            _steppers[j]->forceStopAndNewPosition(_steppers[j]->getCurrentPosition());
                        }
                    }

                    if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
                        _homed = false; // Require re-homing after collision
                        _currentPositionMm = stepsToMm(_steppers[0]->getCurrentPosition(), 0);
                        _targetPositionMm = _currentPositionMm;
                        _activePreset = "";
                        _state = STATE_ERROR;
                        _errorString = String("STALL_COLLISION_DETECTED: Axis ") + getAxisName(i);
                        xSemaphoreGive(_telemetryMutex);
                    }

                    if (_disableOnStandstill) {
                        enableDrivers(false);
                    }
                    return;
                }
            } else {
                _diagFilterCount[i] = 0;
            }
        }
    }

    // Allow motion to initiate before checking completion
    if (now - _phaseStartTime < 50) return;

    // Check if movement completed normally
    bool allDone = true;
    for (int i = 0; i < 4; i++) {
        if (_steppers[i] && _steppers[i]->isRunning()) {
            allDone = false;
            break;
        }
    }

    if (allDone) {
        if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
            if (_homed) {
                _currentPositionMm = _targetPositionMm;
            }
            _state = STATE_IDLE;
            xSemaphoreGive(_telemetryMutex);
        }

        if (_disableOnStandstill) {
            enableDrivers(false);
        }

        Serial.printf("[MotionController] Movement complete! Final position: %.1f mm\n", _currentPositionMm);
    }
}

// ---------------------------------------------------------------------------
// Stop & Config Reload
// ---------------------------------------------------------------------------

void MotionController::stop() {
    for (int i = 0; i < 4; i++) {
        if (_steppers[i]) {
            _steppers[i]->forceStopAndNewPosition(_steppers[i]->getCurrentPosition());
        }
    }

    if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
        if (_state == STATE_HOMING_TRAVEL || _state == STATE_HOMING_BACKOFF) {
            _homed = false;
        }
        if (_steppers[0]) {
            _currentPositionMm = stepsToMm(_steppers[0]->getCurrentPosition(), 0);
        }
        _targetPositionMm = _currentPositionMm;
        _activePreset = "";
        _errorString = "";
        _state = STATE_IDLE;
        xSemaphoreGive(_telemetryMutex);
    }

    if (_disableOnStandstill) {
        enableDrivers(false);
    }

    Serial.println("[MotionController] Emergency stop executed!");
}

void MotionController::reloadConfig() {
    if (_state != STATE_IDLE) return;

    DeviceConfig cfg = configManager.getConfig();
    updateCachedConfig(cfg);
    for (int i = 0; i < 4; i++) {
        configureDriver(i);
        if (_steppers[i]) {
            _steppers[i]->setDirectionPin(_axes[i].dirPin, !cfg.steppers[i].invertDir);
        }
    }
    Serial.println("[MotionController] Driver configurations reloaded from settings");
}

// ---------------------------------------------------------------------------
// Telemetry & Diagnostic Accessors
// ---------------------------------------------------------------------------

MotionTelemetry MotionController::getTelemetry() {
    MotionTelemetry t;
    if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
        t.currentPosition = _currentPositionMm;
        t.targetPosition = _targetPositionMm;
        t.homed = _homed;
        t.moving = (_state == STATE_MOVING || _state == STATE_HOMING_TRAVEL || _state == STATE_HOMING_BACKOFF);
        t.state = _state;
        t.errorString = _errorString;
        t.activePreset = _activePreset;
        t.driverEnabled = _driverEnabled;

        switch (_state) {
            case STATE_IDLE:            t.stateString = "IDLE"; break;
            case STATE_HOMING_TRAVEL:   t.stateString = "HOMING_TRAVEL"; break;
            case STATE_HOMING_BACKOFF:  t.stateString = "HOMING_BACKOFF"; break;
            case STATE_MOVING:          t.stateString = "MOVING"; break;
            case STATE_ERROR:           t.stateString = "ERROR"; break;
            default:                    t.stateString = "UNKNOWN"; break;
        }

        for (int i = 0; i < 4; i++) {
            t.sgValues[i] = _cachedSg[i];
            t.diagStates[i] = _cachedDiag[i];
        }
        xSemaphoreGive(_telemetryMutex);
    }
    return t;
}

float MotionController::getCurrentPosition() {
    float pos = 0.0f;
    if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
        pos = _currentPositionMm;
        xSemaphoreGive(_telemetryMutex);
    }
    return pos;
}

bool MotionController::isHomed() {
    bool h = false;
    if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
        h = _homed;
        xSemaphoreGive(_telemetryMutex);
    }
    return h;
}

bool MotionController::isMoving() {
    bool m = false;
    if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
        m = (_state == STATE_MOVING || _state == STATE_HOMING_TRAVEL || _state == STATE_HOMING_BACKOFF);
        xSemaphoreGive(_telemetryMutex);
    }
    return m;
}

MotionState MotionController::getState() {
    MotionState s = STATE_IDLE;
    if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
        s = _state;
        xSemaphoreGive(_telemetryMutex);
    }
    return s;
}

String MotionController::getStateString() {
    return getTelemetry().stateString;
}

String MotionController::getErrorString() {
    String err = "";
    if (xSemaphoreTake(_telemetryMutex, portMAX_DELAY) == pdTRUE) {
        err = _errorString;
        xSemaphoreGive(_telemetryMutex);
    }
    return err;
}

uint16_t MotionController::readSGValue(int axisIndex) {
    if (axisIndex < 0 || axisIndex > 3 || !_drivers[axisIndex]) return 0;
    return _drivers[axisIndex]->SG_RESULT();
}

bool MotionController::readDiagState(int axisIndex) {
    if (axisIndex < 0 || axisIndex > 3) return false;
    return (digitalRead(_axes[axisIndex].diagPin) == HIGH);
}

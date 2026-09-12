#ifndef MOTION_CONTROLLER_H
#define MOTION_CONTROLLER_H

#include <Arduino.h>
#include <FastAccelStepper.h>
#include <TMCStepper.h>
#include "ConfigManager.h"
#include "Commands.h"

// Hardware Pin Definitions
#define PIN_TMC_RX     16
#define PIN_TMC_TX     17
#define PIN_ENABLE     4   // Active LOW, shared across all 4 drivers

#define PIN_X_STEP     25
#define PIN_X_DIR      5
#define PIN_X_DIAG     39
#define ADDR_X         0b00 // 0

#define PIN_Y_STEP     27
#define PIN_Y_DIR      23
#define PIN_Y_DIAG     36
#define ADDR_Y         0b01 // 1

#define PIN_Z_STEP     14
#define PIN_Z_DIR      19
#define PIN_Z_DIAG     34
#define ADDR_Z         0b10 // 2

#define PIN_A_STEP     26
#define PIN_A_DIR      18
#define PIN_A_DIAG     35
#define ADDR_A         0b11 // 3

#define TMC_R_SENSE    0.11f

enum MotionState {
    STATE_IDLE,
    STATE_HOMING_TRAVEL,
    STATE_HOMING_BACKOFF,
    STATE_MOVING,
    STATE_ERROR
};

struct AxisHardware {
    uint8_t stepPin;
    uint8_t dirPin;
    uint8_t diagPin;
    uint8_t uartAddress;
};

inline const char* getAxisName(int idx) {
    static const char* names[4] = {"X", "Y", "Z", "A"};
    if (idx >= 0 && idx < 4) return names[idx];
    return "?";
}

struct MotionTelemetry {
    float currentPosition;
    float targetPosition;
    bool homed;
    bool moving;
    MotionState state;
    String stateString;
    String errorString;
    String activePreset;
    uint16_t sgValues[4];
    bool diagStates[4];
    bool driverEnabled;
};

class MotionController {
public:
    MotionController();
    void begin(QueueHandle_t cmdQueue);
    
    // Non-blocking commands (dispatches to queue or called internally from MotionTask)
    void startHoming();
    void moveToPosition(float positionMm);
    void moveToPreset(const String& presetName);
    void stop();
    void reloadConfig();
    bool jogAxis(int axis, int32_t steps, uint32_t speed = 0);

    // Telemetry & Status (Thread-Safe)
    MotionTelemetry getTelemetry();
    float getCurrentPosition();
    bool isHomed();
    bool isMoving();
    MotionState getState();
    String getStateString();
    String getErrorString();

    // Diagnostics
    uint16_t readSGValue(int axisIndex);
    bool readDiagState(int axisIndex);

private:
    static void motionTask(void* parameter);
    void runMotionLoop();

    void setupHardware();
    void configureDriver(int axisIndex);
    void enableDrivers(bool enable);
    int32_t mmToSteps(float mm, int axisIndex);
    float stepsToMm(int32_t steps, int axisIndex);

    // Homing routines
    void startHomingRoutine();
    void processHomingTravel();
    void processHomingBackoff();

    // Movement routine
    void startMoveRoutine(float targetMm);
    void processMovement();

    // Jog routine (single-axis bench testing)
    void executeJog(int axis, int32_t steps, uint32_t speed);

    // Cached motion configuration
    void updateCachedConfig(const DeviceConfig& cfg);

    // FastAccelStepper engine & objects
    FastAccelStepperEngine _engine;
    FastAccelStepper* _steppers[4];
    TMC2209Stepper* _drivers[4];
    AxisHardware _axes[4];

    // State & Tracking
    MotionState _state;
    bool _homed;
    float _currentPositionMm;
    float _targetPositionMm;
    String _activePreset;
    String _errorString;
    bool _driverEnabled;

    bool _axisStalled[4];
    unsigned long _phaseStartTime;
    unsigned long _lastTelemetryUpdate;
    uint16_t _cachedSg[4];
    bool _cachedDiag[4];

    QueueHandle_t _commandQueue;
    SemaphoreHandle_t _telemetryMutex;
    TaskHandle_t _motionTaskHandle;

    static const unsigned long HOMING_STALL_MASK_MS = 250;
    static const unsigned long MOVE_STALL_MASK_MS = 250;
    unsigned long _homingTimeoutMs;

    // Cached motion parameters (primitive members, zero heap churn)
    float _homingSpeedMmS;
    float _accelerationMmS2;
    float _maxSpeedMmS;
    float _homingBackoffMm;
    float _maxTravelMm;
    bool _disableOnStandstill;
    float _stepsPerMm[4];
    StepperAxisConfig _steppersCfg[4];

    // Multi-sample digital debounce for input-only GPI pins (34, 35, 36, 39)
    static const uint8_t DIAG_DEBOUNCE_CYCLES = 3;
    uint8_t _diagFilterCount[4];
};

extern MotionController motion;

#endif // MOTION_CONTROLLER_H

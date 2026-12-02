#include <Arduino.h>
#include "BoardSelect.h"
#include "Action.h"
#include "Motor.h"
#include "Encoder.h"
#include "PIDController.h"
#include "ObstacleAvoidance.h"
#include "BatteryMonitor.h"
#include "PowerManager.h"
#include "CurrentSensor.h"
#include "BluetoothReceiver.h"

// ============================================================================
// COMPILE-TIME ELECTRICAL & SAFETY VERIFICATION
// ============================================================================
static constexpr uint32_t MAX_BATTERY_MV = 12600;     // 3S LiPo Full Charge (12.6V)
static constexpr uint32_t LOW_BATTERY_MV = 9900;      // 3S LiPo Cutoff (3.3V/cell)

static_assert(
    BatteryMonitor::isDividerSafe(
        MAX_BATTERY_MV,
        BoardConfig::WiringConfig::BAT_R1_OHMS,
        BoardConfig::WiringConfig::BAT_R2_OHMS,
        BoardConfig::MAX_ADC_VOLTAGE_MV),
    "CRITICAL: Battery voltage divider exceeds MCU max ADC rating!"
);

static constexpr bool US_ECHO_SAFE =
    BoardConfig::verifyDeviceCompatibility<HCSR04Sensor, BoardConfig::WiringConfig::HAS_ECHO_DIVIDER>();

static constexpr bool ACS712_SAFE =
    BoardConfig::verifyDeviceCompatibility<ACS712Sensor, BoardConfig::WiringConfig::HAS_ACS712_DIVIDER>();

static_assert(BoardConfig::verifyDeviceCompatibility<L298NMotor, false>(),
              "L298N logic level incompatible with board");

// ============================================================================
// STATIC HARDWARE & DRIVER INSTANTIATION (ZERO HEAP)
// ============================================================================
static BoardHardware hw;

static L298NMotor leftMotor(hw.motorLIn1, hw.motorLIn2, hw.motorLEna, false);
static L298NMotor rightMotor(hw.motorRIn3, hw.motorRIn4, hw.motorREnb, false);

static QuadratureEncoder<BoardHardware> leftEncoder(hw.encLB, hw.time, false);
static QuadratureEncoder<BoardHardware> rightEncoder(hw.encRB, hw.time, false);

static DifferentialChassis chassis(leftMotor, rightMotor);
static PIDController headingPid(2.2f, 0.05f, 0.12f, -110.0f, 110.0f);
static StraightDrivePilot straightPilot(chassis, leftEncoder, rightEncoder, headingPid, hw.time);

static HCSR04Sensor ultrasonic(hw.usPulse, US_ECHO_SAFE);
static ScannerTurret turret(hw.turretServo, ultrasonic);
static ObstacleAvoidance autoPilot(turret, chassis, straightPilot, hw.time);

static BatteryMonitor batteryMonitor(
    hw.batAdc,
    BoardConfig::WiringConfig::BAT_R1_OHMS,
    BoardConfig::WiringConfig::BAT_R2_OHMS,
    LOW_BATTERY_MV
);

static PowerManager powerManager(hw.powerHold, batteryMonitor, hw.time, 3000);

static constexpr uint8_t ACS_DIVIDER_SCALE =
    (BoardConfig::BOARD_VOLTAGE == LogicVoltage::V3_3_ONLY) ? 66 : 100;

static ACS712Sensor currentSensor(hw.currAdc, 185, ACS_DIVIDER_SCALE, ACS712_SAFE);
static CurrentGuard currentGuard(currentSensor, hw.overcurrentLed, hw.time, 2500, 150);

// ============================================================================
// ISR TRAMPOLINES (IRAM_ATTR safe for ESP32, standard for AVR/RP2040)
// ============================================================================
#if defined(ESP32)
void IRAM_ATTR isrLeftEncoder() { leftEncoder.onChannelARisingISR(); }
void IRAM_ATTR isrRightEncoder() { rightEncoder.onChannelARisingISR(); }
#else
void isrLeftEncoder() { leftEncoder.onChannelARisingISR(); }
void isrRightEncoder() { rightEncoder.onChannelARisingISR(); }
#endif

// ============================================================================
// APPLICATION CONTROLLER (EVENT OBSERVER & COMMAND HANDLERS)
// ============================================================================
class RobotController final : public IPowerListener, public ICurrentListener {
    BluetoothReceiver* _bt = nullptr;
    bool _autonomousMode = false;
    bool _faultLocked = false;
    uint32_t _lastTelemetryMs = 0;

    static constexpr uint8_t MANUAL_SPEED = 190;
    static constexpr uint8_t TURN_SPEED = 165;

public:
    void attachBluetooth(BluetoothReceiver& bt) { _bt = &bt; }

    void cmdForward() {
        if (_faultLocked) return;
        setManualMode();
        straightPilot.engage(MANUAL_SPEED);
    }

    void cmdBackward() {
        if (_faultLocked) return;
        setManualMode();
        straightPilot.engage(-static_cast<int16_t>(MANUAL_SPEED));
    }

    void cmdLeft() {
        if (_faultLocked) return;
        setManualMode();
        chassis.leftTurn(TURN_SPEED);
    }

    void cmdRight() {
        if (_faultLocked) return;
        setManualMode();
        chassis.rightTurn(TURN_SPEED);
    }

    void cmdStop() {
        straightPilot.disengage();
        autoPilot.stop();
        chassis.stop();
    }

    void cmdAutoMode() {
        if (_faultLocked) return;
        _autonomousMode = true;
        straightPilot.disengage();
        autoPilot.start();
        if (_bt) _bt->sendAlert(F("MODE:AUTO"));
    }

    void cmdManualMode() {
        setManualMode();
        chassis.stop();
        if (_bt) _bt->sendAlert(F("MODE:MANUAL"));
    }

    void cmdVoltageReport() {
        if (_bt) {
            _bt->sendTelemetry(batteryMonitor.readBatteryMillivolts(),
                               currentSensor.readCurrentMilliamps());
        }
    }

    void onWatchdogTimeout() {
        // Fail-safe halt only in manual teleop mode; autonomous mode continues safely
        if (!_autonomousMode) {
            straightPilot.disengage();
            chassis.stop();
        }
    }

    void onCriticalBatteryShutdown() override {
        cmdStop();
        if (_bt) {
            _bt->sendAlert(F("CRITICAL:LOW_BATTERY_SHUTDOWN"));
        }
    }

    void onOverCurrentDetected(int32_t currentMa) override {
        (void)currentMa;
        _faultLocked = true;
        cmdStop();
        if (_bt) {
            _bt->sendAlert(F("FAULT:OVERCURRENT_STALL"));
        }
    }

    void onCurrentNormal() override {
        _faultLocked = false;
        if (_bt) {
            _bt->sendAlert(F("INFO:CURRENT_NORMAL"));
        }
    }

    void update() {
        if (_autonomousMode) {
            autoPilot.update();
        } else {
            straightPilot.update();
        }

        uint32_t now = hw.time.millis();
        if (_bt && (now - _lastTelemetryMs >= 2000)) {
            _lastTelemetryMs = now;
            _bt->sendTelemetry(batteryMonitor.readBatteryMillivolts(),
                               currentSensor.readCurrentMilliamps());
        }
    }

private:
    void setManualMode() {
        if (_autonomousMode) {
            _autonomousMode = false;
            autoPilot.stop();
        }
    }
};

static RobotController robot;

static constexpr CommandBinding CMD_TABLE[] = {
    { 'f', Action::bind<RobotController, &RobotController::cmdForward>(robot) },
    { 'b', Action::bind<RobotController, &RobotController::cmdBackward>(robot) },
    { 'l', Action::bind<RobotController, &RobotController::cmdLeft>(robot) },
    { 'r', Action::bind<RobotController, &RobotController::cmdRight>(robot) },
    { 's', Action::bind<RobotController, &RobotController::cmdStop>(robot) },
    { 'a', Action::bind<RobotController, &RobotController::cmdAutoMode>(robot) },
    { 'm', Action::bind<RobotController, &RobotController::cmdManualMode>(robot) },
    { 'v', Action::bind<RobotController, &RobotController::cmdVoltageReport>(robot) }
};

static CommandRouter cmdRouter(CMD_TABLE, sizeof(CMD_TABLE) / sizeof(CMD_TABLE[0]));
static Stream& btStream = hw.initBluetooth(9600);
static BluetoothReceiver btReceiver(
    btStream,
    cmdRouter,
    hw.time,
    Action::bind<RobotController, &RobotController::onWatchdogTimeout>(robot),
    500
);

// ============================================================================
// ARDUINO LIFECYCLE ENTRY POINTS
// ============================================================================
void setup() {
    hw.initPins();

    // 1. Immediately latch high-side P-MOSFET power switch
    powerManager.latchPowerOn();

    // 2. Wire observers
    powerManager.setListener(&robot);
    currentGuard.setListener(&robot);
    robot.attachBluetooth(btReceiver);

    // 3. Calibrate 0A midpoint while motors are stationary
    currentSensor.calibrateZero();

    // 4. Center ultrasonic turret & enable quadrature interrupts
    turret.init();
    hw.attachEncoderInterrupts(isrLeftEncoder, isrRightEncoder);

    btReceiver.sendAlert(F("BOOT:READY"));
}

void loop() {
    powerManager.update();
    currentGuard.update();
    btReceiver.update();
    robot.update();
}

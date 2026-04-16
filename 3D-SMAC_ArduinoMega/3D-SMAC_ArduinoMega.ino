#include <AccelStepper.h>
#include <EEPROM.h>
#include <LiquidCrystal.h>

// ============================================================
// PIN DEFINITIONS
// ============================================================
// Axis 1 (Turntable)
const uint8_t A1_DIR_O_PIN  = 22;
const uint8_t A1_PUL_O_PIN  = 23;
const uint8_t A1_ENA_O_PIN  = 24;   // set to 255 if not used
const uint8_t A1_PEND_I_PIN = 25;  //  (In) CL86T PEND Pin
const uint8_t A2_ALM_I_PIN  = 26;  //  (In) CL86T ALM Pin

// Axis 1 Switches
const uint8_t A1_ROTP_I_PIN  = 27;   // (In) Turntable rotation position switch


// Axis 2 (Linear Sled)
const uint8_t A2_DIR_O_PIN  = 30;   
const uint8_t A2_PUL_O_PIN  = 31;
const uint8_t A2_ENA_O_PIN  = 32;   // set to 255 if not used

// Axis 2 switches (NC)
const uint8_t A2_HOME_I_PIN = 34;  // home side (NC)
const uint8_t A2_FAR_I_PIN  = 35;  // far side (NC)


// Axis 3 (Camera Tilt)
const uint8_t A3_DIR_O_PIN  = 38;
const uint8_t A3_PUL_O_PIN  = 39;
const uint8_t A3_ENA_O_PIN  = 40;

// Axis 3 switches (NC)
const uint8_t A3_HOME_I_PIN = 36;  // home side (NC)
const uint8_t A3_FAR_I_PIN  = 37;  // far side (NC)




// Control Interface
const uint8_t START_I_PIN = 62;     // Change to Ready/Arm/Calibration something like that.
const uint8_t ESTOP_I_PIN = 63;     // E-Stop (active HIGH)
const uint8_t PAUSE_I_PIN = 64;     // NC momentary

// Control Panel LEDs
const uint8_t CP_BTNLED_BLUE_O_PIN = ;  // In Init state while solid. 
const uint8_t CP_BTNLED_GREEN_O_PIN = ;  // Scan state  Solid running Scan.  Blinks when in Pause State.
const uint8_t CP_BTNLED_YELLOW_O_PIN = ;  // Solid in Error state.
const uint8_t CP_BTNLED_RED_O_PIN = ;  // Solid in E-Stop state.

const uint8_t CP_BTN_INIT_I_PIN = ;  // Begin Home and Limit checks.
const uint8_t CP_BTN_RUN_I_PIN = ;  // Start Scan.  Pause Scan.
const uint8_t CP_BTN_PAUSE_I_PIN = ;  // ????
const uint8_t CP_BTN_CANCEL_I_PIN = ;  // Red button.  Stop scan and go to Ready State


// ============================================================
// LCD PINS (PER YOUR ASSIGNMENTS)
// ============================================================
const uint8_t LCD_RS = 48;
const uint8_t LCD_EN = 49;
const uint8_t LCD_D4 = 50;
const uint8_t LCD_D5 = 51;
const uint8_t LCD_D6 = 52;
const uint8_t LCD_D7 = 53;

LiquidCrystal lcd(LCD_RS, LCD_EN, LCD_D4, LCD_D5, LCD_D6, LCD_D7);

// ============================================================
// STATE ENUMS (MUST BE EARLY)
// ============================================================
enum SystemState : uint8_t {
  SYSST_INIT,
  SYSST_READY,
  SYSST_CONFIG,
  SYSST_SCAN,
  SYSST_PAUSE,
  SYSST_ESTOP,
  SYSST_ERROR,
  SYSST_TEST
};

enum StateInitActions : uint8_t {};
enum StateReadyActions : uint8_t {};
enum StateConfigActions : uint8_t {};
enum StateScanActions : uint8_t {};
enum StatePauseActions : uint8_t {};
enum StateEstopActions : uint8_t {};
enum StateErrorActions : uint8_t {};
enum StateTestActions : uint8_t {};

enum StateInitChangeStates : uint8_t { SYSST_READY };
enum StateReadyChangeStates : uint8_t { SYSST_CONFIG, SYSST_SCAN, SYSST_TEST };
enum StateConfigChangeStates : uint8_t { SYSST_READY };
enum StateScanChangeStates : uint8_t { SYSST_READY, SYSST_PAUSE, SYSST_ESTOP, SYSST_ERROR };
enum StatePauseChangeStates : uint8_t { SYSST_SCAN, SYSST_READY };
enum StateEstopChangeStates : uint8_t { SYSST_ERROR };
enum StateErrorChangeStates : uint8_t { SYSST_READY, SYSST_SCAN };
enum StateTestChangeStates : uint8_t { SYSST_READY };


enum Axis2State : uint8_t {
  A2_WAIT_FOR_START,
  A2_INIT,
  A2_HOME_TOWARD_SWITCH,
  A2_HOME_BACKOFF,
  A2_DECIDE_MEASURE_OR_USE_EEPROM,
  A2_SEEK_FAR_SWITCH,
  A2_FAR_BACKOFF,
  A2_READY,
  A2_POSITION_FOR_RUN,          // move to cycleMax so half-cycle 0 is DOWN
  A2_CYCLING,
  A2_ERROR,

  // E-Stop recovery
  A2_ESTOP_WAIT_START,
  A2_ESTOP_REHOME,              // rehome A2 and A3
  A2_ESTOP_REHOME_BACKOFF,
  A2_ESTOP_RETURN_LAST,
  A2_ESTOP_PAUSED_WAIT_PAUSE
};

enum Axis3CalState : uint8_t {
  A3C_IDLE,
  A3C_HOME_TOWARD_SWITCH,
  A3C_HOME_BACKOFF,
  A3C_SEEK_FAR_SWITCH,
  A3C_FAR_BACKOFF,
  A3C_READY
};

enum CameraPos : uint8_t {
  CAM_LOW,
  CAM_LEVEL,
  CAM_HIGH
};

enum CyclePhase : uint8_t {
  CP_PREP_CAMERA,   // move A3 to next camera position
  CP_MOVE_AXIS2     // run A2 half-cycle move
};

// ============================================================
// SWITCH LOGIC + DEBOUNCE
// ============================================================
const uint8_t NC_PRESSED_LEVEL  = HIGH; // NC opens when pressed => HIGH
const uint8_t STOP_ACTIVE_LEVEL = HIGH; // E-Stop pressed => HIGH
const uint16_t DEBOUNCE_MS      = 25;

struct DebouncedSwitch {
  uint8_t pin;
  bool stableState;
  bool prevStableState;
  bool lastRaw;
  uint32_t lastChangeMs;

  void begin(uint8_t p) {
    pin = p;
    pinMode(pin, INPUT_PULLUP);
    lastRaw = digitalRead(pin);
    stableState = lastRaw;
    prevStableState = stableState;
    lastChangeMs = millis();
  }

  void update() {
    prevStableState = stableState;
    bool raw = digitalRead(pin);
    if (raw != lastRaw) {
      lastRaw = raw;
      lastChangeMs = millis();
    }
    if ((millis() - lastChangeMs) >= DEBOUNCE_MS) {
      stableState = lastRaw;
    }
  }

  bool changed() const { return stableState != prevStableState; }

  bool ncPressed()  const { return stableState == NC_PRESSED_LEVEL; }
  bool ncReleased() const { return stableState != NC_PRESSED_LEVEL; }

  bool roseToNcPressed() const {
    return (prevStableState != NC_PRESSED_LEVEL) && (stableState == NC_PRESSED_LEVEL);
  }
  bool fellToNcReleased() const {
    return (prevStableState == NC_PRESSED_LEVEL) && (stableState != NC_PRESSED_LEVEL);
  }
};

DebouncedSwitch swA2Home, swA2Far, swA3Home, swA3Far, swStart, swStop, swPause;

// ============================================================
// MOTION VARIABLES (TUNABLE)
// ============================================================
// Axis 1
float axis1MaxSpeed = 2000.0f;
float axis1Accel    = 1200.0f;
int   axis1Dir      = +1;

// Axis 2
float axis2MaxSpeed     = 1500.0f;
float axis2Accel        = 1000.0f;
float axis2HomeSpeed    = 600.0f;
long  axis2BackoffSteps = 300;
long  offsetFromEndsSteps = 800;
long  cycleCount = 10;  // round trips

// Axis 3
float axis3MaxSpeed     = 1200.0f;
float axis3Accel        = 800.0f;
float axis3HomeSpeed    = 500.0f;
long  axis3BackoffSteps = 200;

// Camera offsets (optional, to stay away from hard limits)
long cameraLowOffsetSteps  = 0;
long cameraHighOffsetSteps = 0;

// EEPROM behavior (as you had)
bool clearEepromAndUseRAM = true;

// ============================================================
// EEPROM STORAGE (A2 + A3 travel)
// ============================================================
struct EepromData {
  uint32_t magic;
  int32_t  a2Travel;
  int32_t  a3Travel;
};
const uint32_t EEPROM_MAGIC = 0xA2B2C2D2;
const int EEPROM_ADDR = 0;

bool loadTravelFromEEPROM(long &a2Out, long &a3Out) {
  EepromData d;
  EEPROM.get(EEPROM_ADDR, d);
  if (d.magic != EEPROM_MAGIC) return false;
  if (d.a2Travel <= 0 || d.a3Travel <= 0) return false;
  a2Out = (long)d.a2Travel;
  a3Out = (long)d.a3Travel;
  return true;
}

void saveTravelToEEPROM(long a2Travel, long a3Travel) {
  EepromData d;
  d.magic = EEPROM_MAGIC;
  d.a2Travel = (int32_t)a2Travel;
  d.a3Travel = (int32_t)a3Travel;
  EEPROM.put(EEPROM_ADDR, d);
}

void invalidateEEPROM() {
  EepromData d;
  d.magic = 0;
  d.a2Travel = 0;
  d.a3Travel = 0;
  EEPROM.put(EEPROM_ADDR, d);
}

// ============================================================
// STEPPERS
// ============================================================
AccelStepper axis1(AccelStepper::DRIVER, A1_PUL_O_PIN, A1_DIR_O_PIN);
AccelStepper axis2(AccelStepper::DRIVER, A2_PUL_O_PIN, A2_DIR_O_PIN);
AccelStepper axis3(AccelStepper::DRIVER, A3_PUL_O_PIN, A3_DIR_O_PIN);

// ============================================================
// GLOBAL STATE
// ============================================================
Axis2State axis2State = A2_WAIT_FOR_START;
Axis3CalState axis3CalState = A3C_IDLE;

bool liveMonitorEnabled = true;

// Start option B
bool programStarted = false;
bool runCommanded   = false;
bool pendingRun     = false;
bool startArmed     = false;

// Pause + E-stop
bool pauseLatched = false;
bool estopActive = false;
bool estopWasActive = false;
bool estopRecoveryNeeded = false;

// Calibration flags
bool axis2Calibrated = false;
bool axis3Calibrated = false;

// Axis ranges
long a2MinPos = 0, a2MaxPos = 0, a2TravelSteps = 0;
long a3MinPos = 0, a3MaxPos = 0, a3TravelSteps = 0;

// Axis2 cycle endpoints
long a2CycleMin = 0, a2CycleMax = 0;

// Camera positions
long cameraLowPos = 0, cameraLevelPos = 0, cameraHighPos = 0;
CameraPos cameraTargetName = CAM_LEVEL;

// Cycling coordination
CyclePhase cyclePhase = CP_PREP_CAMERA;
uint8_t halfCycleIndexMod6 = 0;
bool halfCycleDown = true; // first half-cycle is DOWN per your spec
bool cameraCommanded = false;

long halfMovesRemaining = 0;

// Axis 1 run gating
bool axis1Started = false;

// -------- E-Stop resume snapshots (Option A) --------
long a2LastPosBeforeStop = 0;
long a3LastPosBeforeStop = 0;
long a2TargetBeforeStop  = 0;
long a3TargetBeforeStop  = 0;
Axis2State axis2StateBeforeStop = A2_WAIT_FOR_START;
CyclePhase cyclePhaseBeforeStop = CP_PREP_CAMERA;
uint8_t halfCycleIndexBeforeStop = 0;
bool halfCycleDownBeforeStop = true;
long halfMovesBeforeStop = 0;
CameraPos camNameBeforeStop = CAM_LEVEL;
bool resumeFromEStopPending = false;

// ============================================================
// CAMERA PATTERN (6 half-cycles, starting at half-cycle 0)
// Pattern: LEVEL, HIGH, LOW, LEVEL, LOW, HIGH
// ============================================================
const CameraPos cameraPattern[6] = {
  CAM_LEVEL, CAM_HIGH, CAM_LOW, CAM_LEVEL, CAM_LOW, CAM_HIGH
};

const char* camName(CameraPos c) {
  switch (c) {
    case CAM_LOW: return "LOW";
    case CAM_LEVEL: return "LEVEL";
    case CAM_HIGH: return "HIGH";
    default: return "UNK";
  }
}

long cameraPosToSteps(CameraPos c) {
  switch (c) {
    case CAM_LOW:   return cameraLowPos;
    case CAM_LEVEL: return cameraLevelPos;
    case CAM_HIGH:  return cameraHighPos;
    default:        return cameraLevelPos;
  }
}

// ============================================================
// LOGGING
// ============================================================
const char* axis2StateName(Axis2State s) {
  switch (s) {
    case A2_WAIT_FOR_START: return "WAIT_ST";
    case A2_INIT: return "INIT";
    case A2_HOME_TOWARD_SWITCH: return "A2_HOME";
    case A2_HOME_BACKOFF: return "A2_BKOF";
    case A2_DECIDE_MEASURE_OR_USE_EEPROM: return "DECIDE";
    case A2_SEEK_FAR_SWITCH: return "A2_MEAS";
    case A2_FAR_BACKOFF: return "A2_FBK";
    case A2_READY: return "READY";
    case A2_POSITION_FOR_RUN: return "POSRUN";
    case A2_CYCLING: return "CYCLE";
    case A2_ERROR: return "ERROR";
    case A2_ESTOP_WAIT_START: return "ES_WST";
    case A2_ESTOP_REHOME: return "ES_HOM";
    case A2_ESTOP_REHOME_BACKOFF: return "ES_BKO";
    case A2_ESTOP_RETURN_LAST: return "ES_RET";
    case A2_ESTOP_PAUSED_WAIT_PAUSE: return "ES_PAU";
    default: return "UNK";
  }
}

void logMsg(const __FlashStringHelper* msg) {
  Serial.print(millis());
  Serial.print(F(" ms | "));
  Serial.println(msg);
}

void logStateChange(Axis2State newState) {
  Serial.print(millis());
  Serial.print(F(" ms | Axis2 -> "));
  Serial.println(axis2StateName(newState));
}

void setAxis2State(Axis2State newState) {
  if (axis2State != newState) {
    axis2State = newState;
    logStateChange(newState);
  }
}

// ============================================================
// DRIVER ENABLE CONTROL
// ============================================================
void enableDriver(uint8_t enPin, bool enable) {
  if (enPin == 255) return;
  // Assumes enable is active-LOW
  digitalWrite(enPin, enable ? LOW : HIGH);
}

void setDriversEnabled(bool enabled) {
  enableDriver(A1_ENA_O_PIN, enabled);
  enableDriver(A2_ENA_O_PIN, enabled);
  enableDriver(A3_ENA_O_PIN, enabled);
}

// ============================================================
// MOTION PERMISSION
// ============================================================
bool motionAllowed() {
  if (estopActive) return false;
  if (estopRecoveryNeeded) return false;
  if (pauseLatched) return false;
  return true;
}

// ============================================================
// LCD (NON-BLOCKING, CHANGE-DETECTED)
// ============================================================
char lcdLast[4][21] = { "", "", "", "" };
uint32_t lcdLastUpdateMs = 0;
const uint16_t LCD_UPDATE_MS = 200;

void lcdWriteLine(uint8_t row, const char* text) {
  char buf[21];
  snprintf(buf, sizeof(buf), "%-20.20s", text);
  if (strncmp(buf, lcdLast[row], 20) != 0) {
    lcd.setCursor(0, row);
    lcd.print(buf);
    strncpy(lcdLast[row], buf, 20);
    lcdLast[row][20] = '\0';
  }
}

const char* machineModeText() {
  if (estopActive) return "E-STOP ACTIVE";
  if (estopRecoveryNeeded || axis2State == A2_ESTOP_WAIT_START) return "E-STOP REL WAIT";
  if (axis2State == A2_ESTOP_REHOME || axis2State == A2_ESTOP_REHOME_BACKOFF || axis2State == A2_ESTOP_RETURN_LAST)
    return "RECOVERING";
  if (axis2State == A2_ESTOP_PAUSED_WAIT_PAUSE) return "RECOVERED PAUSE";
  if (axis2State == A2_ERROR) return "ERROR";
  if (!programStarted) return "IDLE:PRESS START";
  if (!axis2Calibrated || !axis3Calibrated) return "CALIBRATING";
  if (pauseLatched) return "PAUSED";
  if (!runCommanded) return "READY:PRESS START";
  if (axis2State == A2_CYCLING) return "RUNNING";
  return "STATUS";
}

void updateLCD() {
  uint32_t now = millis();
  if (now - lcdLastUpdateMs < LCD_UPDATE_MS) return;
  lcdLastUpdateMs = now;

  char l0[21];
  snprintf(l0, sizeof(l0), "MODE:%-15.15s", machineModeText());
  lcdWriteLine(0, l0);

  char l1[21];
  snprintf(l1, sizeof(l1), "A2:%-6.6s CAM:%-6.6s", axis2StateName(axis2State), camName(cameraTargetName));
  lcdWriteLine(1, l1);

  char l2[21];
  snprintf(l2, sizeof(l2), "A2:%ld HM:%ld", axis2.currentPosition(),
           (halfMovesRemaining > 0 ? halfMovesRemaining : 0));
  lcdWriteLine(2, l2);

  char l3[21];
  snprintf(l3, sizeof(l3), "A3:%ld T:%ld", axis3.currentPosition(), axis3.targetPosition());
  lcdWriteLine(3, l3);
}

// ============================================================
// LIVE SWITCH MONITOR (toggle with 'm')
// ============================================================
void reportSwitch(const __FlashStringHelper* name, const DebouncedSwitch& sw) {
  Serial.print(millis());
  Serial.print(F(" ms | SW "));
  Serial.print(name);
  Serial.print(F(" -> "));
  Serial.println(sw.stableState ? F("HIGH") : F("LOW"));
}

void updateLiveSwitchMonitor() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'm' || c == 'M') {
      liveMonitorEnabled = !liveMonitorEnabled;
      Serial.print(millis());
      Serial.print(F(" ms | Live monitor "));
      Serial.println(liveMonitorEnabled ? F("ON") : F("OFF"));
    }
  }
  if (!liveMonitorEnabled) return;

  if (swA2Home.changed()) reportSwitch(F("A2_HOME"), swA2Home);
  if (swA2Far.changed())  reportSwitch(F("A2_FAR"),  swA2Far);
  if (swA3Home.changed()) reportSwitch(F("A3_HOME"), swA3Home);
  if (swA3Far.changed())  reportSwitch(F("A3_FAR"),  swA3Far);
  if (swStart.changed())  reportSwitch(F("START"),   swStart);
  if (swStop.changed())   reportSwitch(F("STOP"),    swStop);
  if (swPause.changed())  reportSwitch(F("PAUSE"),   swPause);
}

// ============================================================
// E-STOP HANDLING (level-held active HIGH)
// ============================================================
void updateEStop() {
  estopActive = (swStop.stableState == STOP_ACTIVE_LEVEL);

  if (estopActive && !estopWasActive) {
    // Snapshot for Option A resume
    a2LastPosBeforeStop = axis2.currentPosition();
    a3LastPosBeforeStop = axis3.currentPosition();
    a2TargetBeforeStop  = axis2.targetPosition();
    a3TargetBeforeStop  = axis3.targetPosition();
    axis2StateBeforeStop = axis2State;
    cyclePhaseBeforeStop = cyclePhase;
    halfCycleIndexBeforeStop = halfCycleIndexMod6;
    halfCycleDownBeforeStop = halfCycleDown;
    halfMovesBeforeStop = halfMovesRemaining;
    camNameBeforeStop = cameraTargetName;

    setDriversEnabled(false);
    pauseLatched = false;
    axis1Started = false;

    logMsg(F("E-STOP ACTIVE: drivers DISABLED, motion halted."));
  }

  if (!estopActive && estopWasActive) {
    estopRecoveryNeeded = true;
    setDriversEnabled(false);
    pauseLatched = false;
    runCommanded = false;
    pendingRun = false;

    setAxis2State(A2_ESTOP_WAIT_START);
    logMsg(F("E-STOP RELEASED: press START to recover."));
  }

  estopWasActive = estopActive;
}

// ============================================================
// RESUME AFTER E-STOP (Option A)
// ============================================================
void resumeAfterEStopIfPending() {
  if (!resumeFromEStopPending) return;

  // Restore cycle bookkeeping (force safe camera-align first)
  halfMovesRemaining = halfMovesBeforeStop;
  halfCycleIndexMod6 = halfCycleIndexBeforeStop;
  halfCycleDown      = halfCycleDownBeforeStop;
  cyclePhase         = CP_PREP_CAMERA;
  cameraCommanded    = false;

  // Restore intended camera target for this half-cycle
  cameraTargetName = camNameBeforeStop;
  axis3.moveTo(a3TargetBeforeStop);

  // Restore axis2 target for the in-progress half-cycle
  axis2.moveTo(a2TargetBeforeStop);

  setAxis2State(A2_CYCLING);
  logMsg(F("RESUME: camera align then continue cycling."));

  resumeFromEStopPending = false;
}

// ============================================================
// PAUSE_RUN toggle (press+release toggles pause)
// ============================================================
void updatePauseToggle() {
  if (swPause.fellToNcReleased()) {

    if (estopActive) {
      logMsg(F("PAUSE ignored (E-STOP active)."));
      return;
    }

    if (axis2State == A2_ESTOP_PAUSED_WAIT_PAUSE) {
      pauseLatched = false;
      resumeAfterEStopIfPending();
      return;
    }

    if (estopRecoveryNeeded) {
      logMsg(F("PAUSE ignored (press START to recover)."));
      return;
    }

    pauseLatched = !pauseLatched;
    logMsg(pauseLatched ? F("PAUSE: motion paused.") : F("PAUSE: motion resumed."));
  }
}

// ============================================================
// START LOGIC (Option B + E-STOP recovery)
// ============================================================
void updateStartLogic() {
  if (!startArmed && swStart.ncReleased()) {
    startArmed = true;
    logMsg(F("START armed."));
  }
  if (!startArmed) return;

  if (!swStart.roseToNcPressed()) return;

  // During post-recovery pause wait, START does nothing (must use PAUSE_RUN)
  if (axis2State == A2_ESTOP_PAUSED_WAIT_PAUSE) {
    logMsg(F("START ignored: waiting for PAUSE_RUN after recovery."));
    return;
  }

  // Start recovery after E-STOP released
  if (estopRecoveryNeeded && !estopActive) {
    setDriversEnabled(true);

    // Load stored travels; do not remeasure unless none exist
    if (a2MaxPos <= 0 || a3MaxPos <= 0) {
      long a2Stored, a3Stored;
      if (loadTravelFromEEPROM(a2Stored, a3Stored)) {
        a2TravelSteps = a2Stored; a2MinPos = 0; a2MaxPos = a2TravelSteps;
        a3TravelSteps = a3Stored; a3MinPos = 0; a3MaxPos = a3TravelSteps;
        axis2Calibrated = true;
        axis3Calibrated = true;

        // Recompute camera positions
        cameraLowPos   = a3MinPos + cameraLowOffsetSteps;
        cameraLevelPos = a3MinPos + (a3MaxPos / 2);
        cameraHighPos  = a3MaxPos - cameraHighOffsetSteps;

        logMsg(F("Recovery: travels loaded from EEPROM."));
      } else {
        logMsg(F("Recovery: no stored travel. Recalibrating."));
        programStarted = true;
        axis2Calibrated = false;
        axis3Calibrated = false;
        setAxis2State(A2_INIT);
        estopRecoveryNeeded = false;
        return;
      }
    }

    logMsg(F("START: E-STOP recovery (rehome A2/A3, return last)."));
    setAxis2State(A2_ESTOP_REHOME);
    estopRecoveryNeeded = false;
    return;
  }

  // Optional: START resumes normal pause
  if (pauseLatched) {
    pauseLatched = false;
    logMsg(F("START: resumed from PAUSE."));
    return;
  }

  // Normal Option B
  if (!programStarted) {
    programStarted = true;
    runCommanded = false;
    pendingRun = false;
    axis2Calibrated = false;
    axis3Calibrated = false;

    logMsg(F("START: begin calibration."));
    setAxis2State(A2_INIT);
  }
  else if (!runCommanded) {
    if (axis2Calibrated && axis3Calibrated) {
      runCommanded = true;
      logMsg(F("START: RUN (cycling)."));
      setAxis2State(A2_POSITION_FOR_RUN);
    } else {
      pendingRun = true;
      logMsg(F("START: RUN queued until calibration done."));
    }
  }
}

// ============================================================
// AXIS 3 CALIBRATION (runs alongside Axis2 calibration)
// ============================================================
void updateAxis3Calibration() {
  if (axis3Calibrated) return;

  switch (axis3CalState) {
    case A3C_IDLE:
      break;

    case A3C_HOME_TOWARD_SWITCH:
      axis3.setSpeed(-abs(axis3HomeSpeed));
      axis3.runSpeed();
      if (swA3Home.ncPressed()) {
        axis3.setCurrentPosition(0);
        axis3.moveTo(axis3BackoffSteps);
        axis3CalState = A3C_HOME_BACKOFF;
      }
      break;

    case A3C_HOME_BACKOFF:
      axis3.run();
      if (axis3.distanceToGo() == 0) {
        axis3CalState = A3C_SEEK_FAR_SWITCH;
      }
      break;

    case A3C_SEEK_FAR_SWITCH:
      axis3.setSpeed(+abs(axis3HomeSpeed));
      axis3.runSpeed();
      if (swA3Far.ncPressed()) {
        a3MaxPos = axis3.currentPosition();
        a3MinPos = 0;
        a3TravelSteps = a3MaxPos;

        axis3.moveTo(a3MaxPos - axis3BackoffSteps);
        axis3CalState = A3C_FAR_BACKOFF;
      }
      break;

    case A3C_FAR_BACKOFF:
      axis3.run();
      if (axis3.distanceToGo() == 0) {
        axis3CalState = A3C_READY;
      }
      break;

    case A3C_READY: {
      axis3Calibrated = (a3MaxPos > 0);

      cameraLowPos   = a3MinPos + cameraLowOffsetSteps;
      cameraLevelPos = a3MinPos + (a3MaxPos / 2);
      cameraHighPos  = a3MaxPos - cameraHighOffsetSteps;

      if (cameraLowPos < a3MinPos) cameraLowPos = a3MinPos;
      if (cameraHighPos > a3MaxPos) cameraHighPos = a3MaxPos;
      if (cameraLevelPos < a3MinPos) cameraLevelPos = a3MinPos;
      if (cameraLevelPos > a3MaxPos) cameraLevelPos = a3MaxPos;

      break;
    }
  }
}

// ============================================================
// AXIS1 UPDATE
// Axis1 runs ONLY while Axis2 is actively CYCLING (your requirement)
// ============================================================
void updateAxis1() {
  if (!motionAllowed()) return;
  if (!axis2Calibrated || !axis3Calibrated) return;
  if (axis2State != A2_CYCLING) return;

  axis1.setMaxSpeed(axis1MaxSpeed);
  axis1.setAcceleration(axis1Accel);

  if (!axis1Started) {
    axis1.setCurrentPosition(0);
    axis1.move(axis1Dir * 200000000L);
    axis1Started = true;
    logMsg(F("Axis1 started (Axis2 CYCLING)."));
  }

  if (axis1.distanceToGo() == 0) {
    axis1.move(axis1Dir * 200000000L);
  }
  axis1.run();
}

// ============================================================
// AXIS2 CYCLING HELPERS
// ============================================================
void beginCameraMoveForHalfCycle(uint8_t idx) {
  cameraTargetName = cameraPattern[idx % 6];
  axis3.moveTo(cameraPosToSteps(cameraTargetName));
  cameraCommanded = true;
}

// ============================================================
// AXIS2 UPDATE (calibration + cycling coordination with Axis3)
// ============================================================
void updateAxis2() {
  if (!motionAllowed()) return;

  switch (axis2State) {

    case A2_WAIT_FOR_START:
      break;

    case A2_INIT: {
      axis2.setMaxSpeed(axis2MaxSpeed);
      axis2.setAcceleration(axis2Accel);

      axis3.setMaxSpeed(axis3MaxSpeed);
      axis3.setAcceleration(axis3Accel);

      axis3CalState = A3C_HOME_TOWARD_SWITCH;
      axis3Calibrated = false;

      setAxis2State(A2_HOME_TOWARD_SWITCH);
      break;
    }

    case A2_HOME_TOWARD_SWITCH:
      axis2.setSpeed(-abs(axis2HomeSpeed));
      axis2.runSpeed();
      if (swA2Home.ncPressed()) {
        axis2.setCurrentPosition(0);
        axis2.moveTo(axis2BackoffSteps);
        setAxis2State(A2_HOME_BACKOFF);
      }
      break;

    case A2_HOME_BACKOFF:
      axis2.run();
      if (axis2.distanceToGo() == 0) {
        setAxis2State(A2_DECIDE_MEASURE_OR_USE_EEPROM);
      }
      break;

    case A2_DECIDE_MEASURE_OR_USE_EEPROM: {
      if (clearEepromAndUseRAM) {
        invalidateEEPROM();
        logMsg(F("EEPROM invalidated. Measuring A2/A3 travels..."));
        setAxis2State(A2_SEEK_FAR_SWITCH);
        break;
      }

      long a2Stored, a3Stored;
      if (loadTravelFromEEPROM(a2Stored, a3Stored)) {
        a2TravelSteps = a2Stored; a2MinPos = 0; a2MaxPos = a2TravelSteps;
        a3TravelSteps = a3Stored; a3MinPos = 0; a3MaxPos = a3TravelSteps;

        axis2Calibrated = true;
        axis3Calibrated = true;

        cameraLowPos   = a3MinPos + cameraLowOffsetSteps;
        cameraLevelPos = a3MinPos + (a3MaxPos / 2);
        cameraHighPos  = a3MaxPos - cameraHighOffsetSteps;

        setAxis2State(A2_READY);
      } else {
        logMsg(F("No valid EEPROM travel. Measuring A2/A3 travels..."));
        setAxis2State(A2_SEEK_FAR_SWITCH);
      }
      break;
    }

    case A2_SEEK_FAR_SWITCH:
      axis2.setSpeed(+abs(axis2HomeSpeed));
      axis2.runSpeed();
      if (swA2Far.ncPressed()) {
        a2MaxPos = axis2.currentPosition();
        a2MinPos = 0;
        a2TravelSteps = a2MaxPos;

        if (a2TravelSteps <= 0) {
          logMsg(F("ERROR: A2 travel <= 0"));
          setAxis2State(A2_ERROR);
          break;
        }

        axis2.moveTo(a2MaxPos - axis2BackoffSteps);
        setAxis2State(A2_FAR_BACKOFF);
      }
      break;

    case A2_FAR_BACKOFF:
      axis2.run();
      if (axis2.distanceToGo() == 0) {
        axis2Calibrated = true;
        setAxis2State(A2_READY);
      }
      break;

    case A2_READY: {
      // Wait until Axis3 calibration finishes if measuring
      if (!axis3Calibrated) break;

      a2CycleMin = a2MinPos + offsetFromEndsSteps;
      a2CycleMax = a2MaxPos - offsetFromEndsSteps;

      if (a2CycleMax <= a2CycleMin) {
        logMsg(F("ERROR: A2 soft range invalid (offset too large)."));
        setAxis2State(A2_ERROR);
        break;
      }

      // Save both travels when known
      if (a2TravelSteps > 0 && a3TravelSteps > 0) {
        saveTravelToEEPROM(a2TravelSteps, a3TravelSteps);
      }

      // If run was queued, promote it now
      if (pendingRun && axis2Calibrated && axis3Calibrated) {
        runCommanded = true;
        pendingRun = false;
        setAxis2State(A2_POSITION_FOR_RUN);
      }

      // Otherwise remain in READY waiting for START second press
      break;
    }

    case A2_POSITION_FOR_RUN: {
      // Move Axis2 to cycleMax so half-cycle 0 is DOWN (cycleMax -> cycleMin)
      axis2.moveTo(a2CycleMax);

      // Initialize cycle bookkeeping
      halfMovesRemaining = cycleCount * 2;
      halfCycleIndexMod6 = 0;
      halfCycleDown = true;  // half-cycle 0 is DOWN
      cyclePhase = CP_PREP_CAMERA;
      cameraCommanded = false;

      setAxis2State(A2_CYCLING);
      break;
    }

    case A2_CYCLING: {
      // Always keep steppers serviced
      axis2.run();
      axis3.run();

      if (!runCommanded) break;
      if (halfMovesRemaining <= 0) {
        axis2.stop();
        break;
      }

      // Ensure Axis2 reaches cycleMax before starting half-cycle 0
      if (halfMovesRemaining == cycleCount * 2 && halfCycleIndexMod6 == 0 && cyclePhase == CP_PREP_CAMERA) {
        if (axis2.distanceToGo() != 0) break;
      }

      // ---- Start of half-cycle N: move Axis3 first (this includes half-cycle 0) ----
      if (cyclePhase == CP_PREP_CAMERA) {
        if (!cameraCommanded) {
          beginCameraMoveForHalfCycle(halfCycleIndexMod6);
        }
        if (axis3.distanceToGo() == 0) {
          // Camera position ready; now start the axis2 half-cycle move
          cyclePhase = CP_MOVE_AXIS2;
          cameraCommanded = false;

          long nextTarget = halfCycleDown ? a2CycleMin : a2CycleMax;
          axis2.moveTo(nextTarget);
        }
      }
      else { // CP_MOVE_AXIS2
        axis2.run();
        if (axis2.distanceToGo() == 0) {
          // Half-cycle complete
          halfMovesRemaining--;

          if (halfMovesRemaining > 0) {
            halfCycleDown = !halfCycleDown;
            halfCycleIndexMod6 = (halfCycleIndexMod6 + 1) % 6;
            cyclePhase = CP_PREP_CAMERA;
          }
        }
      }

      // Safety: if A2 hits a hard limit during cycling
      if (swA2Home.ncPressed() || swA2Far.ncPressed()) {
        logMsg(F("ERROR: A2 limit hit during cycling."));
        setAxis2State(A2_ERROR);
      }

      break;
    }

    case A2_ERROR:
      axis2.stop();
      axis3.stop();
      break;

    // ================= E-STOP RECOVERY STATES =================

    case A2_ESTOP_WAIT_START:
      break;

    case A2_ESTOP_REHOME:
      // Re-home BOTH A2 and A3 (no measuring)
      axis2.setSpeed(-abs(axis2HomeSpeed));
      axis3.setSpeed(-abs(axis3HomeSpeed));
      axis2.runSpeed();
      axis3.runSpeed();

      if (swA2Home.ncPressed() && swA3Home.ncPressed()) {
        axis2.setCurrentPosition(0);
        axis3.setCurrentPosition(0);
        axis2.moveTo(axis2BackoffSteps);
        axis3.moveTo(axis3BackoffSteps);
        setAxis2State(A2_ESTOP_REHOME_BACKOFF);
      }
      break;

    case A2_ESTOP_REHOME_BACKOFF:
      axis2.run();
      axis3.run();
      if (axis2.distanceToGo() == 0 && axis3.distanceToGo() == 0) {
        long a2Target = a2LastPosBeforeStop;
        if (a2Target < 0) a2Target = 0;
        if (a2MaxPos > 0 && a2Target > a2MaxPos) a2Target = a2MaxPos;

        long a3Target = a3LastPosBeforeStop;
        if (a3Target < 0) a3Target = 0;
        if (a3MaxPos > 0 && a3Target > a3MaxPos) a3Target = a3MaxPos;

        axis2.moveTo(a2Target);
        axis3.moveTo(a3Target);
        setAxis2State(A2_ESTOP_RETURN_LAST);
      }
      break;

    case A2_ESTOP_RETURN_LAST:
      axis2.run();
      axis3.run();
      if (axis2.distanceToGo() == 0 && axis3.distanceToGo() == 0) {
        pauseLatched = true;
        resumeFromEStopPending = true;

        // restore snapshots for pending resume
        halfMovesBeforeStop = halfMovesRemaining;
        logMsg(F("Recovery complete: PAUSED; press PAUSE_RUN."));
        setAxis2State(A2_ESTOP_PAUSED_WAIT_PAUSE);
      }
      break;

    case A2_ESTOP_PAUSED_WAIT_PAUSE:
      // Wait; PAUSE_RUN will call resumeAfterEStopIfPending()
      break;
  }
}

// ============================================================
// SETUP / LOOP
// ============================================================
void setup() {
  Serial.begin(115200);

  // Driver enables
  pinMode(A1_ENA_O_PIN, OUTPUT);
  pinMode(A2_ENA_O_PIN, OUTPUT);
  pinMode(A3_ENA_O_PIN, OUTPUT);
  setDriversEnabled(true);

  // Switches
  swA2Home.begin(A2_HOME_I_PIN);
  swA2Far.begin(A2_FAR_I_PIN);
  swA3Home.begin(A3_HOME_I_PIN);
  swA3Far.begin(A3_FAR_I_PIN);
  swStart.begin(START_I_PIN);
  swStop.begin(ESTOP_I_PIN);
  swPause.begin(PAUSE_I_PIN);

  // Step pulse widths
  axis1.setMinPulseWidth(2);
  axis2.setMinPulseWidth(2);
  axis3.setMinPulseWidth(2);

  // LCD init
  lcd.begin(20, 4);
  lcd.clear();
  lcdWriteLine(0, "BodyScanner Control");
  lcdWriteLine(1, "Axis3 Added");
  lcdWriteLine(2, "Press START");
  lcdWriteLine(3, "");

  logMsg(F("Boot. Axis3 enabled."));

  setAxis2State(A2_WAIT_FOR_START);
}

void loop() {
  // Debounce updates
  swA2Home.update();
  swA2Far.update();
  swA3Home.update();
  swA3Far.update();
  swStart.update();
  swStop.update();
  swPause.update();

  updateLiveSwitchMonitor();

  // E-stop highest priority
  updateEStop();

  // Pause toggle
  updatePauseToggle();

  // Start logic
  updateStartLogic();

  // Axis3 calibration progresses in parallel when active
  updateAxis3Calibration();

  // Axis2 main state machine (includes camera coordination)
  if (motionAllowed()) {
    updateAxis2();
    updateAxis1();
  }

  // LCD refresh
  updateLCD();
}
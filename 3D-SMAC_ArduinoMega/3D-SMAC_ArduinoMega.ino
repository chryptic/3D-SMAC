#include <AccelStepper.h>
#include <EEPROM.h>

// ============================================================
// PIN DEFINITIONS (PER YOUR REQUEST)
// ============================================================
// Axis 1 (turntable) step/dir/enable
const uint8_t A1_STEP_PIN = 5;
const uint8_t A1_DIR_PIN  = 4;
const uint8_t A1_EN_PIN   = 6;   // set to 255 if not used

// Axis 2 (linear) step/dir/enable
const uint8_t A2_STEP_PIN = 8;
const uint8_t A2_DIR_PIN  = 7;
const uint8_t A2_EN_PIN   = 9;   // set to 255 if not used

// Axis 2 limit switches (NC)
const uint8_t LIM_HOME_PIN = 23;  // home side limit (NC)
const uint8_t LIM_FAR_PIN  = 22;  // far side limit (NC)

// Start switch (NC) - UPDATED
const uint8_t START_PIN    = 24; // NC start switch

// ============================================================
// AXIS2 STATE MACHINE (define before any functions using it)
// ============================================================
enum Axis2State : uint8_t {
  A2_WAIT_FOR_START,      // wait for first START
  A2_INIT,
  A2_HOME_TOWARD_SWITCH,
  A2_HOME_BACKOFF,
  A2_DECIDE_MEASURE_OR_USE_EEPROM,
  A2_SEEK_FAR_SWITCH,     // only if measuring
  A2_FAR_BACKOFF,         // only if measuring
  A2_READY,               // compute endpoints, mark calibrated
  A2_WAIT_TO_RUN,         // Option B: wait for second START
  A2_CYCLING,
  A2_ERROR
};

Axis2State axis2State = A2_WAIT_FOR_START;

// ============================================================
// SWITCH LOGIC + DEBOUNCE (NC + INPUT_PULLUP)
// ============================================================
// INPUT_PULLUP + NC-to-GND wiring:
// not pressed (closed) => LOW
// pressed (opens)      => HIGH
const uint8_t PRESSED_LEVEL = HIGH;
const uint16_t DEBOUNCE_MS  = 25;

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

  bool pressed() const { return stableState == PRESSED_LEVEL; }
  bool released() const { return stableState != PRESSED_LEVEL; }

  bool roseToPressed() const {
    return (prevStableState != PRESSED_LEVEL) && (stableState == PRESSED_LEVEL);
  }
  bool fellToReleased() const {
    return (prevStableState == PRESSED_LEVEL) && (stableState != PRESSED_LEVEL);
  }
  bool changed() const {
    return stableState != prevStableState;
  }
};

DebouncedSwitch swHome, swFar, swStart;

// ============================================================
// MOTION VARIABLES (USER-TUNABLE)
// ============================================================
// Axis 1
float axis1MaxSpeed = 2000.0f;
float axis1Accel    = 1200.0f;
int   axis1Dir      = +1;

// Axis 2
float axis2MaxSpeed       = 1500.0f;
float axis2Accel          = 1000.0f;
float axis2HomeSpeed      = 600.0f;
long  axis2BackoffSteps   = 300;
long  offsetFromEndsSteps = 800;
long  cycleCount          = 10;

// EEPROM behavior - UPDATED per your request
bool clearEepromAndUseRAM = true;

// ============================================================
// INTERNAL STATE STORAGE
// ============================================================
long axis2TravelSteps = 0;
long axis2MinPos = 0;
long axis2MaxPos = 0;
long halfMovesRemaining = 0;

long cycleMinPos = 0;
long cycleMaxPos = 0;
bool cycleEndpointsValid = false;

// START option B
bool programStarted = false;   // first START press
bool runCommanded   = false;   // second START press
bool pendingRun     = false;   // second press queued before calibration finishes
bool startArmed     = false;

// Axis1 gating
bool axis2Calibrated = false;
bool axis1Started    = false;

// Live switch monitor (compile-time default)
bool liveMonitorEnabled = true;

// ============================================================
// EEPROM FORMAT
// ============================================================
struct EepromData {
  uint32_t magic;
  int32_t  travelSteps;
};
const uint32_t EEPROM_MAGIC = 0xA2B2C2D2;
const int EEPROM_ADDR = 0;

bool loadTravelFromEEPROM(long &travelOut) {
  EepromData d;
  EEPROM.get(EEPROM_ADDR, d);
  if (d.magic != EEPROM_MAGIC) return false;
  if (d.travelSteps <= 0) return false;
  travelOut = (long)d.travelSteps;
  return true;
}

void saveTravelToEEPROM(long travelSteps) {
  EepromData d;
  d.magic = EEPROM_MAGIC;
  d.travelSteps = (int32_t)travelSteps;
  EEPROM.put(EEPROM_ADDR, d);
}

void invalidateEEPROM() {
  EepromData d;
  d.magic = 0;
  d.travelSteps = 0;
  EEPROM.put(EEPROM_ADDR, d);
}

// ============================================================
// STEPPERS
// ============================================================
AccelStepper axis1(AccelStepper::DRIVER, A1_STEP_PIN, A1_DIR_PIN);
AccelStepper axis2(AccelStepper::DRIVER, A2_STEP_PIN, A2_DIR_PIN);

// ============================================================
// SERIAL LOGGING HELPERS
// ============================================================
const char* axis2StateName(Axis2State s) {
  switch (s) {
    case A2_WAIT_FOR_START:               return "A2_WAIT_FOR_START";
    case A2_INIT:                         return "A2_INIT";
    case A2_HOME_TOWARD_SWITCH:           return "A2_HOME_TOWARD_SWITCH";
    case A2_HOME_BACKOFF:                 return "A2_HOME_BACKOFF";
    case A2_DECIDE_MEASURE_OR_USE_EEPROM: return "A2_DECIDE_MEASURE_OR_USE_EEPROM";
    case A2_SEEK_FAR_SWITCH:              return "A2_SEEK_FAR_SWITCH";
    case A2_FAR_BACKOFF:                  return "A2_FAR_BACKOFF";
    case A2_READY:                        return "A2_READY";
    case A2_WAIT_TO_RUN:                  return "A2_WAIT_TO_RUN";
    case A2_CYCLING:                      return "A2_CYCLING";
    case A2_ERROR:                        return "A2_ERROR";
    default:                              return "UNKNOWN";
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
// STARTUP DIAGNOSTICS
// ============================================================
void printSwitchStatus(const __FlashStringHelper* label, uint8_t pin) {
  bool raw = digitalRead(pin);
  Serial.print(F("  "));
  Serial.print(label);
  Serial.print(F(" (D"));
  Serial.print(pin);
  Serial.print(F(") raw="));
  Serial.print(raw ? F("HIGH") : F("LOW"));
  Serial.print(F(" => "));
  Serial.println((raw == PRESSED_LEVEL) ? F("PRESSED") : F("RELEASED"));
}

void printStartupDiagnostics() {
  Serial.println();
  Serial.println(F("========== STARTUP DIAGNOSTICS =========="));

  Serial.println(F("Pin map:"));
  Serial.print(F("  Axis1: STEP=D")); Serial.print(A1_STEP_PIN);
  Serial.print(F(" DIR=D"));          Serial.print(A1_DIR_PIN);
  Serial.print(F(" EN=D"));           Serial.println(A1_EN_PIN);

  Serial.print(F("  Axis2: STEP=D")); Serial.print(A2_STEP_PIN);
  Serial.print(F(" DIR=D"));          Serial.print(A2_DIR_PIN);
  Serial.print(F(" EN=D"));           Serial.println(A2_EN_PIN);

  Serial.print(F("  Limits: HOME=D")); Serial.print(LIM_HOME_PIN);
  Serial.print(F(" FAR=D"));           Serial.println(LIM_FAR_PIN);

  Serial.print(F("  START: D"));       Serial.println(START_PIN);

  Serial.println(F("Switch logic (NC + INPUT_PULLUP):"));
  Serial.println(F("  Not pressed (NC closed to GND) => LOW => RELEASED"));
  Serial.println(F("  Pressed (NC opens)            => HIGH => PRESSED"));

  Serial.println(F("Current switch readings:"));
  printSwitchStatus(F("HOME"),  LIM_HOME_PIN);
  printSwitchStatus(F("FAR"),   LIM_FAR_PIN);
  printSwitchStatus(F("START"), START_PIN);

  long stored;
  bool ok = loadTravelFromEEPROM(stored);
  Serial.print(F("EEPROM travel stored: "));
  if (ok) {
    Serial.print(F("VALID, travelSteps="));
    Serial.println(stored);
  } else {
    Serial.println(F("INVALID / NOT SET"));
  }

  Serial.println(F("Config snapshot:"));
  Serial.print(F("  clearEepromAndUseRAM=")); Serial.println(clearEepromAndUseRAM ? F("true") : F("false"));
  Serial.print(F("  offsetFromEndsSteps="));  Serial.println(offsetFromEndsSteps);
  Serial.print(F("  cycleCount(round trips)=")); Serial.println(cycleCount);
  Serial.print(F("  axis1MaxSpeed=")); Serial.print(axis1MaxSpeed); Serial.print(F("  axis1Accel=")); Serial.println(axis1Accel);
  Serial.print(F("  axis2MaxSpeed=")); Serial.print(axis2MaxSpeed); Serial.print(F("  axis2Accel=")); Serial.println(axis2Accel);

  Serial.print(F("Live switch monitor="));
  Serial.println(liveMonitorEnabled ? F("ON (send 'm' to toggle)") : F("OFF (send 'm' to toggle)"));

  Serial.println(F("========================================="));
  Serial.println();
}

// ============================================================
// LIVE SWITCH MONITOR MODE
// ============================================================
void reportSwitch(const __FlashStringHelper* name, const DebouncedSwitch& sw) {
  Serial.print(millis());
  Serial.print(F(" ms | SW "));
  Serial.print(name);
  Serial.print(F(" -> "));
  Serial.print(sw.pressed() ? F("PRESSED") : F("RELEASED"));
  Serial.print(F(" (raw="));
  Serial.print(sw.stableState ? F("HIGH") : F("LOW"));
  Serial.println(F(")"));
}

void updateLiveSwitchMonitor() {
  // Optional toggle via Serial
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'm' || c == 'M') {
      liveMonitorEnabled = !liveMonitorEnabled;
      Serial.print(millis());
      Serial.print(F(" ms | Live switch monitor "));
      Serial.println(liveMonitorEnabled ? F("ENABLED") : F("DISABLED"));
    }
  }

  if (!liveMonitorEnabled) return;

  // Print only on debounced state changes
  if (swHome.changed())  reportSwitch(F("HOME"),  swHome);
  if (swFar.changed())   reportSwitch(F("FAR"),   swFar);
  if (swStart.changed()) reportSwitch(F("START"), swStart);
}

// ============================================================
// HELPERS
// ============================================================
void enableDriver(uint8_t enPin, bool enable) {
  if (enPin == 255) return;
  // Assumes enable is active-LOW
  digitalWrite(enPin, enable ? LOW : HIGH);
}

// ============================================================
// START LOGIC (Option B)
// ============================================================
void updateStartLogic() {
  // Arm only after START is seen released (LOW). Prevents auto-start on broken wire (HIGH).
  if (!startArmed && swStart.released()) {
    startArmed = true;
    logMsg(F("START armed (seen released/normal state)."));
  }
  if (!startArmed) return;

  if (swStart.roseToPressed()) {
    if (!programStarted) {
      programStarted = true;
      runCommanded   = false;
      pendingRun     = false;

      axis2Calibrated = false;
      axis1Started    = false;
      cycleEndpointsValid = false;

      logMsg(F("START: First press -> begin calibration."));
    } else if (!runCommanded) {
      if (axis2Calibrated) {
        runCommanded = true;
        logMsg(F("START: Second press -> RUN (cycling)."));
      } else {
        pendingRun = true;
        logMsg(F("START: Second press queued (RUN after calibration)."));
      }
    }
  }
}

// ============================================================
// AXIS1 UPDATE (starts only after Axis2 calibrated)
// ============================================================
void updateAxis1() {
  if (!programStarted) return;
  if (!axis2Calibrated) return;
  if (axis2State == A2_ERROR) return;

  axis1.setMaxSpeed(axis1MaxSpeed);
  axis1.setAcceleration(axis1Accel);

  if (!axis1Started) {
    axis1.setCurrentPosition(0);
    axis1.move(axis1Dir * 200000000L);
    axis1Started = true;
    logMsg(F("Axis1 started."));
  }

  if (axis1.distanceToGo() == 0) {
    axis1.move(axis1Dir * 200000000L);
  }
  axis1.run();
}

// ============================================================
// AXIS2 UPDATE (state machine)
// ============================================================
void updateAxis2() {
  switch (axis2State) {

    case A2_WAIT_FOR_START:
      if (programStarted) setAxis2State(A2_INIT);
      break;

    case A2_INIT:
      axis2.setMaxSpeed(axis2MaxSpeed);
      axis2.setAcceleration(axis2Accel);
      setAxis2State(A2_HOME_TOWARD_SWITCH);
      break;

    case A2_HOME_TOWARD_SWITCH:
      // Flip sign if your homing direction is opposite
      axis2.setSpeed(-abs(axis2HomeSpeed));
      axis2.runSpeed();

      if (swHome.pressed()) {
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
      // clearEepromAndUseRAM=true means: invalidate each startup and force re-measure
      if (clearEepromAndUseRAM) {
        invalidateEEPROM();
        logMsg(F("EEPROM invalidated (clearEepromAndUseRAM=true). Measuring travel..."));
        setAxis2State(A2_SEEK_FAR_SWITCH);
        break;
      }

      long stored;
      if (loadTravelFromEEPROM(stored)) {
        axis2TravelSteps = stored;
        axis2MinPos = 0;
        axis2MaxPos = axis2TravelSteps;

        Serial.print(millis());
        Serial.print(F(" ms | EEPROM travel loaded: "));
        Serial.println(axis2TravelSteps);

        setAxis2State(A2_READY);
      } else {
        logMsg(F("No valid EEPROM travel. Measuring travel..."));
        setAxis2State(A2_SEEK_FAR_SWITCH);
      }
      break;
    }

    case A2_SEEK_FAR_SWITCH:
      axis2.setSpeed(+abs(axis2HomeSpeed));
      axis2.runSpeed();

      if (swFar.pressed()) {
        axis2MaxPos = axis2.currentPosition();
        axis2MinPos = 0;
        axis2TravelSteps = axis2MaxPos - axis2MinPos;

        Serial.print(millis());
        Serial.print(F(" ms | Measured travel steps: "));
        Serial.println(axis2TravelSteps);

        if (axis2TravelSteps <= 0) {
          logMsg(F("ERROR: Measured travel <= 0"));
          setAxis2State(A2_ERROR);
          break;
        }

        axis2.moveTo(axis2MaxPos - axis2BackoffSteps);
        saveTravelToEEPROM(axis2TravelSteps);
        logMsg(F("Travel saved to EEPROM."));
        setAxis2State(A2_FAR_BACKOFF);
      }
      break;

    case A2_FAR_BACKOFF:
      axis2.run();
      if (axis2.distanceToGo() == 0) {
        setAxis2State(A2_READY);
      }
      break;

    case A2_READY:
      cycleMinPos = axis2MinPos + offsetFromEndsSteps;
      cycleMaxPos = axis2MaxPos - offsetFromEndsSteps;

      if (axis2MaxPos <= 0 || cycleMaxPos <= cycleMinPos) {
        logMsg(F("ERROR: Invalid soft endpoints (offset too large)."));
        setAxis2State(A2_ERROR);
        break;
      }

      cycleEndpointsValid = true;
      axis2Calibrated = true;

      Serial.print(millis());
      Serial.print(F(" ms | Axis2 calibrated. Soft range: "));
      Serial.print(cycleMinPos);
      Serial.print(F(" .. "));
      Serial.println(cycleMaxPos);

      if (pendingRun) {
        runCommanded = true;
        pendingRun = false;
        logMsg(F("Pending RUN accepted after calibration."));
      } else {
        logMsg(F("Calibrated. Waiting for RUN (second START press)."));
      }

      setAxis2State(A2_WAIT_TO_RUN);
      break;

    case A2_WAIT_TO_RUN:
      if (runCommanded) {
        if (!cycleEndpointsValid) {
          logMsg(F("ERROR: cycleEndpointsValid=false"));
          setAxis2State(A2_ERROR);
          break;
        }

        long pos = axis2.currentPosition();
        long distToMin = labs(pos - cycleMinPos);
        long distToMax = labs(pos - cycleMaxPos);
        long firstTarget = (distToMin <= distToMax) ? cycleMinPos : cycleMaxPos;

        axis2.moveTo(firstTarget);
        halfMovesRemaining = cycleCount * 2;

        Serial.print(millis());
        Serial.print(F(" ms | Cycling start. Half-moves: "));
        Serial.println(halfMovesRemaining);

        setAxis2State(A2_CYCLING);
      }
      break;

    case A2_CYCLING:
      axis2.run();

      if (axis2.distanceToGo() == 0) {
        if (halfMovesRemaining > 0) {
          halfMovesRemaining--;

          long pos = axis2.currentPosition();
          long nextTarget = (labs(pos - cycleMinPos) < labs(pos - cycleMaxPos)) ? cycleMaxPos : cycleMinPos;
          axis2.moveTo(nextTarget);

          Serial.print(millis());
          Serial.print(F(" ms | Cycle move. Half-moves remaining: "));
          Serial.println(halfMovesRemaining);
        } else {
          axis2.stop();
          logMsg(F("Cycling complete."));
        }
      }

      // Hard safety
      if (swHome.pressed() || swFar.pressed()) {
        axis2.stop();
        logMsg(F("ERROR: Limit hit during cycling."));
        setAxis2State(A2_ERROR);
      }
      break;

    case A2_ERROR:
      axis2.stop();
      break;
  }
}

// ============================================================
// SETUP & LOOP
// ============================================================
void setup() {
  Serial.begin(115200);
  logMsg(F("Boot."));

  pinMode(A1_EN_PIN, OUTPUT);
  pinMode(A2_EN_PIN, OUTPUT);
  enableDriver(A1_EN_PIN, true);
  enableDriver(A2_EN_PIN, true);

  swHome.begin(LIM_HOME_PIN);
  swFar.begin(LIM_FAR_PIN);
  swStart.begin(START_PIN);

  axis1.setMinPulseWidth(2);
  axis2.setMinPulseWidth(2);

  // Initial state
  programStarted = false;
  runCommanded   = false;
  pendingRun     = false;
  startArmed     = false;

  axis2Calibrated = false;
  axis1Started    = false;

  axis2State = A2_WAIT_FOR_START;
  logStateChange(axis2State);

  // Startup diagnostics
  printStartupDiagnostics();

  logMsg(F("Ready: press START once to calibrate, press again to run cycles."));
  logMsg(F("Tip: send 'm' to toggle live switch monitor."));
}

void loop() {
  // Update debounced switches first
  swHome.update();
  swFar.update();
  swStart.update();

  // Live monitor + optional serial command toggle
  updateLiveSwitchMonitor();

  // Start logic and motion updates
  updateStartLogic();
  updateAxis2();
  updateAxis1();
}
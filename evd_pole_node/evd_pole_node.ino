// =============================================================================
// EVD Leveler — POLE NODE (EVD-zero sensor + misalignment detection + realignment)
// -----------------------------------------------------------------------------
// ESP32 mounted on the IV pole with:
//   * a BMP581 at the EVD zero point
//   * NEMA 17 + TB6600 driver + TR8x2 lead screw raising/lowering the IV pole
// This ESP32 hosts a private WiFi network. The TRAGUS node joins it and streams
// raw tragus pressure/temperature over UDP.
//
// Measurement: air pressure falls ~0.118 Pa per cm of height, so
//   (P_tragus - P_evd) / 0.118  = height of EVD zero above the tragus, in cm.
// Each tragus sample is paired with the latest local EVD sample, averaged over
// a moving window, tared (sensor-to-sensor offset removed) and sanity-checked.
//
// Control logic (closed loop on the measured error):
//   1. Error must exceed TRIGGER_CM continuously for PERSIST_MS (ignores
//      coughs, head turns, someone bumping the bed).
//   2. Move the pole by -GAIN * error.
//   3. Throw away the averaging window, wait MECH_SETTLE_MS for the pole to
//      stop swaying, then refill the window with fresh samples.
//   4. If still outside TARGET_CM, repeat (max MAX_ITERATIONS, max
//      MAX_CYCLE_MOVE_MM of travel), else done.
//   5. Wait CORRECTION_COOLDOWN_MS before another cycle may start.
//   Motion stops immediately on: lost tragus link, sensor fault, limit switch,
//   e-stop, or a correction that would exceed travel limits.
//   No new cycle starts while a tare is waiting for steady readings.
//
// Libraries (Arduino Library Manager):
//   * "SparkFun BMP581 Arduino Library"
//   * "AccelStepper" by Mike McCauley
// Board: any ESP32 (esp32 Arduino core 3.x).
//
// Serial commands (115200 baud, end with newline):
//   t        tare / zero: EVD has just been manually leveled to the tragus
//   T        force tare even if readings are not yet steady
//   a        toggle automatic correction on/off
//   u <mm>   jog pole up   (auto must be off), e.g. "u 5"
//   d <mm>   jog pole down (auto must be off)
//   s        stop motion now
//   c        clear latched faults
//   z        set current position as 0 mm
//   r        toggle raw CSV logging
//   p        print detailed status
//   h        help
// Push button (GPIO4 to GND; the onboard BOOT button does the same):
//   1 click  = tare. If readings are not steady yet, the tare WAITS and
//              happens by itself once they are (LED: short blip every second).
//              Click again while waiting = tare right now anyway.
//   2 clicks = toggle auto on/off
// LED confirms: 1 flash = tared, 2 = auto ON, 3 = auto OFF, rapid flicker = refused.
// At power-up a waiting tare is started automatically (forced after TARE_WAIT_MAX_MS).
// Tuning: "set" lists live-adjustable settings; "set cooldown 10" changes one.
// =============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <math.h>
#include <AccelStepper.h>
#include "SparkFun_BMP581_Arduino_Library.h"
#include "evd_protocol.h"

// ============================ CONFIGURATION ==================================
// --- Sensor wiring ---
static const int I2C_SDA_PIN = 21;          // classic ESP32 DevKit defaults
static const int I2C_SCL_PIN = 22;
static const uint32_t I2C_CLOCK_HZ = 100000;

// --- Stepper wiring (TB6600 "common cathode": PUL-, DIR-, ENA- to ESP32 GND) ---
static const int STEP_PIN = 25;      // -> TB6600 PUL+
static const int DIR_PIN  = 26;      // -> TB6600 DIR+
static const int ENA_PIN  = 27;      // -> TB6600 ENA+   (-1 if not wired)
// On TB6600, driving ENA+ (opto ON) DISABLES the motor. So "enabled" = LOW.
static const uint8_t DRIVER_ENABLED_LEVEL = LOW;
static const bool    HOLD_WHEN_IDLE = true;  // keep coils energized when stopped

// Optional switches (-1 = not installed). Wired between pin and GND.
static const int  LIMIT_TOP_PIN    = -1;
static const int  LIMIT_BOTTOM_PIN = -1;
static const bool LIMITS_NORMALLY_CLOSED = true;  // NC = broken wire reads as tripped
static const int  ESTOP_PIN        = -1;
static const bool ESTOP_NORMALLY_CLOSED  = true;
// Push button: momentary, between the pin and GND (internal pull-up, no resistor).
// GPIO4 is free, has a pull-up, and has no boot-strapping role.
static const int  BUTTON_PIN       = 4;           // external button; -1 to disable
static const int  BOOT_BUTTON_PIN  = 0;           // onboard BOOT, same actions; -1 off
static const uint32_t BUTTON_DEBOUNCE_MS  = 30;
static const uint32_t BUTTON_CLICK_GAP_MS = 400;  // max pause between double-click presses
static const uint32_t BUTTON_MAX_PRESS_MS = 1500; // longer holds are ignored
static const int  LED_PIN          = 2;           // onboard LED on most DevKits; -1 off

// --- Mechanics ---
static const float MOTOR_FULL_STEPS = 200.0f;     // 1.8 deg motor
static const float MICROSTEPS       = 8.0f;       // MUST match TB6600 DIP switches
static const float LEAD_MM_PER_REV  = 2.0f;       // TR8x2 = 2 mm per revolution
static const float STEPS_PER_MM = MOTOR_FULL_STEPS * MICROSTEPS / LEAD_MM_PER_REV; // 800
static const bool  DIR_INVERT = true;   // flip if "u" moves the pole DOWN (set: motor ran reversed on our rig)
static const float MAX_SPEED_MM_S = 3.0f;
static const float ACCEL_MM_S2    = 3.0f;

// Settings below that are NOT "static const" can also be changed while running
// with "set <name> <value>" (see SETTINGS[] further down). Those changes last
// until reset; copy the values you settle on back into this file.

// --- Travel limits (relative to power-on position or last 'z') ---
float SOFT_LIMIT_UP_MM   = 200.0f;
float SOFT_LIMIT_DOWN_MM = 200.0f;

// --- Filtering ---
float AVG_WINDOW_S = 3.0f;      // moving-average length
// The reading is flagged NOISY when the 1-sigma uncertainty of the window
// AVERAGE exceeds this. (Single samples are much noisier than the average;
// judging them would flag a healthy system.) Keep it at or below TARGET_CM.
float MAX_NOISE_CM = 0.5f;
// A real misalignment bigger than this almost certainly means a sensor fell
// off, the patient sat up, or the pole was bumped — a person should look.
static const float MAX_PLAUSIBLE_CM = 30.0f;

// --- Temperature handling ---
// BMP581 offset drifts ~0.5 Pa/K (typ). 0.5 Pa is ~4 cm of "fake" height, so
// the skin-warmed tragus sensor is the biggest error source in this design.
// Measure each sensor's coefficient on the bench and enter it here (Pa per K).
static const float TCO_TRAGUS_PA_PER_K = 0.0f;
static const float TCO_EVD_PA_PER_K    = 0.0f;
// If either sensor drifts this far from its temperature at tare, the reading
// is marked invalid (re-tare needed). Tighten/loosen after bench testing.
// With TCO = 0, 0.5 C of drift is ~2 cm of false error. Loosen only after the
// TCO_* values above have been measured.
float MAX_TEMP_DRIFT_FROM_TARE_C = 0.5f;

// --- When is it safe to tare? ---
// A waiting tare happens once the readings are steady. "Steady" is judged from
// least-squares trends over the last STABLE_WINDOW_S seconds:
//  * MAIN TEST: the pressure difference itself (the thing being zeroed) is
//    drifting less than STABLE_DP_CM_PER_MIN. Temperature only matters
//    because it moves this, so this is checked directly.
//  * BACKSTOP: neither sensor's temperature is changing faster than
//    TEMP_STABLE_C_PER_MIN (catches a tragus sensor still warming on skin).
// STABLE_WINDOW_S is also the shortest possible wait before a tare, and the
// dP trend restarts after every pole move.
// These are starting guesses, not measured values: tune with "set".
float STABLE_DP_CM_PER_MIN  = 0.3f;
float TEMP_STABLE_C_PER_MIN = 0.3f;   // was 0.1 when temperature was the only test
float STABLE_WINDOW_S       = 60.0f;  // longer = less upset by drafts

// --- Physics ---
static const double R_DRY_AIR = 287.05;      // J/(kg*K)
static const double G0        = 9.80665;     // m/s^2

// --- Control (agree these numbers with your clinical client) ---
float    TRIGGER_CM        = 1.5f;   // start correcting above this
float    TARGET_CM         = 0.5f;   // stop correcting inside this
uint32_t PERSIST_MS        = 5000;   // misalignment must last this long
static const uint32_t PERSIST_DROPOUT_MS = 3000;  // brief unusable data tolerated while confirming
uint32_t MECH_SETTLE_MS    = 2000;   // ignore samples after a move (sway + IIR lag)
static const uint32_t SETTLE_TIMEOUT_MS = 30000;  // give up waiting for fresh data
float    GAIN              = 0.9f;   // <1 avoids overshoot from noise
static const float    MIN_MOVE_MM       = 0.5f;
static const int      MAX_ITERATIONS    = 4;      // per correction cycle
float    MAX_CYCLE_MOVE_MM = 200.0f;  // fault if one cycle needs more travel
uint32_t CORRECTION_COOLDOWN_MS = 30000; // min gap between correction cycles (was 60 s)
uint32_t TARE_WAIT_MAX_MS  = 300000; // waiting tare is forced after 5 min (was 10)
static const uint32_t LINK_TIMEOUT_MS   = 1500;   // tragus packets must arrive this often
static const bool     AUTO_ON_BOOT      = false;  // safer: a person turns it on

// --- Timing ---
static const uint32_t STATUS_TX_MS    = 250;
static const uint32_t STATUS_PRINT_MS = 2000;
// WiFi devices allowed on the pole's network: tragus + light + 2 laptops/phones
// for the status page.
static const int      WIFI_MAX_CLIENTS = EVD_MAX_CLIENTS + 2;
static const int      MAX_READ_ERRORS = 5;        // consecutive, before fault
// =============================================================================

AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);
BMP581 sensEvd;
WiFiUDP udp;
WebServer web(80);   // laptop status page: http://192.168.4.1

// ---- EVD (local) sensor ----
bool     evdOk = false;
uint8_t  evdAddr = 0;
float    evdOdrHz = 5.0f;
uint32_t evdPeriodMs = 200;
float    pEvd = 0, tEvd = 0;
uint32_t lastEvdReadMs = 0;      // last GOOD read
uint32_t lastEvdAttemptMs = 0;
int      consecutiveReadErrors = 0;

// ---- Tragus (remote) sensor ----
EvdTragusPacket tragus;
bool     haveTragus = false;
uint32_t lastTragusMs = 0;
uint32_t lastTragusSeq = 0;
uint16_t tragusHzX10 = 0;

// ---- Moving-average ring buffer of pressure difference (tragus - evd), Pa ----
static const int MAX_WINDOW = 128;
double   dpBuf[MAX_WINDOW];
int      windowLen = 15;
int      bufCount = 0, bufHead = 0;
uint32_t holdSamplesUntilMs = 0;   // after motion, ignore samples until then

// ---- History for the "steady enough to tare" check: one point every 2 s, up to 120 s ----
// Each point holds both temperatures and the average dP of the samples since
// the previous point (averaging keeps sensor noise out of the dP trend).
static const uint32_t TEMP_SAMPLE_MS = 2000;
static const int TEMP_HIST = 61;
float    tempHistT[TEMP_HIST], tempHistE[TEMP_HIST];
double   tempHistDp[TEMP_HIST];
uint32_t tempHistMs[TEMP_HIST];
int   tempHistCount = 0, tempHistHead = 0;
uint32_t lastTempHistMs = 0;
double   dpBinSum = 0;                 // dP samples since the last history point
int      dpBinN = 0;
float slopeTragus = 0, slopeEvd = 0;   // degC per minute
float slopeDpCm = 0;                   // cm per minute
bool  tempSpanFull = false;            // temp history covers STABLE_WINDOW_S
bool  dpSpanFull = false;              // dP history (since last move) covers it
uint32_t tempSpanMs = 0, dpSpanMs = 0; // how much history the trends are based on
uint32_t dpValidSinceMs = 0;           // dP points before this (pre-move) are ignored

// ---- Calibration (tare) ----
bool   calibrated = false;
bool     tarePending = false;        // waiting for steady readings to tare
bool     tarePendingByUser = false;  // false = the power-up tare
uint32_t tarePendingSinceMs = 0, lastTareTryMs = 0;
double tareOffsetPa = 0;
float  tareTempTragus = 0, tareTempEvd = 0;
uint32_t tareDoneMs = 0;           // when the last tare happened

// ---- Measurement outputs ----
float    heightErrCm = 0, noiseCm = 0;   // noiseCm = 1-sigma uncertainty of the average
uint16_t measFlags = 0;

// ---- Control ----
EvdActuatorState state = AS_AUTO_OFF;
uint16_t latchedFaults = 0;      // need 'c' to clear
bool     autoEnabled = AUTO_ON_BOOT;
uint32_t persistStartMs = 0;
uint32_t persistLastUsableMs = 0;
int8_t   persistSign = 0;
uint32_t settleStartMs = 0;
int      iteration = 0;
float    cycleMovedMm = 0;
bool     wasMoving = false;
bool     cooldownActive = false;    // a correction cycle ended recently
uint32_t lastCycleEndMs = 0;

// ---- UI ----
bool     rawLogging = false;
bool     verbose = false;         // 'v': detailed status line instead of the simple one
const char* faultReason = "";
uint32_t lastStatusTxMs = 0, lastPrintMs = 0, lastInitTryMs = 0, lastComputeMs = 0;
uint32_t txSeq = 0;
String   serialLine;
bool     btnRaw = false, btnDown = false;   // raw reading / debounced state
uint32_t btnRawChangeMs = 0, btnPressMs = 0, btnReleaseMs = 0;
uint8_t  btnClicks = 0;
bool     btnLongPress = false;
uint8_t  ledAckFlashes = 0;               // LED confirmation after a button action
uint32_t ledAckStartMs = 0;
bool     ledAckActive = false;

// --------------------- Plain-language status text ----------------------------
// Kept in this sketch (not evd_protocol.h) so an older copy of the header in
// the sketch folder still compiles.
const char* stateText(uint8_t s) {
  switch (s) {
    case AS_AUTO_OFF:     return "OFF";
    case AS_IDLE:         return "WATCHING";
    case AS_WAIT_PERSIST: return "CONFIRMING";
    case AS_MOVING:       return "MOVING";
    case AS_SETTLING:     return "SETTLING";
    case AS_FAULT:        return "FAULT";
    default:              return "?";
  }
}

// The single most important problem, in words, or nullptr if there is none.
const char* issueText(uint16_t f, uint16_t faults) {
  if (faults & AF_ESTOP)                         return "E-STOP pressed";
  if (faults & (AF_LIMIT_TOP | AF_LIMIT_BOTTOM)) return "Limit switch hit";
  if (faults & AF_SOFT_LIMIT)                    return "Pole at end of allowed travel";
  if (faults & AF_NO_CONVERGE)                   return "Could not align after several tries";
  if (faults & AF_CYCLE_LIMIT)                   return "Correction needed too much travel";
  if (f & MF_TRAGUS_LINK)                        return "No signal from tragus node";
  if (f & MF_SENSOR_FAULT)                       return "EVD sensor not responding";
  if (f & MF_TRAGUS_FAULT)                       return "Tragus sensor not responding";
  if (!(f & MF_CALIBRATED))                      return "Needs tare (click button)";
  if (f & MF_WARMING_UP)                         return "Collecting readings";
  if (f & MF_TEMP_DRIFT)                         return "Temperature drifted: level by hand, then tare";
  if (f & MF_IMPLAUSIBLE)                        return "Error too large: check sensors";
  if (f & MF_NOISY)                              return "Readings unsteady (draft or movement)";
  return nullptr;
}

// Writes "EVD level (+0.3 cm)", "EVD 2.1 cm HIGH", "EVD 1.8 cm LOW" or "EVD --".
void errorText(char* buf, size_t n, float errCm, uint16_t f, float levelBandCm) {
  bool have = (f & MF_CALIBRATED) &&
              !(f & (MF_SENSOR_FAULT | MF_TRAGUS_LINK | MF_TRAGUS_FAULT | MF_WARMING_UP));
  if (!have)                            snprintf(buf, n, "EVD --");
  else if (fabsf(errCm) <= levelBandCm) snprintf(buf, n, "EVD level (%+.1f cm)", errCm);
  else snprintf(buf, n, "EVD %.1f cm %s", fabsf(errCm), errCm > 0 ? "HIGH" : "LOW");
}

// ------------------------------- Helpers -------------------------------------
float posMm()    { return stepper.currentPosition() / STEPS_PER_MM; }
float targetMm() { return stepper.targetPosition() / STEPS_PER_MM; }
bool  isMoving() { return stepper.distanceToGo() != 0; }

bool inputTripped(int pin, bool normallyClosed) {
  if (pin < 0) return false;
  bool low = digitalRead(pin) == LOW;          // INPUT_PULLUP: closed = LOW
  return normallyClosed ? !low : low;
}
bool topLimit()    { return inputTripped(LIMIT_TOP_PIN, LIMITS_NORMALLY_CLOSED); }
bool bottomLimit() { return inputTripped(LIMIT_BOTTOM_PIN, LIMITS_NORMALLY_CLOSED); }
bool estop()       { return inputTripped(ESTOP_PIN, ESTOP_NORMALLY_CLOSED); }

void driverEnable(bool on) {
  if (ENA_PIN < 0) return;
  digitalWrite(ENA_PIN, on ? DRIVER_ENABLED_LEVEL : !DRIVER_ENABLED_LEVEL);
}

// Immediate stop (low speed, so no deceleration ramp is needed).
void halt() {
  stepper.setCurrentPosition(stepper.currentPosition()); // target = here, speed 0
}

bool linkOk(uint32_t now) { return haveTragus && (now - lastTragusMs) < LINK_TIMEOUT_MS; }

// ------------------------------- EVD sensor ----------------------------------
float configureSensor(BMP581& s, const char* name) {
  // Highest oversampling = lowest noise. Then pick the fastest ODR the chip
  // reports as valid for that oversampling.
  bmp5_osr_odr_press_config osr = {};
  osr.osr_t = BMP5_OVERSAMPLING_8X;
  osr.osr_p = BMP5_OVERSAMPLING_128X;
  if (s.setOSRMultipliers(&osr) != BMP5_OK) {
    Serial.printf("[%s] WARNING: could not set oversampling\n", name);
  }
  const uint8_t odrCodes[] = {BMP5_ODR_10_HZ, BMP5_ODR_05_HZ, BMP5_ODR_04_HZ,
                              BMP5_ODR_03_HZ, BMP5_ODR_02_HZ, BMP5_ODR_01_HZ};
  const float odrVals[] = {10, 5, 4, 3, 2, 1};
  float hz = 0;
  for (size_t i = 0; i < sizeof(odrCodes) && hz == 0; i++) {
    if (s.setODRFrequency(odrCodes[i]) != BMP5_OK) continue;
    delay(20);                                // let OSR_EFF update
    bmp5_osr_odr_eff eff = {};
    if (s.getOSREffective(&eff) == BMP5_OK && eff.odr_is_valid) hz = odrVals[i];
  }
  if (hz == 0) {
    Serial.printf("[%s] WARNING: no valid ODR found, using 1 Hz\n", name);
    s.setODRFrequency(BMP5_ODR_01_HZ);
    hz = 1.0f;
  }
  // On-chip IIR low-pass filter: removes most sample-to-sample noise and short
  // air-pressure gusts (doors, HVAC). Writing it leaves the chip in standby,
  // so switch back to continuous (normal) mode afterwards.
  bmp5_iir_config iir = {};
  iir.set_iir_t = BMP5_IIR_FILTER_COEFF_3;
  iir.set_iir_p = BMP5_IIR_FILTER_COEFF_3;
  iir.shdw_set_iir_t = BMP5_ENABLE;
  iir.shdw_set_iir_p = BMP5_ENABLE;
  if (s.setFilterConfig(&iir) != BMP5_OK) {
    Serial.printf("[%s] WARNING: could not enable IIR filter\n", name);
  }
  if (s.setMode(BMP5_POWERMODE_NORMAL) != BMP5_OK) {
    Serial.printf("[%s] WARNING: could not return to normal mode\n", name);
  }
  return hz;
}

bool initEvdSensor() {
  // Adafruit/SparkFun boards default to 0x47; 0x46 if the address jumper is set.
  const uint8_t addrs[] = {BMP581_I2C_ADDRESS_DEFAULT, BMP581_I2C_ADDRESS_SECONDARY};
  for (uint8_t a : addrs) {
    if (sensEvd.beginI2C(a, Wire) == BMP5_OK) {
      evdAddr = a;
      evdOdrHz = configureSensor(sensEvd, "EVD");
      evdPeriodMs = (uint32_t)(1000.0f / evdOdrHz);
      Serial.printf("EVD sensor OK (%.0f readings/s)\n", evdOdrHz);
      return true;
    }
  }
  Serial.println("** EVD sensor NOT FOUND - check its wiring (retrying every 5 s)");
  return false;
}

bool readEvdSensor() {
  bmp5_sensor_data d = {0, 0};
  int8_t e = sensEvd.getSensorData(&d);
  // A pressure of 0 or wildly out of range also counts as a failed read.
  if (e != BMP5_OK || d.pressure < 30000 || d.pressure > 125000) {
    consecutiveReadErrors++;
    return false;
  }
  consecutiveReadErrors = 0;
  pEvd = d.pressure;
  tEvd = d.temperature;
  return true;
}

bool evdHealthy() { return evdOk && consecutiveReadErrors < MAX_READ_ERRORS; }

// ------------------------------ Processing -----------------------------------
void resetWindow() { bufCount = bufHead = 0; }

void setWindowFromRate(uint16_t hzX10) {
  float hz = hzX10 / 10.0f;
  if (hz <= 0) hz = 1;
  windowLen = constrain((int)lroundf(AVG_WINDOW_S * hz), 3, MAX_WINDOW);
  resetWindow();
  if (verbose) Serial.printf("Tragus rate %.1f Hz -> averaging %d samples (%.1f s)\n", hz,
                             windowLen, windowLen / hz);
}

void pushSample(double dp) {
  dpBuf[bufHead] = dp;
  bufHead = (bufHead + 1) % windowLen;
  if (bufCount < windowLen) bufCount++;
}

// mean of the window, and the 1-sigma uncertainty of that mean (Pa)
void windowStats(double& mean, double& meanSd) {
  double s = 0;
  for (int i = 0; i < bufCount; i++) s += dpBuf[i];
  mean = s / bufCount;
  double v = 0;
  for (int i = 0; i < bufCount; i++) v += (dpBuf[i] - mean) * (dpBuf[i] - mean);
  meanSd = bufCount > 1 ? sqrt(v / (bufCount - 1)) / sqrt((double)bufCount) : 0;
}

// Pa of pressure difference per cm of height, from current air density.
double paPerCm() {
  double rho = pEvd / (R_DRY_AIR * (tEvd + 273.15)); // EVD sensor ~ room air
  return rho * G0 / 100.0;                            // ~0.118 Pa/cm
}

// Least-squares line fit, used for the temperature and dP trends.
struct LineFit {
  double n = 0, sx = 0, sxx = 0, sy = 0, sxy = 0;
  void add(double x, double y) { n++; sx += x; sxx += x * x; sy += y; sxy += x * y; }
  bool ok() const { return n >= 3 && n * sxx - sx * sx > 0; }
  double slope() const { return (n * sxy - sx * sy) / (n * sxx - sx * sx); }
};

// Trends over the last STABLE_WINDOW_S seconds. Uses real timestamps, so gaps
// (link drops, motion holds) are handled.
void computeStabilitySlopes(uint32_t now) {
  uint32_t windowMs = (uint32_t)(STABLE_WINDOW_S * 1000.0f);
  LineFit tT, tE, dP;
  uint32_t oldestAge = 0, oldestDpAge = 0;
  for (int i = 0; i < tempHistCount; i++) {
    int idx = (tempHistHead - 1 - i + TEMP_HIST) % TEMP_HIST;   // newest first
    uint32_t age = now - tempHistMs[idx];
    if (age > windowMs) break;
    double x = -(double)age / 60000.0;                          // minutes
    tT.add(x, tempHistT[idx]);
    tE.add(x, tempHistE[idx]);
    oldestAge = age;
    if ((int32_t)(tempHistMs[idx] - dpValidSinceMs) >= 0) {     // after the last move
      dP.add(x, tempHistDp[idx]);
      oldestDpAge = age;
    }
  }
  tempSpanMs = oldestAge;
  dpSpanMs = oldestDpAge;
  if (tT.ok()) {
    slopeTragus = (float)tT.slope();
    slopeEvd    = (float)tE.slope();
    tempSpanFull = oldestAge + TEMP_SAMPLE_MS > windowMs;
  } else {
    tempSpanFull = false;
  }
  if (dP.ok()) {
    slopeDpCm  = (float)(dP.slope() / paPerCm());
    dpSpanFull = oldestDpAge + TEMP_SAMPLE_MS > windowMs;
  } else {
    dpSpanFull = false;
  }
}

// Called with every accepted dP sample; stores one history point every 2 s.
void updateStabilityHistory(uint32_t now, double dp) {
  dpBinSum += dp;
  dpBinN++;
  if (tempHistCount > 0 && now - lastTempHistMs < TEMP_SAMPLE_MS) return;
  lastTempHistMs = now;
  tempHistT[tempHistHead] = tragus.temperatureC;
  tempHistE[tempHistHead] = tEvd;
  tempHistDp[tempHistHead] = dpBinSum / dpBinN;
  tempHistMs[tempHistHead] = now;
  tempHistHead = (tempHistHead + 1) % TEMP_HIST;
  if (tempHistCount < TEMP_HIST) tempHistCount++;
  dpBinSum = 0;
  dpBinN = 0;
  computeStabilitySlopes(now);
}

// Backstop: neither sensor is still warming or cooling quickly.
bool tempsStable() {
  return tempSpanFull &&
         fabsf(slopeTragus) < TEMP_STABLE_C_PER_MIN &&
         fabsf(slopeEvd) < TEMP_STABLE_C_PER_MIN;
}

// Main test: the zero (dP) has stopped drifting since the last move.
bool dpSteady() {
  return dpSpanFull && fabsf(slopeDpCm) < STABLE_DP_CM_PER_MIN;
}

// Steady enough to tare without forcing (also shown as the STEADY flag).
bool readyToTare() { return dpSteady() && tempsStable(); }

void computeOutput(uint32_t now) {
  measFlags = 0;
  if (calibrated)    measFlags |= MF_CALIBRATED;
  if (readyToTare()) measFlags |= MF_TEMP_STABLE;   // flag now means "steady enough to tare"
  if (!evdHealthy()) measFlags |= MF_SENSOR_FAULT;
  if (!linkOk(now))  measFlags |= MF_TRAGUS_LINK;
  else if (!(tragus.flags & TF_SENSOR_OK)) measFlags |= MF_TRAGUS_FAULT;
  if (measFlags & (MF_SENSOR_FAULT | MF_TRAGUS_LINK | MF_TRAGUS_FAULT)) return;
  if (bufCount < windowLen) { measFlags |= MF_WARMING_UP; return; }

  double meanDp, sdDp;
  windowStats(meanDp, sdDp);
  double k = paPerCm();

  // Temperature compensation of each sensor's offset since tare.
  double tempCorr = TCO_TRAGUS_PA_PER_K * (tragus.temperatureC - tareTempTragus)
                  - TCO_EVD_PA_PER_K    * (tEvd - tareTempEvd);
  double dp = meanDp - (calibrated ? (tareOffsetPa + tempCorr) : 0.0);

  // dp = P_tragus - P_evd. Higher = lower pressure, so dp > 0 means the EVD
  // sensor is ABOVE the tragus  ->  heightErrorCm > 0 (matches protocol).
  heightErrCm = (float)(dp / k);
  noiseCm     = (float)(sdDp / k);

  bool valid = calibrated;
  if (noiseCm > MAX_NOISE_CM) { measFlags |= MF_NOISY; valid = false; }
  // Before a tare the "error" still contains the two sensors' factory offset
  // (often tens of cm), so it is meaningless and must not raise IMPLAUSIBLE:
  // that turned the light flashing red right after power-up, before anyone
  // could tare. Untared data is already never acted on (valid = calibrated,
  // and measDangerous() stops motion while uncalibrated).
  if (calibrated && fabsf(heightErrCm) > MAX_PLAUSIBLE_CM) {
    measFlags |= MF_IMPLAUSIBLE; valid = false;
  }
  if (calibrated &&
      (fabsf(tragus.temperatureC - tareTempTragus) > MAX_TEMP_DRIFT_FROM_TARE_C ||
       fabsf(tEvd - tareTempEvd) > MAX_TEMP_DRIFT_FROM_TARE_C)) {
    measFlags |= MF_TEMP_DRIFT; valid = false;
  }
  if (valid) measFlags |= MF_VALID;
}

// Called for every new tragus packet: pair it with the latest EVD sample.
void onTragusSample(uint32_t now, uint32_t prevTragusMs) {
  if (tragus.sampleHzX10 != tragusHzX10) {
    tragusHzX10 = tragus.sampleHzX10;
    setWindowFromRate(tragusHzX10);
  }
  // A gap in the stream means the window holds stale data: start over.
  if (prevTragusMs != 0 && now - prevTragusMs > LINK_TIMEOUT_MS) resetWindow();

  bool evdFresh = evdHealthy() && now - lastEvdReadMs <= 2 * evdPeriodMs + 50;
  if (!(tragus.flags & TF_SENSOR_OK) || !evdFresh) return;
  if (isMoving() || (int32_t)(now - holdSamplesUntilMs) < 0) return;

  double dp = (double)tragus.pressurePa - (double)pEvd;
  pushSample(dp);
  updateStabilityHistory(now, dp);
  computeOutput(now);

  if (rawLogging) {
    Serial.printf("%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%u\n", (unsigned long)now,
                  tragus.pressurePa, pEvd, tragus.temperatureC, tEvd, dp, heightErrCm,
                  measFlags);
  }
}

// ------------------------------ Calibration ----------------------------------
// Why a tare cannot happen right now, or nullptr if it can. force skips the
// steadiness and noise checks (never the moving/link checks).
const char* tareBlocker(bool force) {
  if (isMoving()) return "pole is moving";
  if (!evdHealthy() || !linkOk(millis()) || bufCount < windowLen)
    return "sensors/link not ready or window not full yet";
  if (force) return nullptr;
  if (!dpSpanFull || !tempSpanFull) return "collecting readings to check they are steady";
  if (!dpSteady())   return "zero still drifting";
  if (!tempsStable()) return "a sensor is still warming up or cooling down";
  double meanDp, sdDp;
  windowStats(meanDp, sdDp);
  if (sdDp / paPerCm() > MAX_NOISE_CM) return "readings too noisy (draft? bumped?)";
  return nullptr;
}

bool doTare(bool force) {
  const char* why = tareBlocker(force);
  if (why) {
    Serial.printf("** Tare not possible: %s\n", why);
    if (verbose) Serial.printf("   trends: dP %+.2f cm/min (need < %.2f), temps %+.2f / %+.2f "
                               "C/min (need < %.2f)\n", slopeDpCm, STABLE_DP_CM_PER_MIN,
                               slopeTragus, slopeEvd, TEMP_STABLE_C_PER_MIN);
    return false;
  }
  double meanDp, sdDp;
  windowStats(meanDp, sdDp);
  uint32_t waitedS = tarePending ? (millis() - tarePendingSinceMs) / 1000 : 0;
  tarePending    = false;
  tareOffsetPa   = meanDp;
  tareTempTragus = tragus.temperatureC;
  tareTempEvd    = tEvd;
  calibrated     = true;
  tareDoneMs     = millis();
  computeOutput(millis());
  Serial.printf("** TARE DONE after waiting %lu s - current height is now 'level'\n",
                (unsigned long)waitedS);
  Serial.printf("   trends at tare: dP %+.2f cm/min, temps tragus %+.3f / evd %+.3f C/min\n",
                slopeDpCm, slopeTragus, slopeEvd);
  if (verbose) Serial.printf("   offset %.2f Pa, Ttragus %.2f C, Tevd %.2f C\n",
                             tareOffsetPa, tareTempTragus, tareTempEvd);
  return true;
}

void startPendingTare(uint32_t now, bool byUser) {
  tarePending = true;
  tarePendingByUser = byUser;
  tarePendingSinceMs = now;
  lastTareTryMs = now;
  if (byUser) Serial.println("** Tare will happen once readings are steady (click again to tare now)");
  else Serial.printf("** Will tare automatically once readings are steady (forced after %lu s)\n",
                     (unsigned long)(TARE_WAIT_MAX_MS / 1000));
}

// A person asked to tare (button click or 't'). Returns 1 = tared, 0 = refused,
// -1 = now waiting for steady readings.
int requestTare(uint32_t now, bool forceIfWaiting) {
  if (tarePending && tarePendingByUser && forceIfWaiting) {
    Serial.println("** Tare forced without waiting");
    return doTare(true) ? 1 : 0;
  }
  if (tarePending && tarePendingByUser) {
    Serial.println("** Tare already waiting for steady readings ('T' forces it)");
    return -1;
  }
  if (tareBlocker(false) == nullptr) return doTare(false) ? 1 : 0;
  startPendingTare(now, true);
  return -1;
}

// Performs a waiting tare as soon as it is allowed; forced after TARE_WAIT_MAX_MS.
void serviceTare(uint32_t now) {
  if (!tarePending || now - lastTareTryMs < 1000) return;
  lastTareTryMs = now;
  bool timeUp = now - tarePendingSinceMs >= TARE_WAIT_MAX_MS;
  if (tareBlocker(timeUp) != nullptr) return;          // keep waiting quietly
  if (timeUp) Serial.printf("** Readings didn't settle in %lu s - taring anyway\n",
                            (unsigned long)(TARE_WAIT_MAX_MS / 1000));
  if (doTare(timeUp)) ledAck(1, now);
}

// ------------------------------- Control -------------------------------------
void enterFault(uint16_t f, const char* why) {
  halt();
  latchedFaults |= f;
  state = AS_FAULT;
  if (f & AF_ESTOP) driverEnable(false);
  faultReason = why;
  Serial.printf("** FAULT: %s. Motor stopped. Fix the cause, then send 'c'.\n", why);
}

// Clear latched faults (serial 'c' or the laptop page's Clear fault button).
// Never moves the pole. Returns false if the E-stop is still pressed, which
// re-enters the fault at once.
bool clearFault(const char* by) {
  latchedFaults = 0;
  if (estop()) { enterFault(AF_ESTOP, "E-STOP still pressed"); return false; }
  driverEnable(HOLD_WHEN_IDLE);
  state = autoEnabled ? AS_IDLE : AS_AUTO_OFF;
  Serial.printf("** Fault cleared (%s)\n", by);
  return true;
}

// Data good enough to *move* on (MF_VALID already implies calibrated + no faults).
bool measActionable() { return (measFlags & MF_VALID) != 0; }
// Data so bad that motion in progress must stop.
bool measDangerous() {
  return !(measFlags & MF_CALIBRATED) ||
         (measFlags & (MF_SENSOR_FAULT | MF_TRAGUS_FAULT | MF_IMPLAUSIBLE));
}

// Request a move to an absolute position (mm). Returns false if refused.
bool requestMoveTo(float tgtMm, bool automatic) {
  if (latchedFaults & AF_ESTOP) return false;
  if (tgtMm > SOFT_LIMIT_UP_MM || tgtMm < -SOFT_LIMIT_DOWN_MM) {
    if (automatic) enterFault(AF_SOFT_LIMIT, "correction exceeds soft travel limit");
    else Serial.println("** Can't move: beyond allowed travel");
    return false;
  }
  if (tgtMm > posMm() && topLimit()) {
    if (automatic) enterFault(AF_LIMIT_TOP, "top limit switch active");
    else Serial.println("** Can't move: top limit switch pressed");
    return false;
  }
  if (tgtMm < posMm() && bottomLimit()) {
    if (automatic) enterFault(AF_LIMIT_BOTTOM, "bottom limit switch active");
    else Serial.println("** Can't move: bottom limit switch pressed");
    return false;
  }
  driverEnable(true);
  stepper.moveTo(lroundf(tgtMm * STEPS_PER_MM));
  return true;
}

// Manual move by a person (serial "u 5"/"d 5", or the laptop page). mm > 0 is
// up. Returns nullptr if the move started, otherwise why it was refused.
const char* manualMove(float mm) {
  if (autoEnabled)     return "Turn auto off first (double-click the button)";
  if (state == AS_FAULT) return "Clear the fault first";
  if (!(fabsf(mm) >= 0.1f && fabsf(mm) <= 50.0f)) return "Amount must be 0.1 to 50 mm";
  float tgt = posMm() + mm;
  if (tgt > SOFT_LIMIT_UP_MM || tgt < -SOFT_LIMIT_DOWN_MM) return "Beyond allowed travel";
  if (mm > 0 && topLimit())    return "Top limit switch pressed";
  if (mm < 0 && bottomLimit()) return "Bottom limit switch pressed";
  if (!requestMoveTo(tgt, false)) return "E-stop active";
  Serial.printf("** Moving pole %s %.1f mm\n", mm > 0 ? "UP" : "DOWN", fabsf(mm));
  return nullptr;
}

// Immediate stop (serial 's', or the laptop page).
void stopPole() {
  halt();
  if (state == AS_MOVING) state = AS_IDLE;
  Serial.println("** Stopped");
}

// One correction step based on the current error.
void startCorrection(float errCm) {
  float moveMm = -GAIN * errCm * 10.0f;          // error>0 (EVD high) -> down
  if (fabsf(moveMm) < MIN_MOVE_MM) { state = AS_IDLE; return; }
  // If the EVD sensor stops tracking the pole (fell off, wrong mount), errors
  // never shrink; cap travel per cycle so that can't drive the pole far.
  if (cycleMovedMm + fabsf(moveMm) > MAX_CYCLE_MOVE_MM) {
    enterFault(AF_CYCLE_LIMIT, "correction cycle exceeded max travel");
    return;
  }
  iteration++;
  Serial.printf("** Correcting (try %d): moving pole %s %.1f mm\n", iteration,
                moveMm > 0 ? "UP" : "DOWN", fabsf(moveMm));
  if (requestMoveTo(posMm() + moveMm, true)) {
    cycleMovedMm += fabsf(moveMm);
    state = AS_MOVING;
  }
}

void setAuto(bool on) {
  autoEnabled = on;
  cooldownActive = false;   // a person just turned it on: allow correcting right away
  halt();
  if (state != AS_FAULT) state = on ? AS_IDLE : AS_AUTO_OFF;
  Serial.printf("** Auto mode %s\n", on ? "ON" : "OFF");
}

// Any motion (automatic or jog) invalidates the averaging window.
void trackMotion(uint32_t now) {
  bool moving = isMoving();
  if (wasMoving && !moving) {
    resetWindow();
    holdSamplesUntilMs = now + MECH_SETTLE_MS;
    // The zero jumped with the move: judge steadiness only from new readings.
    dpValidSinceMs = holdSamplesUntilMs;
    dpBinSum = 0; dpBinN = 0;
    computeStabilitySlopes(now);
    computeOutput(now);     // drop the pre-move VALID flag right away
    if (!HOLD_WHEN_IDLE) driverEnable(false);
  }
  wasMoving = moving;
}

void safetyChecks(uint32_t now) {
  if (ESTOP_PIN >= 0 && estop() && !(latchedFaults & AF_ESTOP)) {
    enterFault(AF_ESTOP, "E-STOP pressed");
  }
  long dir = stepper.distanceToGo();
  if (dir > 0 && topLimit())    enterFault(AF_LIMIT_TOP, "top limit hit while moving");
  if (dir < 0 && bottomLimit()) enterFault(AF_LIMIT_BOTTOM, "bottom limit hit while moving");

  // Automatic motion must stop if we lose trustworthy data.
  if (state == AS_MOVING) {
    if (!linkOk(now)) {
      halt(); state = AS_IDLE;
      Serial.println("** Stopped: lost signal from tragus node");
    } else if (measDangerous()) {
      halt(); state = AS_IDLE;
      Serial.println("** Stopped: sensor readings became unreliable");
    }
  }
}

void controlStep(uint32_t now) {
  if (state == AS_FAULT || state == AS_AUTO_OFF) return;

  float err = heightErrCm;
  bool usable = linkOk(now) && measActionable();
  if (tarePending && state == AS_WAIT_PERSIST) state = AS_IDLE;  // don't start mid-leveling

  switch (state) {
    case AS_IDLE:
      if (cooldownActive && now - lastCycleEndMs >= CORRECTION_COOLDOWN_MS) cooldownActive = false;
      // No new cycle while a tare is waiting (someone is leveling by hand) or
      // right after a cycle (stops chasing slow drift every few seconds).
      if (tarePending || cooldownActive) break;
      if (usable && fabsf(err) > TRIGGER_CM) {
        state = AS_WAIT_PERSIST;
        persistStartMs = now;
        persistLastUsableMs = now;
        persistSign = err > 0 ? 1 : -1;
        Serial.printf("** EVD %.1f cm %s - confirming for %lu s before moving\n", fabsf(err),
                      err > 0 ? "HIGH" : "LOW", (unsigned long)(PERSIST_MS / 1000));
      }
      break;

    case AS_WAIT_PERSIST: {
      if (!usable) {
        // A single noisy/late sample must not restart confirmation; only give
        // up if trustworthy data stays away for a while.
        if (now - persistLastUsableMs > PERSIST_DROPOUT_MS) {
          state = AS_IDLE;
          const char* issue = issueText(measFlags, 0);
          Serial.printf("** Cancelled: %s\n", issue ? issue : "readings unreliable");
          if (verbose) {
            Serial.printf("   no usable data for %lu ms, noise %.2f cm, window %d/%d, flags:",
                          (unsigned long)(now - persistLastUsableMs), noiseCm,
                          bufCount, windowLen);
            printMeasFlags(measFlags);
            Serial.println();
          }
        }
        break;
      }
      persistLastUsableMs = now;
      int8_t sign = err > 0 ? 1 : -1;
      if (fabsf(err) <= TRIGGER_CM || sign != persistSign) {
        state = AS_IDLE;                        // error genuinely went away
        Serial.println("** Misalignment went away on its own - no move needed");
      } else if (now - persistStartMs >= PERSIST_MS) {
        iteration = 0;
        cycleMovedMm = 0;
        startCorrection(err);
      }
      break;
    }

    case AS_MOVING:
      if (!isMoving()) {
        state = AS_SETTLING;
        settleStartMs = now;
      }
      break;

    case AS_SETTLING:
      // trackMotion() emptied the window when the move ended, so a usable
      // reading here is built only from post-move samples.
      if (!usable) {
        if (now - settleStartMs > SETTLE_TIMEOUT_MS) {   // data never came back
          Serial.println("** No reliable readings after the move - stopped trying");
          state = AS_IDLE;
          cooldownActive = true; lastCycleEndMs = now;
        }
        break;
      }
      if (fabsf(err) <= TARGET_CM) {
        Serial.printf("** ALIGNED (%+.1f cm) after %d move(s), %.1f s after misalignment was "
                      "first seen\n", err, iteration, (now - persistStartMs) / 1000.0f);
        state = AS_IDLE;
        cooldownActive = true; lastCycleEndMs = now;
      } else if (iteration >= MAX_ITERATIONS) {
        enterFault(AF_NO_CONVERGE, "not converging (sensor drift? slipping nut?)");
      } else {
        startCorrection(err);
      }
      break;

    default: break;
  }
}

// ------------------------------- Network -------------------------------------
void receivePackets(uint32_t now) {
  int n;
  while ((n = udp.parsePacket()) > 0) {
    // Discard wrong-size packets: an unread packet blocks parsePacket() forever.
    if (n != (int)sizeof(EvdTragusPacket)) { udp.clear(); continue; }
    EvdTragusPacket p;
    udp.read((uint8_t*)&p, sizeof(p));
    if (p.magic != EVD_MAGIC || p.version != EVD_PROTO_VERSION) continue;
    if (haveTragus && p.seq == lastTragusSeq) continue;      // duplicate
    uint32_t prevMs = haveTragus ? lastTragusMs : 0;
    tragus = p;
    lastTragusSeq = p.seq;
    haveTragus = true;
    lastTragusMs = now;
    onTragusSample(now, prevMs);
    stepper.run();
  }
}

// Colour for the status light (light node). Order = priority.
//   flashing red : a person must look (fault, sensor/link lost, temp drift, implausible)
//   yellow       : pole moving, or checking the result of a move
//   blue pulse   : not measuring yet (no tare, tare waiting, tragus never connected)
//   red / green  : |error| above / within TRIGGER_CM (also with auto OFF, to help
//                  manual leveling). Green inside TRIGGER_CM matches when the
//                  system itself would act.
// While the averaging window refills (after any move) the previous colour is
// kept, so the light doesn't blink blue between a move and its result.
EvdLightColor lightColorNow(uint32_t now) {
  static EvdLightColor last = LC_NOT_READY;
  EvdLightColor c;
  bool needsPerson = state == AS_FAULT ||
                     (haveTragus && !linkOk(now)) ||
                     (measFlags & (MF_SENSOR_FAULT | MF_TRAGUS_FAULT | MF_TEMP_DRIFT |
                                   MF_IMPLAUSIBLE));
  if (needsPerson)                                        c = LC_ATTENTION;
  else if (isMoving() || state == AS_MOVING || state == AS_SETTLING) c = LC_YELLOW;
  else if (!haveTragus || !calibrated || tarePending)     c = LC_NOT_READY;
  else if (measFlags & MF_WARMING_UP)                     c = last;
  else c = fabsf(heightErrCm) > TRIGGER_CM ? LC_RED : LC_GREEN;
  last = c;
  return c;
}

// Broadcast to everyone on the pole's WiFi (tragus node + light node).
void sendStatus(uint32_t now) {
  EvdStatusPacket s = {};
  s.magic = EVD_MAGIC;
  s.version = EVD_PROTO_VERSION;
  s.state = state;
  s.faults = latchedFaults | (linkOk(now) ? 0 : AF_LINK_LOST);
  s.seq = ++txSeq;
  s.lastTragusSeq = lastTragusSeq;
  s.measFlags = measFlags;
  s.autoOn = autoEnabled;
  s.heightErrorCm = heightErrCm;
  s.noiseCm = noiseCm;
  s.positionMm = posMm();
  s.targetMm = targetMm();
  s.lightColor = lightColorNow(now);
  udp.beginPacket(WiFi.softAPBroadcastIP(), EVD_UDP_PORT_STATUS);
  udp.write((const uint8_t*)&s, sizeof(s));
  udp.endPacket();
}

// --------------------------------- UI ----------------------------------------
void printHelp() {
  Serial.println("Button:   1 click = tare | 2 clicks = auto on/off");
  Serial.println("Commands: t tare | a auto on/off | u 5 / d 5 move pole 5 mm | s stop "
                 "| c clear fault");
  Serial.println("Debug:    p details | v verbose status | r raw data | T force tare "
                 "| z zero position | h help");
  Serial.println("Tuning:   set (list settings) | set <name> <value>, e.g. set cooldown 10");
}

void printMeasFlags(uint16_t f) {
  if (f & MF_VALID)        Serial.print(" VALID");
  if (f & MF_CALIBRATED)   Serial.print(" CAL");
  if (f & MF_TEMP_STABLE)  Serial.print(" STEADY");
  if (f & MF_SENSOR_FAULT) Serial.print(" EVD_SENSOR_FAULT");
  if (f & MF_TRAGUS_FAULT) Serial.print(" TRAGUS_SENSOR_FAULT");
  if (f & MF_TRAGUS_LINK)  Serial.print(" NO_TRAGUS_LINK");
  if (f & MF_IMPLAUSIBLE)  Serial.print(" IMPLAUSIBLE");
  if (f & MF_NOISY)        Serial.print(" NOISY");
  if (f & MF_TEMP_DRIFT)   Serial.print(" TEMP_DRIFT(re-tare)");
  if (f & MF_WARMING_UP)   Serial.print(" FILLING");
  if (!(f & MF_CALIBRATED)) Serial.print(" NEEDS_TARE");
}

uint32_t cooldownLeftS(uint32_t now) {
  return (CORRECTION_COOLDOWN_MS - min(now - lastCycleEndMs, CORRECTION_COOLDOWN_MS)) / 1000;
}

// The one thing a person most needs to know right now.
const char* statusMessage(uint32_t now, char* buf, size_t n) {
  if (state == AS_FAULT) { snprintf(buf, n, "FAULT: %s (clear it after fixing)", faultReason); return buf; }
  if (tarePending) return "Waiting for steady readings, then tares (click = tare now)";
  const char* issue = issueText(measFlags, 0);
  if (issue) return issue;
  switch (state) {
    case AS_WAIT_PERSIST: return "Misaligned - confirming before moving";
    case AS_MOVING:       return "Moving pole";
    case AS_SETTLING:     return "Checking result of move";
    default: break;
  }
  bool misaligned = fabsf(heightErrCm) > TRIGGER_CM;
  if (!autoEnabled) return misaligned ? "Misaligned (auto is OFF)" : "OK (auto is OFF)";
  if (cooldownActive) { snprintf(buf, n, "OK - next check in %lu s", (unsigned long)cooldownLeftS(now)); return buf; }
  return "OK";
}

// "Tragus 33.4C EVD 24.1C": each sensor's latest temperature, "--" if not reading.
void tempText(char* buf, size_t n, uint32_t now) {
  char t[8] = "  --", e[8] = "  --";
  if (linkOk(now) && (tragus.flags & TF_SENSOR_OK)) snprintf(t, sizeof(t), "%4.1f", tragus.temperatureC);
  if (evdHealthy() && lastEvdReadMs != 0) snprintf(e, sizeof(e), "%4.1f", tEvd);
  snprintf(buf, n, "Tragus %sC EVD %sC", t, e);
}

// Simple line (default):
//   Auto ON  | WATCHING   | EVD level (+0.3 cm)  | pole  +12.0 mm | Tragus 33.4C EVD 24.1C | OK
// Verbose line ('v'): every flag and raw number, for debugging.
void printStatusLine(uint32_t now) {
  char temps[32];
  tempText(temps, sizeof(temps), now);
  if (verbose) {
    Serial.printf("%-10s auto:%s pos %+7.2f mm | err %+6.2f cm (+-%.2f) | %s |",
                  stateText(state), autoEnabled ? "ON " : "OFF", posMm(),
                  heightErrCm, noiseCm, temps);
    printMeasFlags(measFlags);
    if (tarePending) Serial.print(" | TARE WAITING");
    if (cooldownActive && state == AS_IDLE)
      Serial.printf(" | cooldown %lus", (unsigned long)cooldownLeftS(now));
    if (latchedFaults) Serial.printf(" | FAULTS 0x%04X", latchedFaults);
    Serial.printf(" | clients %d\n", WiFi.softAPgetStationNum());
    return;
  }
  char err[32], msg[80];
  errorText(err, sizeof(err), heightErrCm, measFlags, TARGET_CM);
  Serial.printf("Auto %-3s | %-10s | %-20s | pole %+6.1f mm | %s | %s\n",
                autoEnabled ? "ON" : "OFF", stateText(state), err, posMm(), temps,
                statusMessage(now, msg, sizeof(msg)));
}

void printDetail() {
  Serial.println("---- POLE NODE STATUS ----");
  Serial.printf("P tragus %.2f Pa  P evd %.2f Pa  raw dP %.2f Pa\n", tragus.pressurePa,
                pEvd, tragus.pressurePa - pEvd);
  Serial.printf("T tragus %.2f C  T evd %.2f C  slopes %.3f / %.3f C/min (history %d/%d s)\n",
                tragus.temperatureC, tEvd, slopeTragus, slopeEvd,
                (int)(tempSpanMs / 1000), (int)STABLE_WINDOW_S);
  Serial.printf("dP trend %+.2f cm/min (history %d/%d s since last move)  ready to tare: %s\n",
                slopeDpCm, (int)(dpSpanMs / 1000), (int)STABLE_WINDOW_S,
                readyToTare() ? "yes" : "no");
  Serial.printf("Pa per cm %.4f  window %d/%d  EVD ODR %.0f Hz  tragus %.1f Hz\n",
                paPerCm(), bufCount, windowLen, evdOdrHz, tragusHzX10 / 10.0f);
  Serial.printf("Calibrated %s  offset %.2f Pa  tare temps %.2f / %.2f C\n",
                calibrated ? "yes" : "no", tareOffsetPa, tareTempTragus, tareTempEvd);
  Serial.printf("steps/mm %.1f  speed %.1f mm/s  soft limits +%.0f/-%.0f mm\n",
                STEPS_PER_MM, MAX_SPEED_MM_S, SOFT_LIMIT_UP_MM, SOFT_LIMIT_DOWN_MM);
  Serial.printf("limits: top %s bottom %s  estop %s\n",
                LIMIT_TOP_PIN < 0 ? "n/a" : (topLimit() ? "TRIPPED" : "ok"),
                LIMIT_BOTTOM_PIN < 0 ? "n/a" : (bottomLimit() ? "TRIPPED" : "ok"),
                ESTOP_PIN < 0 ? "n/a" : (estop() ? "PRESSED" : "ok"));
  Serial.printf("iteration %d  cycle travel %.1f mm  last tragus seq %lu\n",
                iteration, cycleMovedMm, (unsigned long)lastTragusSeq);
  Serial.printf("AP %s  IP %s  clients %d\n", EVD_WIFI_SSID,
                WiFi.softAPIP().toString().c_str(), WiFi.softAPgetStationNum());
  Serial.println("--------------------------");
}

// ---------------- Live-tunable settings ("set <name> <value>") ---------------
// Lasts until reset. Times are entered in seconds.
struct Setting {
  const char* name;
  float*      f;       // float setting, or
  uint32_t*   ms;      // time setting stored in ms, entered in seconds
  float       lo, hi;
  const char* help;
};
const Setting SETTINGS[] = {
  {"trigger",     &TRIGGER_CM,                 nullptr,                 0.2f, 20,   "cm   error that starts a correction"},
  {"target",      &TARGET_CM,                  nullptr,                 0.1f, 10,   "cm   error that counts as aligned"},
  {"persist",     nullptr,                     &PERSIST_MS,             0,    120,  "s    misalignment must last this long"},
  {"cooldown",    nullptr,                     &CORRECTION_COOLDOWN_MS, 0,    3600, "s    wait after a correction cycle"},
  {"settle",      nullptr,                     &MECH_SETTLE_MS,         0,    30,   "s    ignore readings after a move"},
  {"gain",        &GAIN,                       nullptr,                 0.1f, 1.5f, "     fraction of error corrected per move"},
  {"avg",         &AVG_WINDOW_S,               nullptr,                 0.5f, 12,   "s    averaging window"},
  {"noise",       &MAX_NOISE_CM,               nullptr,                 0.05f,10,   "cm   max noise of the average"},
  {"stable_dp",   &STABLE_DP_CM_PER_MIN,       nullptr,                 0.01f,10,   "cm/min zero drift that counts as steady (tare)"},
  {"stable_rate", &TEMP_STABLE_C_PER_MIN,      nullptr,                 0.01f,5,    "C/min temp trend allowed at tare (backstop)"},
  {"stable_win",  &STABLE_WINDOW_S,            nullptr,                 6,    120,  "s    how long the trends are measured over"},
  {"tare_max",    nullptr,                     &TARE_WAIT_MAX_MS,       0,    3600, "s    waiting tare is forced after this"},
  {"drift",       &MAX_TEMP_DRIFT_FROM_TARE_C, nullptr,                 0.05f,10,   "C    temp change since tare that blocks auto"},
  {"soft_up",     &SOFT_LIMIT_UP_MM,           nullptr,                 0,    1000, "mm   max travel up from 0"},
  {"soft_down",   &SOFT_LIMIT_DOWN_MM,         nullptr,                 0,    1000, "mm   max travel down from 0"},
  {"cycle_max",   &MAX_CYCLE_MOVE_MM,          nullptr,                 1,    1000, "mm   max travel in one correction cycle"},
};
const int NUM_SETTINGS = sizeof(SETTINGS) / sizeof(SETTINGS[0]);

void printSettings() {
  Serial.println("---- SETTINGS (change with: set <name> <value>) ----");
  for (int i = 0; i < NUM_SETTINGS; i++) {
    const Setting& s = SETTINGS[i];
    Serial.printf("  %-11s %8.2f  %s\n", s.name, s.f ? *s.f : *s.ms / 1000.0f, s.help);
  }
  Serial.println("Changes last until reset; copy final values into the sketch.");
}

void handleSet(String args) {
  args.trim();
  if (args.length() == 0) { printSettings(); return; }
  int sp = args.indexOf(' ');
  String name = sp < 0 ? args : args.substring(0, sp);
  if (sp < 0) { Serial.println("** Usage: set <name> <value>   ('set' lists them)"); return; }
  float v = args.substring(sp + 1).toFloat();
  for (int i = 0; i < NUM_SETTINGS; i++) {
    const Setting& s = SETTINGS[i];
    if (!name.equalsIgnoreCase(s.name)) continue;
    if (v < s.lo || v > s.hi) {
      Serial.printf("** %s must be between %g and %g\n", s.name, s.lo, s.hi);
      return;
    }
    if (s.f) *s.f = v; else *s.ms = (uint32_t)lroundf(v * 1000.0f);
    Serial.printf("** %s = %g\n", s.name, v);
    // Side effects of a few settings:
    if (s.f == &AVG_WINDOW_S && tragusHzX10) setWindowFromRate(tragusHzX10);
    if (s.f == &STABLE_WINDOW_S) computeStabilitySlopes(millis());
    if (TARGET_CM >= TRIGGER_CM) Serial.println("   warning: target should be smaller than trigger");
    return;
  }
  Serial.printf("** Unknown setting '%s' ('set' lists them)\n", name.c_str());
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  if (cmd.startsWith("set")) { handleSet(cmd.substring(3)); return; }
  char c = cmd.charAt(0);
  float arg = cmd.length() > 1 ? cmd.substring(1).toFloat() : 0;
  switch (c) {
    case 't': requestTare(millis(), false); break;
    case 'T': doTare(true); break;
    case 'a': setAuto(!autoEnabled); break;
    case 'u': case 'd': {
      if (arg <= 0 || arg > 50) { Serial.println("** Usage: u 5  (moves 5 mm, max 50)"); break; }
      const char* why = manualMove(c == 'u' ? arg : -arg);
      if (why) Serial.printf("** Can't move: %s\n", why);
      break;
    }
    case 's': stopPole(); break;
    case 'c': clearFault("serial"); break;
    case 'z':
      if (isMoving()) { Serial.println("** Stop first ('s')"); break; }
      stepper.setCurrentPosition(0);
      Serial.println("** Pole position set to 0 mm (travel limits now measured from here)");
      break;
    case 'r':
      rawLogging = !rawLogging;
      if (rawLogging)
        Serial.println("ms,p_tragus_pa,p_evd_pa,t_tragus_c,t_evd_c,dp_raw_pa,err_cm,flags");
      break;
    case 'p': printDetail(); break;
    case 'v':
      verbose = !verbose;
      Serial.printf("** Verbose status %s\n", verbose ? "ON" : "OFF");
      break;
    case 'h': case '?': printHelp(); break;
    default: Serial.println("** Unknown command - send 'h' for help"); break;
  }
}

void handleSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleCommand(serialLine); serialLine = ""; }
    else if (serialLine.length() < 32) serialLine += ch;
  }
}

// flashes = 1..3 for a confirmation, 0 for "refused" (rapid flicker)
void ledAck(uint8_t flashes, uint32_t now) {
  ledAckFlashes = flashes;
  ledAckStartMs = now;
  ledAckActive = true;
}

bool buttonPressedRaw() {
  return (BUTTON_PIN >= 0 && digitalRead(BUTTON_PIN) == LOW) ||
         (BOOT_BUTTON_PIN >= 0 && digitalRead(BOOT_BUTTON_PIN) == LOW);
}

// Counts clicks; acts once the button has been released for BUTTON_CLICK_GAP_MS.
void handleButton(uint32_t now) {
  bool raw = buttonPressedRaw();
  if (raw != btnRaw) { btnRaw = raw; btnRawChangeMs = now; }
  if (raw != btnDown && now - btnRawChangeMs >= BUTTON_DEBOUNCE_MS) {
    btnDown = raw;
    if (btnDown) {
      btnPressMs = now;
    } else {
      if (now - btnPressMs > BUTTON_MAX_PRESS_MS) btnLongPress = true;
      btnClicks++;
      btnReleaseMs = now;
    }
  }
  if (btnClicks == 0 || btnDown || now - btnReleaseMs < BUTTON_CLICK_GAP_MS) return;

  uint8_t clicks = btnClicks;
  bool longPress = btnLongPress;
  btnClicks = 0;
  btnLongPress = false;
  if (longPress) {
    Serial.println("** Button held too long - ignored");
  } else if (clicks == 1) {
    int r = requestTare(now, true);
    if (r >= 0) ledAck(r == 1 ? 1 : 0, now);   // waiting: LED shows the waiting blip
  } else if (clicks == 2) {
    setAuto(!autoEnabled);
    ledAck(autoEnabled ? 2 : 3, now);
  } else {
    Serial.printf("** %u clicks ignored (1 = tare, 2 = auto on/off)\n", clicks);
    ledAck(0, now);
  }
}

void updateLed(uint32_t now) {
  if (LED_PIN < 0) return;
  bool on;
  if (ledAckActive) {
    uint32_t t = now - ledAckStartMs;
    if (ledAckFlashes == 0) {                 // refused: rapid flicker for 1 s
      on = (t / 50) % 2;
      if (t >= 1000) ledAckActive = false;
    } else {                                  // 300 ms dark, then N 250 ms flashes
      on = t >= 300 && ((t - 300) / 250) % 2 == 0;
      if (t >= 300 + ledAckFlashes * 500u) ledAckActive = false;
    }
    digitalWrite(LED_PIN, on);
    return;
  }
  if (state == AS_FAULT)                                   on = (now / 100) % 2;  // fast blink
  else if (tarePending)                                    on = now % 1000 < 100; // waiting-tare blip
  else if (state == AS_MOVING || state == AS_SETTLING ||
           state == AS_WAIT_PERSIST)                       on = (now / 500) % 2;  // slow blink
  else if (state == AS_IDLE && measActionable())           on = true;             // solid
  else                                                     on = false;
  digitalWrite(LED_PIN, on);
}

// --------------------------------- Main --------------------------------------
// --------------------------- Laptop status page ------------------------------
// Join the pole's WiFi network (EVD_WIFI_SSID / EVD_WIFI_PASS) from a laptop or
// phone and open http://192.168.4.1. The page asks for /status once a second.
// It shows the system state and has the same manual controls as the serial
// monitor: Clear fault (POST /clear, like 'c'), move up/down by an amount
// (POST /move?mm=5, like "u 5"/"d 5", auto must be OFF) and Stop (POST /stop,
// like 's'). Anyone on the pole's WiFi can use them: keep the password private.

static const char STATUS_PAGE[] PROGMEM = R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>EVD Leveler</title>
<style>
body{font-family:system-ui,Segoe UI,Arial,sans-serif;margin:0;background:#f2f4f7;color:#1d2433}
header{background:#1d2433;color:#fff;padding:14px 18px;font-size:20px;font-weight:600}
#link{float:right;font-size:14px;font-weight:400;margin-top:4px}
main{max-width:760px;margin:0 auto;padding:14px;display:grid;gap:12px;grid-template-columns:1fr 1fr}
.card{background:#fff;border-radius:10px;padding:14px 16px;box-shadow:0 1px 3px #0002}
.wide{grid-column:1/-1}
h2{margin:0 0 10px;font-size:15px;color:#5a6478;text-transform:uppercase;letter-spacing:.04em}
.row{display:flex;justify-content:space-between;align-items:center;padding:5px 0;font-size:16px}
.b{padding:3px 10px;border-radius:12px;font-weight:600;font-size:14px;color:#fff;background:#8a93a5}
.g{background:#1f9d55}.r{background:#d64545}.y{background:#d69e2e}.k{background:#8a93a5}
.big{font-size:22px;font-weight:600}.sub{color:#5a6478;font-size:14px}
@media(max-width:560px){main{grid-template-columns:1fr}}
#fault{display:none;border-left:6px solid #d64545}
button{font:inherit;font-weight:600;color:#fff;background:#d64545;border:0;border-radius:8px;padding:10px 18px;cursor:pointer;margin-top:10px}
button:disabled{background:#8a93a5;cursor:default}
button.mv{background:#2b6cb0;margin-right:8px}button.st{background:#1d2433}
input{font:inherit;width:80px;padding:8px;border:1px solid #c5cbd6;border-radius:8px}
</style></head><body>
<header>EVD Leveler <span id="link">connecting...</span></header>
<main>
<div class="card wide"><div class="big" id="msg">--</div><div class="sub" id="err">--</div></div>
<div class="card wide" id="fault"><h2>Fault</h2>
 <div id="freason">--</div>
 <div class="sub">Fix the cause first. Clearing does not move the pole.</div>
 <button id="clr" onclick="clearFault()">Clear fault</button>
 <div class="sub" id="cres"></div></div>
<div class="card"><h2>Tragus sensor</h2>
 <div class="row">Connected <span class="b" id="tl">--</span></div>
 <div class="row">Sensor <span class="b" id="ts">--</span></div>
 <div class="row sub">Pressure / temp <span id="tv">--</span></div></div>
<div class="card"><h2>EVD sensor</h2>
 <div class="row">Connected <span class="b" id="el">--</span></div>
 <div class="row">Sensor <span class="b" id="es">--</span></div>
 <div class="row sub">Pressure / temp <span id="ev">--</span></div></div>
<div class="card"><h2>Tare</h2>
 <div class="row">Both sensors tared <span class="b" id="tare">--</span></div>
 <div class="row sub" id="tared">--</div></div>
<div class="card"><h2>Automatic correction</h2>
 <div class="row">Auto mode <span class="b" id="auto">--</span></div>
 <div class="row">State <span id="st">--</span></div>
 <div class="row sub">Pole position <span id="pole">--</span></div></div>
<div class="card wide"><h2>Move pole by hand</h2>
 <div class="row">Amount <span><input id="amt" type="number" value="5" min="0.1" max="50" step="0.5"> mm</span></div>
 <button class="mv" id="up" onclick="move(1)">&#9650; Up</button><button class="mv" id="dn" onclick="move(-1)">&#9660; Down</button><button class="st" onclick="post('/stop')">&#9632; Stop</button>
 <div class="sub" id="mres">Auto must be OFF (double-click the pole button). Max 50 mm per move.</div></div>
</main>
<script>
function $(i){return document.getElementById(i)}
function badge(i,txt,c){var e=$(i);e.textContent=txt;e.className='b '+c}
function ago(s){return s<90?s+' s ago':Math.round(s/60)+' min ago'}
var lastOk=0;
async function tick(){
 try{
  var r=await fetch('/status',{cache:'no-store'});var d=await r.json();lastOk=Date.now();
  $('link').textContent='live';
  $('msg').textContent=d.msg;$('err').textContent=d.err;
  var t=d.tragus;
  badge('tl',t.link?'Yes':(t.seen?'Lost':'No'),t.link?'g':'r');
  badge('ts',!t.link?'--':(t.ok?'OK':'Not responding'),!t.link?'k':(t.ok?'g':'r'));
  $('tv').textContent=t.link&&t.ok?t.p.toFixed(1)+' Pa / '+t.t.toFixed(1)+' C':'--';
  var e=d.evd;
  badge('el',e.found?'Yes':'No',e.found?'g':'r');
  badge('es',e.ok?'OK':'Not responding',e.ok?'g':'r');
  $('ev').textContent=e.ok?e.p.toFixed(1)+' Pa / '+e.t.toFixed(1)+' C':'--';
  var a=d.tare;
  if(a.done&&!a.drift){badge('tare','Yes','g');$('tared').textContent='Tared '+ago(a.agoS);}
  else if(a.done&&a.drift){badge('tare','Re-tare','r');$('tared').textContent='Temperature changed since the tare '+ago(a.agoS)+': level by hand, then tare';}
  else if(a.pending){badge('tare','Waiting','y');$('tared').textContent='Waiting '+a.waitS+' s: '+(a.blocker||'taring now');}
  else{badge('tare','No','r');$('tared').textContent='Level by hand, then click the button once';}
  badge('auto',d.auto?'ON':'OFF',d.auto?'g':'k');
  $('st').textContent=d.state;
  $('pole').textContent=(d.pole>=0?'+':'')+d.pole.toFixed(1)+' mm';
  $('fault').style.display=d.fault?'block':'none';
  $('freason').textContent=d.faultReason||'';
  $('up').disabled=$('dn').disabled=d.auto||d.fault;
 }catch(x){}
 if(Date.now()-lastOk>3000){$('link').textContent='NO CONNECTION to pole';}
}
async function clearFault(){
 if(!confirm('Clear the fault? Only do this after fixing the cause.'))return;
 var b=$('clr');b.disabled=true;$('cres').textContent='Clearing...';
 try{
  var r=await fetch('/clear',{method:'POST',cache:'no-store'});
  $('cres').textContent=await r.text();
 }catch(x){$('cres').textContent='No answer from the pole - try again';}
 b.disabled=false;tick();
}
async function post(url){
 try{
  var r=await fetch(url,{method:'POST',cache:'no-store'});
  $('mres').textContent=await r.text();
 }catch(x){$('mres').textContent='No answer from the pole - try again';}
 tick();
}
function move(dir){
 var mm=parseFloat($('amt').value);
 if(!(mm>=0.1&&mm<=50)){$('mres').textContent='Amount must be 0.1 to 50 mm';return;}
 post('/move?mm='+(dir*mm));
}
setInterval(tick,1000);tick();
</script></body></html>)HTML";

void handleStatusJson() {
  uint32_t now = millis();
  char msgBuf[80], err[32], json[900];
  const char* msg = statusMessage(now, msgBuf, sizeof(msgBuf));
  errorText(err, sizeof(err), heightErrCm, measFlags, TARGET_CM);
  bool tLink = linkOk(now);
  bool tOk   = tLink && (tragus.flags & TF_SENSOR_OK);
  bool eOk   = evdHealthy() && lastEvdReadMs != 0;
  const char* blocker = tarePending ? tareBlocker(false) : nullptr;
  snprintf(json, sizeof(json),
    "{\"auto\":%s,\"state\":\"%s\",\"msg\":\"%s\",\"err\":\"%s\",\"pole\":%.2f,"
    "\"tragus\":{\"link\":%s,\"seen\":%s,\"ok\":%s,\"p\":%.2f,\"t\":%.2f},"
    "\"evd\":{\"found\":%s,\"ok\":%s,\"p\":%.2f,\"t\":%.2f},"
    "\"tare\":{\"done\":%s,\"pending\":%s,\"drift\":%s,\"agoS\":%lu,\"waitS\":%lu,"
    "\"blocker\":\"%s\"},\"fault\":%s,\"faultReason\":\"%s\"}",
    autoEnabled ? "true" : "false", stateText(state), msg, err, posMm(),
    tLink ? "true" : "false", haveTragus ? "true" : "false", tOk ? "true" : "false",
    tragus.pressurePa, tragus.temperatureC,
    evdOk ? "true" : "false", eOk ? "true" : "false", pEvd, tEvd,
    calibrated ? "true" : "false", tarePending ? "true" : "false",
    (measFlags & MF_TEMP_DRIFT) ? "true" : "false",
    (unsigned long)(calibrated ? (now - tareDoneMs) / 1000 : 0),
    (unsigned long)(tarePending ? (now - tarePendingSinceMs) / 1000 : 0),
    blocker ? blocker : "",
    state == AS_FAULT ? "true" : "false", state == AS_FAULT ? faultReason : "");
  web.sendHeader("Cache-Control", "no-store");
  web.send(200, "application/json", json);
}

void handleClearPost() {
  bool ok = clearFault("laptop page");
  web.send(200, "text/plain", ok ? "Fault cleared" : "E-STOP still pressed - release it first");
}

void handleMovePost() {
  if (!web.hasArg("mm")) { web.send(400, "text/plain", "Missing amount"); return; }
  float mm = web.arg("mm").toFloat();
  const char* why = manualMove(mm);
  char msg[80];
  if (why) snprintf(msg, sizeof(msg), "Can't move: %s", why);
  else     snprintf(msg, sizeof(msg), "Moving %s %.1f mm", mm > 0 ? "UP" : "DOWN", fabsf(mm));
  web.send(200, "text/plain", msg);
}

void handleStopPost() {
  stopPole();
  web.send(200, "text/plain", "Stopped");
}

void startWebServer() {
  web.on("/", []() { web.send_P(200, "text/html", STATUS_PAGE); });
  web.on("/status", handleStatusJson);
  // Controls accept POST only, so a browser prefetch or a typed URL can't act.
  web.on("/clear", HTTP_POST, handleClearPost);
  web.on("/move",  HTTP_POST, handleMovePost);
  web.on("/stop",  HTTP_POST, handleStopPost);
  web.onNotFound([]() { web.send(404, "text/plain", "Not found"); });
  web.begin();
}

void setup() {
  // Large TX buffer so status prints never block the stepper loop.
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  delay(300);
  Serial.println("\n===== EVD LEVELER - POLE NODE =====");

  if (ENA_PIN >= 0) pinMode(ENA_PIN, OUTPUT);
  driverEnable(HOLD_WHEN_IDLE);
  if (LIMIT_TOP_PIN >= 0)    pinMode(LIMIT_TOP_PIN, INPUT_PULLUP);
  if (LIMIT_BOTTOM_PIN >= 0) pinMode(LIMIT_BOTTOM_PIN, INPUT_PULLUP);
  if (ESTOP_PIN >= 0)        pinMode(ESTOP_PIN, INPUT_PULLUP);
  if (BUTTON_PIN >= 0)       pinMode(BUTTON_PIN, INPUT_PULLUP);
  if (BOOT_BUTTON_PIN >= 0)  pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);
  if (LED_PIN >= 0)          pinMode(LED_PIN, OUTPUT);

  stepper.setPinsInverted(DIR_INVERT, false, false);
  stepper.setMinPulseWidth(10);                     // TB6600 needs >= ~2.5 us
  stepper.setMaxSpeed(MAX_SPEED_MM_S * STEPS_PER_MM);
  stepper.setAcceleration(ACCEL_MM_S2 * STEPS_PER_MM);
  stepper.setCurrentPosition(0);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);
  evdOk = initEvdSensor();

  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  // Tragus node, light node, plus up to 2 laptops/phones for the status page.
  if (!WiFi.softAP(EVD_WIFI_SSID, EVD_WIFI_PASS, EVD_WIFI_CHANNEL, 0, WIFI_MAX_CLIENTS)) {
    Serial.println("** WiFi could NOT start - restart the board");
  }
  udp.begin(EVD_UDP_PORT_POLE);
  startWebServer();
  Serial.printf("WiFi network \"%s\" ready - waiting for tragus and light nodes\n",
                EVD_WIFI_SSID);
  Serial.printf("Laptop status page: join \"%s\", then open http://%s\n",
                EVD_WIFI_SSID, WiFi.softAPIP().toString().c_str());

  state = autoEnabled ? AS_IDLE : AS_AUTO_OFF;
  if (ESTOP_PIN >= 0 && estop()) enterFault(AF_ESTOP, "E-STOP active at boot");
  printHelp();
  Serial.println("Level the EVD to the tragus by hand.");
  startPendingTare(millis(), false);
}

void loop() {
  uint32_t now = millis();

  stepper.run();            // call as often as possible

  // Local EVD sensor at its own output rate (one I2C read is ~1 ms).
  if (!evdHealthy() && now - lastInitTryMs > 5000) {
    lastInitTryMs = now;
    evdOk = initEvdSensor();
    if (evdOk) consecutiveReadErrors = 0;
  }
  if (evdOk && now - lastEvdAttemptMs >= evdPeriodMs) {
    lastEvdAttemptMs = now;
    if (readEvdSensor()) lastEvdReadMs = now;
    stepper.run();
  }

  receivePackets(now);
  stepper.run();
  static bool tragusWasOk = false;
  if (linkOk(now) != tragusWasOk) {
    tragusWasOk = linkOk(now);
    Serial.println(tragusWasOk ? "** Tragus node connected" : "** Lost signal from tragus node");
  }
  // Keep link/fault flags current even when no tragus packets arrive.
  if (now - lastComputeMs >= 100) { lastComputeMs = now; computeOutput(now); }
  trackMotion(now);
  safetyChecks(now);
  controlStep(now);
  serviceTare(now);
  stepper.run();

  web.handleClient();       // laptop status page (returns at once if no request)
  stepper.run();

  handleSerial();
  handleButton(now);
  updateLed(now);

  if (now - lastStatusTxMs >= STATUS_TX_MS) { lastStatusTxMs = now; sendStatus(now); }
  if (!rawLogging && now - lastPrintMs >= STATUS_PRINT_MS) {
    lastPrintMs = now;
    printStatusLine(now);
  }
}

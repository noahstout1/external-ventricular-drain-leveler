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
#include <Preferences.h>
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
// Max pause between the two presses of a double-click. 400 ms was too short
// for a real button: slow double-clicks became two single clicks (= tare, then
// a FORCED tare) instead of auto on/off.
static const uint32_t BUTTON_CLICK_GAP_MS = 700;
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
// Each sensor's coefficient (Pa per K) is MEASURED by the temperature
// calibration ("cal start" in the serial monitor, or the laptop page) and saved
// in flash; it loads at every boot. 0 = not calibrated (no correction).
float TCO_TRAGUS_PA_PER_K = 0.0f;
float TCO_EVD_PA_PER_K    = 0.0f;
bool  tcoCalibrated = false;   // a calibration is loaded
bool  tcoEvdFitted  = false;   // the EVD coefficient was measured too (else 0)
// Temperatures the calibration covered. The correction is trusted only inside
// this range (plus CAL_RANGE_MARGIN_C); outside it the reading is TEMP_DRIFT.
float calTragusMinC = 0, calTragusMaxC = 0, calEvdMinC = 0, calEvdMaxC = 0;
// Generous, because a short calibration covers only a fraction of a degree
// and the pouch keeps warming on a head. Our first log (tragus 27-29 C) was
// a clean straight line, so modest extrapolation is reasonable.
static const float CAL_RANGE_MARGIN_C = 3.0f;
// Without a calibration (and for the EVD sensor if its coefficient wasn't
// measured): if a sensor drifts this far from its temperature at tare, the
// reading is marked invalid (re-tare needed). 0.5 C is ~2 cm of false error.
float MAX_TEMP_DRIFT_FROM_TARE_C = 0.5f;
// Temperature calibration. The person stops it whenever they like; the panel
// shows the running estimate and how certain it is. In our first log 3 min and
// 0.35 C of warming already gave -1.69 +-0.04 Pa/C (16 min, 2 C: -1.71).
static const uint32_t CAL_MIN_MS             = 60UL * 1000;       // readings needed before Finish
static const uint32_t CAL_MAX_MS             = 90UL * 60 * 1000;  // finishes by itself after this
static const float    CAL_MIN_TRAGUS_RANGE_C = 0.1f;  // only so the maths is defined
static const float    CAL_MIN_EVD_RANGE_C    = 0.5f;  // EVD coefficient fitted only above this
static const float    CAL_MAX_ABS_TCO        = 4.0f;  // Pa/K; larger = something moved
static const float    CAL_DECORR_S           = 3.0f;  // samples closer than this aren't independent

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

// ---- Temperature calibration run (see "Temperature calibration" below) ----
struct TcoCalRun {
  bool     running = false;
  uint32_t startMs = 0, lastPrintMs = 0;
  double   n = 0, s1 = 0, s2 = 0, sy = 0, s11 = 0, s22 = 0, s12 = 0, s1y = 0, s2y = 0, syy = 0;
  float    t0T = 0, t0E = 0;
  double   dp0 = 0;
  float    minT = 0, maxT = 0, minE = 0, maxE = 0;
};
TcoCalRun calRun;

// ---- Data log for the laptop page's "Download data (CSV)" ----
// One row every LOG_PERIOD_MS, newest LOG_ROWS kept (3 s x 2400 = 2 hours,
// ~86 KB of RAM). The pressure difference is averaged over each period.
static const uint32_t LOG_PERIOD_MS = 3000;
static const int      LOG_ROWS      = 2400;
struct LogRow {
  uint32_t ms;
  float    tTragus, tEvd, pTragus, pEvd;
  float    dpAvg;                // raw tragus - EVD over the period, Pa (NAN = none)
  float    errCm, poleMm;
  uint16_t flags;                // EvdMeasFlags
  uint8_t  state;                // EvdActuatorState
  uint8_t  bits;                 // LOGB_*
};
enum : uint8_t { LOGB_TARED = 1, LOGB_AUTO = 2, LOGB_MOVING = 4, LOGB_LINK = 8,
                 LOGB_CAL = 16 };
LogRow*  logBuf = nullptr;         // allocated in setup() (too big for static RAM)
int      logCap = 0;               // rows actually allocated (may be < LOG_ROWS)
int      logHead = 0, logCount = 0;
uint32_t lastLogMs = 0;
double   logDpSum = 0;
uint32_t logDpN = 0;
char calResult[140] = "";        // outcome of the last run, for serial/web

struct TcoFit {
  bool ok = false;
  const char* why = "";
  float a = 0, b = 0;            // Pa/K, tragus and EVD
  bool evd = false;              // b was fitted
  float residCm = 0;             // 1-sigma scatter left after the fit
  float se = 0;                  // 1-sigma uncertainty of a, Pa/K
  const char* quality = "";      // "good", "fair" or "rough"
};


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
  if (f & MF_TEMP_DRIFT) return tcoCalibrated
      ? "Sensor temperature outside calibrated range: recalibrate wider"
      : "Temperature drifted: level by hand, then tare";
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
// With a temperature calibration the dP trend is already corrected for
// temperature, so a sensor that is still warming no longer blocks the tare.
bool readyToTare() { return dpSteady() && (tcoCalibrated || tempsStable()); }

// Temperature part of the pressure difference, in Pa, up to a constant. Used
// to correct the dP trend; computeOutput() uses differences of it since tare.
double tempTermPa() {
  return TCO_TRAGUS_PA_PER_K * tragus.temperatureC - TCO_EVD_PA_PER_K * tEvd;
}

bool outsideRange(float t, float lo, float hi) {
  return t < lo - CAL_RANGE_MARGIN_C || t > hi + CAL_RANGE_MARGIN_C;
}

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
  // Temperature limits. With a temperature calibration a sensor may warm
  // freely inside the range the calibration covered; otherwise (or for an
  // EVD coefficient that wasn't measured) it must stay near its tare temp.
  bool driftT = tcoCalibrated
      ? outsideRange(tragus.temperatureC, calTragusMinC, calTragusMaxC)
      : fabsf(tragus.temperatureC - tareTempTragus) > MAX_TEMP_DRIFT_FROM_TARE_C;
  bool driftE = (tcoCalibrated && tcoEvdFitted)
      ? outsideRange(tEvd, calEvdMinC, calEvdMaxC)
      : fabsf(tEvd - tareTempEvd) > MAX_TEMP_DRIFT_FROM_TARE_C;
  if (calibrated && (driftT || driftE)) {
    measFlags |= MF_TEMP_DRIFT; valid = false;
  }
  if (valid) measFlags |= MF_VALID;
}

// Called for every new tragus packet: pair it with the latest EVD sample.
// ------------------------- Temperature calibration ---------------------------
// One-time bench measurement (per tragus sensor) of how far each sensor's
// pressure reading moves per degree C. Both sensors stay still (auto OFF, pole
// not moving) while the tragus sensor warms by a few degrees, so every change
// in the pressure difference is temperature effect. A least-squares fit of
//     dP = c + a * T_tragus - b * T_evd
// gives a = TCO_TRAGUS_PA_PER_K and b = TCO_EVD_PA_PER_K, which are saved in
// flash. b is fitted only if the EVD temperature changed enough, independently
// of the tragus; otherwise it is 0 and the EVD keeps the tare-drift limit.
void calAddSample(double dp) {
  if (!calRun.running) return;
  TcoCalRun& c = calRun;
  float tT = tragus.temperatureC, tE = tEvd;
  if (c.n == 0) {
    c.t0T = c.minT = c.maxT = tT;
    c.t0E = c.minE = c.maxE = tE;
    c.dp0 = dp;
  }
  // Centred values keep the sums precise over thousands of samples.
  double x1 = tT - c.t0T, x2 = tE - c.t0E, y = dp - c.dp0;
  c.n++;
  c.s1 += x1; c.s2 += x2; c.sy += y;
  c.s11 += x1 * x1; c.s22 += x2 * x2; c.s12 += x1 * x2;
  c.s1y += x1 * y;  c.s2y += x2 * y;  c.syy += y * y;
  c.minT = fminf(c.minT, tT); c.maxT = fmaxf(c.maxT, tT);
  c.minE = fminf(c.minE, tE); c.maxE = fmaxf(c.maxE, tE);
}

TcoFit calFit() {
  TcoFit f;
  const TcoCalRun& c = calRun;
  if (c.n < 100) { f.why = "collecting readings"; return f; }
  double n = c.n;
  double C11 = c.s11 - c.s1 * c.s1 / n, C22 = c.s22 - c.s2 * c.s2 / n;
  double C12 = c.s12 - c.s1 * c.s2 / n;
  double C1y = c.s1y - c.s1 * c.sy / n, C2y = c.s2y - c.s2 * c.sy / n;
  double Cyy = c.syy - c.sy * c.sy / n;
  if (c.maxT - c.minT < CAL_MIN_TRAGUS_RANGE_C || C11 <= 0) {
    f.why = "tragus temperature has not changed yet - warm the pouch a little";
    return f;
  }
  double ka = 0, kb = 0;
  // Fit the EVD term only if its temperature moved, and not in lockstep with
  // the tragus (then the two effects can't be told apart).
  if (c.maxE - c.minE >= CAL_MIN_EVD_RANGE_C && C22 > 0) {
    double det = C11 * C22 - C12 * C12;
    if (det > 0 && C12 * C12 < 0.9 * C11 * C22) {
      ka = (C22 * C1y - C12 * C2y) / det;
      kb = (C11 * C2y - C12 * C1y) / det;
      f.evd = true;
    }
  }
  if (!f.evd) ka = C1y / C11;
  double sse = Cyy - ka * C1y - kb * C2y;
  f.residCm = (float)(sqrt(fmax(sse, 0.0) / n) / paPerCm());
  // Uncertainty of the tragus coefficient. Neighbouring samples share the
  // sensors' filtering, so count one independent sample per CAL_DECORR_S.
  double perIndep = fmax(1.0, CAL_DECORR_S * (tragusHzX10 / 10.0));
  f.se = (float)sqrt(fmax(sse, 0.0) / fmax(n - 2, 1.0) / C11 * perIndep);
  float rel = f.se / fmaxf(fabsf((float)ka), 0.3f);
  f.quality = rel < 0.05f ? "good" : rel < 0.15f ? "fair" : "rough";
  f.a = (float)ka;
  f.b = (float)-kb;              // dP = c + a*T_tragus - b*T_evd
  if (fabsf(f.a) > CAL_MAX_ABS_TCO || fabsf(f.b) > CAL_MAX_ABS_TCO) {
    f.why = "result far too large - did a sensor move or get pressed?";
    return f;
  }
  f.ok = true;
  return f;
}

bool calReady(uint32_t now) {
  return calRun.running && now - calRun.startMs >= CAL_MIN_MS && calFit().ok;
}

// Forget the dP/temperature trends (they depend on the correction in use).
void resetTrendHistory() {
  tempHistCount = tempHistHead = 0;
  dpBinSum = 0;
  dpBinN = 0;
  tempSpanFull = dpSpanFull = false;
}

void saveTco() {
  Preferences p;
  p.begin("evd", false);
  p.putBool("tcoOk", tcoCalibrated);
  p.putBool("tcoEvd", tcoEvdFitted);
  p.putFloat("tcoT", TCO_TRAGUS_PA_PER_K);
  p.putFloat("tcoE", TCO_EVD_PA_PER_K);
  p.putFloat("tTmin", calTragusMinC);
  p.putFloat("tTmax", calTragusMaxC);
  p.putFloat("tEmin", calEvdMinC);
  p.putFloat("tEmax", calEvdMaxC);
  p.end();
}

void loadTco() {
  Preferences p;
  p.begin("evd", false);
  tcoCalibrated = p.getBool("tcoOk", false);
  if (tcoCalibrated) {
    tcoEvdFitted        = p.getBool("tcoEvd", false);
    TCO_TRAGUS_PA_PER_K = p.getFloat("tcoT", 0);
    TCO_EVD_PA_PER_K    = p.getFloat("tcoE", 0);
    calTragusMinC       = p.getFloat("tTmin", 0);
    calTragusMaxC       = p.getFloat("tTmax", 0);
    calEvdMinC          = p.getFloat("tEmin", 0);
    calEvdMaxC          = p.getFloat("tEmax", 0);
  }
  p.end();
  if (tcoCalibrated)
    Serial.printf("Temperature correction loaded: tragus %+.3f Pa/C, EVD %+.3f Pa/C "
                  "(tragus %.1f-%.1f C)\n", TCO_TRAGUS_PA_PER_K, TCO_EVD_PA_PER_K,
                  calTragusMinC, calTragusMaxC);
  else
    Serial.println("No temperature calibration saved - run 'cal start' (see 'h')");
}

// Each returns a message for the person (serial or web).
const char* calStart(uint32_t now) {
  if (calRun.running)    return "Calibration is already running";
  if (autoEnabled)       return "Turn auto off first (double-click the button)";
  if (state == AS_FAULT) return "Clear the fault first";
  if (isMoving())        return "Wait for the pole to stop";
  if (!linkOk(now) || !evdHealthy()) return "Both sensors must be connected and working";
  calRun = TcoCalRun();
  calRun.running = true;
  calRun.startMs = calRun.lastPrintMs = now;
  snprintf(calResult, sizeof(calResult), "Running - keep both sensors still");
  Serial.println("** Temperature calibration started. Keep both sensors and the pole still");
  Serial.println("   while the tragus sensor warms; 'cal save' whenever the estimate looks good.");
  return "Calibration started - keep both sensors still while the tragus warms";
}

const char* calFinish(uint32_t now) {
  static char msg[140];
  if (!calRun.running) return "No calibration is running";
  uint32_t el = now - calRun.startMs;
  if (el < CAL_MIN_MS) {
    snprintf(msg, sizeof(msg), "Keep going: needs at least %lu s of readings (%lu s so far)",
             (unsigned long)(CAL_MIN_MS / 1000), (unsigned long)(el / 1000));
    return msg;
  }
  TcoFit f = calFit();
  if (!f.ok) { snprintf(msg, sizeof(msg), "Can't save yet: %s", f.why); return msg; }
  calRun.running = false;
  TCO_TRAGUS_PA_PER_K = f.a;
  TCO_EVD_PA_PER_K    = f.evd ? f.b : 0.0f;
  tcoEvdFitted        = f.evd;
  calTragusMinC = calRun.minT;  calTragusMaxC = calRun.maxT;
  calEvdMinC    = calRun.minE;  calEvdMaxC    = calRun.maxE;
  tcoCalibrated = true;
  saveTco();
  resetTrendHistory();
  if (f.evd)
    snprintf(calResult, sizeof(calResult),
             "Saved: tragus %+.2f +-%.2f Pa/C (%s), EVD %+.2f Pa/C, measured at tragus %.1f-%.1f C",
             f.a, f.se, f.quality, f.b, calRun.minT, calRun.maxT);
  else
    snprintf(calResult, sizeof(calResult),
             "Saved: tragus %+.2f +-%.2f Pa/C (%s), EVD not measured, measured at tragus %.1f-%.1f C",
             f.a, f.se, f.quality, calRun.minT, calRun.maxT);
  Serial.printf("** Temperature calibration %s\n", calResult);
  return calResult;
}

const char* calCancel() {
  if (!calRun.running) return "No calibration is running";
  calRun.running = false;
  snprintf(calResult, sizeof(calResult), "Cancelled - nothing saved");
  Serial.println("** Temperature calibration cancelled");
  return calResult;
}

// Use known coefficients without a calibration run (values an earlier run or
// a data log gave). Each is "how far that sensor's reading moves per degree C
// of its own temperature". Our logs (Dec 2026): tragus -1.71 Pa/C, EVD about
// -1.78 Pa/C (same sensor type, so similar). The temperatures they apply over
// aren't known, so they are trusted over a wide fixed range. Without an EVD
// value the EVD keeps the 0.5 C tare-drift limit.
static const float CAL_MANUAL_MIN_C = 15.0f, CAL_MANUAL_MAX_C = 40.0f;
const char* calSetManual(float a, bool hasEvd, float b) {
  static char msg[100];
  if (calRun.running) return "Cancel the running calibration first";
  if (!(fabsf(a) <= CAL_MAX_ABS_TCO) || (hasEvd && !(fabsf(b) <= CAL_MAX_ABS_TCO))) {
    snprintf(msg, sizeof(msg), "Values must be between -%.1f and %.1f Pa/C",
             CAL_MAX_ABS_TCO, CAL_MAX_ABS_TCO);
    return msg;
  }
  TCO_TRAGUS_PA_PER_K = a;
  TCO_EVD_PA_PER_K    = hasEvd ? b : 0.0f;
  tcoEvdFitted        = hasEvd;
  calTragusMinC = CAL_MANUAL_MIN_C;  calTragusMaxC = CAL_MANUAL_MAX_C;
  calEvdMinC = hasEvd ? CAL_MANUAL_MIN_C : 0;
  calEvdMaxC = hasEvd ? CAL_MANUAL_MAX_C : 0;
  tcoCalibrated = true;
  saveTco();
  resetTrendHistory();
  if (hasEvd)
    snprintf(calResult, sizeof(calResult), "Saved entered values: tragus %+.2f Pa/C, EVD %+.2f Pa/C", a, b);
  else
    snprintf(calResult, sizeof(calResult), "Saved entered value: tragus %+.2f Pa/C (no EVD correction)", a);
  Serial.printf("** Temperature correction %s\n", calResult);
  return calResult;
}

const char* calClear() {
  if (calRun.running) return "Cancel the running calibration first";
  tcoCalibrated = tcoEvdFitted = false;
  TCO_TRAGUS_PA_PER_K = TCO_EVD_PA_PER_K = 0;
  saveTco();
  resetTrendHistory();
  snprintf(calResult, sizeof(calResult), "Cleared - no temperature correction");
  Serial.println("** Temperature calibration cleared");
  return calResult;
}

void calProgressText(char* buf, size_t n, uint32_t now) {
  if (!calRun.running) { snprintf(buf, n, "%s", calResult); return; }
  uint32_t el = (now - calRun.startMs) / 1000;
  float rT = calRun.n > 0 ? calRun.maxT - calRun.minT : 0;
  int len = snprintf(buf, n, "%lu:%02lu elapsed, tragus temp changed %.2f C",
                     (unsigned long)(el / 60), (unsigned long)(el % 60), rT);
  if (len <= 0 || (size_t)len >= n) return;
  TcoFit f = calFit();
  if (f.ok)
    snprintf(buf + len, n - len, ". Estimate %+.2f +-%.2f Pa/C (%s)%s", f.a, f.se, f.quality,
             el * 1000UL < CAL_MIN_MS ? " - Finish after 1 min" : " - Finish whenever you like");
  else
    snprintf(buf + len, n - len, ". %s", f.why);
}

void serviceCal(uint32_t now) {
  if (!calRun.running) return;
  const char* stop = nullptr;
  if (autoEnabled)            stop = "auto was turned on";
  else if (isMoving())        stop = "the pole moved";
  else if (state == AS_FAULT) stop = "a fault occurred";
  if (stop) {
    calRun.running = false;
    snprintf(calResult, sizeof(calResult), "Stopped because %s - nothing saved, start again", stop);
    Serial.printf("** Temperature calibration %s\n", calResult);
    return;
  }
  if (now - calRun.startMs >= CAL_MAX_MS) {
    calFinish(now);
    if (calRun.running) {        // still not usable after the longest run
      TcoFit f = calFit();
      calRun.running = false;
      snprintf(calResult, sizeof(calResult), "Timed out without a usable result (%s)", f.why);
      Serial.printf("** Temperature calibration %s\n", calResult);
    }
    return;
  }
  if (now - calRun.lastPrintMs >= 60000) {
    calRun.lastPrintMs = now;
    char buf[160];
    calProgressText(buf, sizeof(buf), now);
    Serial.printf("** Temp calibration: %s\n", buf);
  }
}

// ------------------------------- Data log ------------------------------------
void allocLog() {
  for (int rows = LOG_ROWS; rows >= 100 && !logBuf; rows /= 2) {
    logBuf = (LogRow*)malloc(sizeof(LogRow) * rows);
    if (logBuf) logCap = rows;
  }
  Serial.printf("Data log: %d rows (%.0f min)\n", logCap, logCap * LOG_PERIOD_MS / 60000.0f);
}

void serviceLog(uint32_t now) {
  if (!logBuf) return;
  if (logCount > 0 && now - lastLogMs < LOG_PERIOD_MS) return;
  lastLogMs = now;
  LogRow& r = logBuf[logHead];
  r.ms      = now;
  r.tTragus = tragus.temperatureC;
  r.tEvd    = tEvd;
  r.pTragus = tragus.pressurePa;
  r.pEvd    = pEvd;
  r.dpAvg   = logDpN ? (float)(logDpSum / logDpN) : NAN;
  r.errCm   = heightErrCm;
  r.poleMm  = posMm();
  r.flags   = measFlags;
  r.state   = state;
  r.bits    = (calibrated ? LOGB_TARED : 0) | (autoEnabled ? LOGB_AUTO : 0) |
              (isMoving() ? LOGB_MOVING : 0) | (linkOk(now) ? LOGB_LINK : 0) |
              (calRun.running ? LOGB_CAL : 0);
  logDpSum = 0;
  logDpN = 0;
  logHead = (logHead + 1) % logCap;
  if (logCount < logCap) logCount++;
}

void clearLog() {
  logHead = logCount = 0;
  logDpSum = 0;
  logDpN = 0;
  Serial.println("** Data log cleared");
}

// GET /log.csv : the whole log, oldest first, streamed in chunks.
void handleLogCsv() {
  // Sending takes ~1 s, during which the motor would pause mid-move.
  if (isMoving()) {
    web.send(409, "text/plain", "The pole is moving - download again once it stops.");
    return;
  }
  uint32_t now = millis();
  web.sendHeader("Content-Disposition", "attachment; filename=evd_log.csv");
  web.sendHeader("Cache-Control", "no-store");
  web.setContentLength(CONTENT_LENGTH_UNKNOWN);
  web.send(200, "text/csv", "");
  static char buf[1500];
  int len = snprintf(buf, sizeof(buf),
      "# EVD leveler data log, %d rows every %lu s, downloaded at %lu s after boot\n"
      "# tared %s  tare offset %.3f Pa  tare temps tragus %.2f C evd %.2f C\n"
      "# temp correction %s  tragus %.4f Pa/C  evd %.4f Pa/C  (tragus %.1f-%.1f C)  Pa per cm %.4f\n"
      "time_s,t_tragus_c,t_evd_c,p_tragus_pa,p_evd_pa,dp_raw_pa,err_cm,pole_mm,"
      "tared,auto,moving,link,calibrating,state,flags\n",
      logCount, (unsigned long)(LOG_PERIOD_MS / 1000), (unsigned long)(now / 1000),
      calibrated ? "yes" : "no", tareOffsetPa, tareTempTragus, tareTempEvd,
      tcoCalibrated ? "ON" : "OFF", TCO_TRAGUS_PA_PER_K, TCO_EVD_PA_PER_K,
      calTragusMinC, calTragusMaxC, paPerCm());
  int start = logCap ? (logHead - logCount + logCap) % logCap : 0;
  for (int i = 0; i < logCount; i++) {
    const LogRow& r = logBuf[(start + i) % logCap];
    char dp[16];
    if (isnan(r.dpAvg)) dp[0] = '\0';
    else snprintf(dp, sizeof(dp), "%.3f", r.dpAvg);
    len += snprintf(buf + len, sizeof(buf) - len,
        "%.1f,%.3f,%.3f,%.3f,%.3f,%s,%.3f,%.2f,%d,%d,%d,%d,%d,%s,%u\n",
        r.ms / 1000.0f, r.tTragus, r.tEvd, r.pTragus, r.pEvd, dp, r.errCm, r.poleMm,
        (r.bits & LOGB_TARED) ? 1 : 0, (r.bits & LOGB_AUTO) ? 1 : 0,
        (r.bits & LOGB_MOVING) ? 1 : 0, (r.bits & LOGB_LINK) ? 1 : 0,
        (r.bits & LOGB_CAL) ? 1 : 0, stateText(r.state), (unsigned)r.flags);
    if (len > (int)sizeof(buf) - 200) {   // a row is < 150 chars
      web.sendContent(buf, len);
      len = 0;
      stepper.run();
    }
  }
  if (len > 0) web.sendContent(buf, len);
  web.sendContent("");                     // end of chunked response
}

void handleLogClearPost() {
  clearLog();
  web.send(200, "text/plain", "Data log cleared - recording a fresh log");
}

void handleCal(String args) {
  args.trim();
  uint32_t now = millis();
  const char* msg;
  if (args == "start")                         msg = calStart(now);
  else if (args == "save" || args == "finish") msg = calFinish(now);
  else if (args == "cancel")                   msg = calCancel();
  else if (args == "clear")                    msg = calClear();
  else if (args.startsWith("set ")) {          // "cal set -1.71" or "cal set -1.71 -1.78"
    String v = args.substring(4);
    v.trim();
    int sp = v.indexOf(' ');
    msg = sp < 0 ? calSetManual(v.toFloat(), false, 0)
                 : calSetManual(v.substring(0, sp).toFloat(), true, v.substring(sp + 1).toFloat());
  }
  else {
    char buf[160];
    calProgressText(buf, sizeof(buf), now);
    Serial.printf("Temperature correction: %s  tragus %+.3f Pa/C  EVD %+.3f Pa/C%s\n",
                  tcoCalibrated ? "ON" : "OFF", TCO_TRAGUS_PA_PER_K, TCO_EVD_PA_PER_K,
                  tcoCalibrated && !tcoEvdFitted ? " (not measured)" : "");
    if (tcoCalibrated)
      Serial.printf("  trusted for tragus %.1f-%.1f C%s\n", calTragusMinC, calTragusMaxC,
                    tcoEvdFitted ? "" : "; EVD keeps the tare-drift limit");
    Serial.printf("  %s\n", buf[0] ? buf : "No calibration run yet");
    Serial.println("  cal start | cal save | cal cancel | cal clear | cal set -1.71 -1.78");
    return;
  }
  Serial.printf("** %s\n", msg);
}

void onTragusSample(uint32_t now, uint32_t prevTragusMs) {
  if (tragus.sampleHzX10 != tragusHzX10) {
    tragusHzX10 = tragus.sampleHzX10;
    setWindowFromRate(tragusHzX10);
  }
  // A gap in the stream means the window holds stale data: start over.
  if (prevTragusMs != 0 && now - prevTragusMs > LINK_TIMEOUT_MS) resetWindow();

  bool evdFresh = evdHealthy() && now - lastEvdReadMs <= 2 * evdPeriodMs + 50;
  if (!(tragus.flags & TF_SENSOR_OK) || !evdFresh) return;
  double dp = (double)tragus.pressurePa - (double)pEvd;
  logDpSum += dp;                // data log: every good pair, moving or not
  logDpN++;
  if (isMoving() || (int32_t)(now - holdSamplesUntilMs) < 0) return;

  pushSample(dp);
  updateStabilityHistory(now, dp - tempTermPa());   // trend of the corrected zero
  calAddSample(dp);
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
  if (!tcoCalibrated && !tempsStable()) return "a sensor is still warming up or cooling down";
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
  if (calRun.running)    return "Temperature calibration is running (cancel it first)";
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
  Serial.println("Temp cal: cal (status) | cal start | cal save | cal cancel | cal clear | cal set -1.71 -1.78");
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
  Serial.printf("Temp correction %s  tragus %+.3f Pa/C  EVD %+.3f Pa/C  (tragus %.1f-%.1f C)%s\n",
                tcoCalibrated ? "ON" : "OFF", TCO_TRAGUS_PA_PER_K, TCO_EVD_PA_PER_K,
                calTragusMinC, calTragusMaxC, calRun.running ? "  CALIBRATING" : "");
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
  if (cmd.startsWith("cal")) { handleCal(cmd.substring(3)); return; }   // before 'c'!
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
// like 's'), Auto on/off (POST /auto?on=1|0, like 'a' or a double-click),
// plus the temperature calibration (POST /cal?do=start|finish|
// cancel|clear, like "cal start" etc.). Anyone on the pole's WiFi can use
// them: keep the password private.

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
button.mv{background:#2b6cb0;margin-right:8px}button.st{background:#1d2433;margin-right:8px}
button:disabled,button.mv:disabled,button.st:disabled{background:#c5cbd6;color:#f2f4f7;cursor:not-allowed}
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
 <div class="row sub">Pole position <span id="pole">--</span></div>
 <button class="mv" id="autob" onclick="toggleAuto()">Turn auto ON</button>
 <div class="sub" id="ares"></div></div>
<div class="card wide"><h2>Move pole by hand</h2>
 <div class="row">Amount <span><input id="amt" type="number" value="5" min="0.1" max="50" step="0.5"> mm</span></div>
 <button class="mv" id="up" onclick="move(1)">&#9650; Up</button><button class="mv" id="dn" onclick="move(-1)">&#9660; Down</button><button class="st" onclick="post('/stop')">&#9632; Stop</button>
 <div class="sub" id="mres">Auto must be OFF (double-click the pole button). Max 50 mm per move.</div></div>
<div class="card wide"><h2>Data log</h2>
 <div class="row">Recorded <span id="logm">--</span></div>
 <div class="sub">One row every 3 s: both temperatures and pressures, the error, pole position and status. Keeps the last 2 hours.</div>
 <a href="/log.csv" download="evd_log.csv"><button class="mv">Download data (CSV)</button></a><button class="st" onclick="clearLog()">Clear log</button>
 <div class="sub" id="lres"></div></div>
<div class="card wide"><h2>Temperature calibration</h2>
 <div class="row">Temperature correction <span class="b" id="calb">--</span></div>
 <div class="sub" id="cali">--</div>
 <div class="sub" id="calk" style="margin-top:6px"></div>
 <div style="margin-top:10px"><b id="calhead">Recalibrate</b></div>
 <div class="row" id="calp" style="justify-content:flex-start">--</div>
 <button class="mv" id="cals" onclick="cal('start')">Start</button><button class="mv" id="calf" onclick="cal('finish')">Finish &amp; save</button><button class="st" id="calc" onclick="cal('cancel')">Cancel</button>
 <div style="margin-top:12px"><b>Or enter a known value</b></div>
 <div class="row" style="justify-content:flex-start;gap:8px">Tragus <input id="calv" type="number" step="0.01" value="-1.71"> Pa/C
  &nbsp; EVD <input id="calve" type="number" step="0.01" value="-1.78"> Pa/C
  <button class="mv" id="calu" onclick="calSet()">Use these values</button></div>
 <div class="sub">From our logs (Dec 2026): tragus -1.71 Pa/C, EVD about -1.78 Pa/C. Leave EVD empty to correct the tragus only. Only use values measured for the sensors that are fitted.</div>
 <div style="margin-top:12px"><button class="st" id="calx" onclick="cal('clear')">Clear saved correction</button></div>
 <div class="sub" id="cres2"></div>
 <details class="sub" style="margin-top:8px"><summary>How to calibrate (once per tragus sensor, a few minutes)</summary><ol>
 <li>Auto OFF. Start with the tragus node at room temperature, in its pouch, lying still next to the EVD sensor. Any fixed height is fine.</li>
 <li>Press Start. Then warm the pouch <b>without moving or pressing on it</b>, e.g. rest a warm (not hot) water bottle beside it, or just let the tragus node warm itself in its pouch.</li>
 <li>Do not touch either sensor or move the pole. Moving the pole stops the run.</li>
 <li>Watch the estimate. Press Finish &amp; save whenever you like (after 1 min); "good" means the estimate has settled. More warming gives a better estimate. The correction is trusted up to 3 C beyond the temperatures you covered.</li></ol></details></div>
</main>
<script>
function $(i){return document.getElementById(i)}
function badge(i,txt,c){var e=$(i);e.textContent=txt;e.className='b '+c}
function ago(s){return s<90?s+' s ago':Math.round(s/60)+' min ago'}
var lastOk=0,d0=null;
async function tick(){
 try{
  var r=await fetch('/status',{cache:'no-store'});var d=await r.json();lastOk=Date.now();d0=d;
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
  if(a.pending){
   badge('tare',a.done?'New tare waiting':'Waiting','y');
   $('tared').textContent=(a.done?'The tare from '+ago(a.agoS)+' is still in use. ':'')+
    'New tare waiting '+a.waitS+' s: '+(a.blocker||'taring now')+'. Click the pole button again to tare now.';}
  else if(a.done&&!a.drift){badge('tare','Yes','g');$('tared').textContent='Tared '+ago(a.agoS);}
  else if(a.done&&a.drift){badge('tare','Re-tare','r');$('tared').textContent='Temperature changed since the tare '+ago(a.agoS)+': level by hand, then tare';}
  else{badge('tare','No','r');$('tared').textContent='Level by hand, then click the button once';}
  badge('auto',d.auto?'ON':'OFF',d.auto?'g':'k');
  $('autob').textContent=d.auto?'Turn auto OFF':'Turn auto ON';$('autob').disabled=d.fault;
  $('st').textContent=d.state;
  $('pole').textContent=(d.pole>=0?'+':'')+d.pole.toFixed(1)+' mm';
  $('fault').style.display=d.fault?'block':'none';
  $('freason').textContent=d.faultReason||'';
  $('up').disabled=$('dn').disabled=d.auto||d.fault||d.cal.run;
  $('logm').textContent=d.logMin.toFixed(1)+' min ('+d.logRows+' rows)';
  var c=d.cal;calQ=c.q||'';
  badge('calb',c.run?'Calibrating':(c.ok?'ON':'Not calibrated'),c.run?'y':(c.ok?'g':'k'));
  $('cali').textContent=c.ok?('Tragus '+c.tT.toFixed(3)+' Pa/C, EVD '+(c.evd?c.tE.toFixed(3)+' Pa/C':'not measured')+'. Trusted for tragus '+c.lo.toFixed(1)+' to '+c.hi.toFixed(1)+' C (now '+(t.link?t.t.toFixed(1):'--')+' C)'):'No temperature correction yet: the tragus must stay within 0.5 C of its tare temperature.';
  $('calp').textContent=c.msg||'';
  $('calk').textContent=c.ok?'Saved on the pole and kept after power-off. Nothing to do to keep it: only recalibrate if the tragus sensor, board or pouch changes.':'';
  $('calhead').textContent=c.ok?'Recalibrate (replaces the saved value)':'Calibrate';
  $('cals').textContent=c.ok?'Start recalibration':'Start';
  $('cals').disabled=c.run||d.auto||d.fault;$('calf').disabled=!c.run;
  $('calu').disabled=c.run;
  $('calc').disabled=!c.run;$('calx').disabled=c.run||!c.ok;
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
async function post(url,out){
 out=out||'mres';
 try{
  var r=await fetch(url,{method:'POST',cache:'no-store'});
  $(out).textContent=await r.text();
 }catch(x){$(out).textContent='No answer from the pole - try again';}
 tick();
}
function toggleAuto(){
 var on=!(d0&&d0.auto);
 if(on&&!confirm('Turn auto ON? The pole will move by itself to keep the EVD level with the tragus.'))return;
 post('/auto?on='+(on?1:0),'ares');
}
function clearLog(){
 if(!confirm('Clear the data log and start recording a fresh one?'))return;
 post('/logclear','lres');
}
var calQ='';
function calSet(){
 var v=parseFloat($('calv').value),e=$('calve').value.trim(),ev=parseFloat(e);
 if(isNaN(v)){$('cres2').textContent='Enter a tragus value, e.g. -1.71';return;}
 if(e!==''&&isNaN(ev)){$('cres2').textContent='EVD value must be a number, or empty';return;}
 if(!confirm('Use tragus '+v.toFixed(2)+' Pa/C'+(e===''?' (no EVD correction)':', EVD '+ev.toFixed(2)+' Pa/C')+'? This replaces any saved values.'))return;
 post('/cal?do=set&a='+v+(e===''?'':'&b='+ev),'cres2');
}
function cal(act){
 if(act=='start'&&d0&&d0.cal.ok&&!confirm('A correction is already saved and in use. Recalibrating will replace it when you press Finish & save. Continue?'))return;
 if(act=='start'&&!confirm('Start temperature calibration? Keep both sensors still and do not move the pole until you press Finish & save.'))return;
 if(act=='clear'&&!confirm('Delete the saved temperature correction?'))return;
 if(act=='finish'&&calQ=='rough'&&!confirm('The estimate is still rough. Save it anyway? (Waiting longer or warming more improves it.)'))return;
 post('/cal?do='+act,'cres2');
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
  char msgBuf[80], err[32], json[1600], calMsg[160];
  calProgressText(calMsg, sizeof(calMsg), now);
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
    "\"blocker\":\"%s\"},\"fault\":%s,\"faultReason\":\"%s\","
    "\"cal\":{\"ok\":%s,\"evd\":%s,\"tT\":%.4f,\"tE\":%.4f,\"lo\":%.2f,\"hi\":%.2f,"
    "\"run\":%s,\"ready\":%s,\"q\":\"%s\",\"msg\":\"%s\"},\"logRows\":%d,\"logMin\":%.2f}",
    autoEnabled ? "true" : "false", stateText(state), msg, err, posMm(),
    tLink ? "true" : "false", haveTragus ? "true" : "false", tOk ? "true" : "false",
    tragus.pressurePa, tragus.temperatureC,
    evdOk ? "true" : "false", eOk ? "true" : "false", pEvd, tEvd,
    calibrated ? "true" : "false", tarePending ? "true" : "false",
    (measFlags & MF_TEMP_DRIFT) ? "true" : "false",
    (unsigned long)(calibrated ? (now - tareDoneMs) / 1000 : 0),
    (unsigned long)(tarePending ? (now - tarePendingSinceMs) / 1000 : 0),
    blocker ? blocker : "",
    state == AS_FAULT ? "true" : "false", state == AS_FAULT ? faultReason : "",
    tcoCalibrated ? "true" : "false", tcoEvdFitted ? "true" : "false",
    TCO_TRAGUS_PA_PER_K, TCO_EVD_PA_PER_K, calTragusMinC, calTragusMaxC,
    calRun.running ? "true" : "false", calReady(now) ? "true" : "false",
    calRun.running ? calFit().quality : "", calMsg,
    logCount, logCount * (LOG_PERIOD_MS / 60000.0f));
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

void handleCalPost() {
  String act = web.arg("do");
  uint32_t now = millis();
  const char* msg = act == "start"  ? calStart(now)
                  : act == "finish" ? calFinish(now)
                  : act == "cancel" ? calCancel()
                  : act == "clear"  ? calClear()
                  : act == "set"    ? (web.hasArg("a")
                                       ? calSetManual(web.arg("a").toFloat(), web.hasArg("b"),
                                                      web.arg("b").toFloat())
                                       : "Missing value")
                  : "Unknown action";
  web.send(200, "text/plain", msg);
}

void handleAutoPost() {
  bool on = web.arg("on") == "1";
  if (on && state == AS_FAULT) { web.send(200, "text/plain", "Clear the fault first"); return; }
  bool wasCal = calRun.running;
  setAuto(on);
  ledAck(on ? 2 : 3, millis());
  web.send(200, "text/plain", on ? (wasCal ? "Auto ON (this stopped the temperature calibration)"
                                           : "Auto ON")
                                 : "Auto OFF");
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
  web.on("/auto",  HTTP_POST, handleAutoPost);
  web.on("/cal",   HTTP_POST, handleCalPost);
  web.on("/log.csv", handleLogCsv);                       // read-only download
  web.on("/logclear", HTTP_POST, handleLogClearPost);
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
  loadTco();
  allocLog();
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
  serviceCal(now);
  serviceLog(now);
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

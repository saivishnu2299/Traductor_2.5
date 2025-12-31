#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_LSM9DS1.h>

// ---------------------------- User-tunable constants ----------------------------

// Serial
static const uint32_t SERIAL_BAUD = 115200;

// Flex thresholds from README (normalized 0–100)
static const float FLEX_THRESHOLD_LOW  = 20.0f;  // straight
static const float FLEX_THRESHOLD_HIGH = 80.0f;  // bent

// Accelerometer motion threshold from README (m/s^2)
static const float ACCEL_THRESHOLD = 5.0f;       // used for motion events (jerk)

// Flex calibration window
static const uint32_t CALIBRATION_MS = 8000;     // capture min/max during this time
static const uint16_t CALIBRATION_SAMPLE_MS = 10;

// Smoothing
static const float FLEX_EMA_ALPHA = 0.25f;       // 0..1 (higher = less smoothing)

// Recognition debouncing
static const uint8_t STABLE_REQUIRED_COUNT = 8;  // consecutive loops required
static const uint32_t MIN_PRINT_INTERVAL_MS = 200;

// Motion windows for dynamic letters
static const uint32_t J_MOTION_WINDOW_MS = 700;  // must detect motion recently while in I handshape
static const uint32_t Z_MOTION_WINDOW_MS = 700;  // must detect motion recently while in Z-base handshape

// Orientation heuristics (optional)
// These depend on how the IMU is mounted. If these do not work for your mount, set them to 0 to ignore orientation.
static const float ORIENT_SIDEWAYS_G_MIN = 0.60f; // fraction of 1g along a chosen axis to call "sideways"
static const float ORIENT_DOWN_G_MIN     = 0.60f; // fraction of 1g along a chosen axis to call "downward"

// Thumb-placement heuristics for A/S/T and M/N (not directly measurable, so we approximate)
static const float THUMB_STRAIGHT_MAX_FOR_A = 35.0f; // thumb value below this favors A (thumb along index)
static const float THUMB_DEEP_TUCK_FOR_T    = 92.0f; // thumb very bent favors T
static const float THUMB_INNER_TUCK_FOR_MN  = 85.0f; // thumb bent inside favors M/N vs S

// Heuristics for U/V/R
static const float INDEX_MIDDLE_DIFF_FOR_U  = 6.0f;  // smaller diff favors U (together)
static const float INDEX_MIDDLE_DIFF_FOR_R  = 14.0f; // larger diff may indicate "crossed" (R) via uneven bend

// Curved-hand heuristics for C/O/E
static const float CURVE_AVG_SPLIT_CO = 50.0f;       // avg flex < 50 => C, else O (approximation)
static const float E_AVG_MIN          = 62.0f;       // avg flex >= 62 and none straight => E (approximation)

// Debug
static const bool DEBUG_PRINT_SENSORS = false;

// ---------------------------- Pins and finger mapping ----------------------------

// README: A0–A4 for 5 flex sensors
enum Finger : uint8_t { THUMB = 0, INDEX = 1, MIDDLE = 2, RING = 3, PINKY = 4 };
static const uint8_t NUM_FINGERS = 5;

// Default mapping assumption (documented): A0=Thumb, A1=Index, A2=Middle, A3=Ring, A4=Pinky
static const uint8_t FLEX_PINS[NUM_FINGERS] = { A0, A1, A2, A3, A4 };

// ---------------------------- IMU ----------------------------

Adafruit_LSM9DS1 lsm = Adafruit_LSM9DS1();
static bool imuAvailable = false;

// We keep last accel sample for jerk-based motion detection
static float lastAx = 0.0f, lastAy = 0.0f, lastAz = 0.0f;
static bool  haveLastAccel = false;
static uint32_t lastMotionMs = 0;

// Low-pass estimate of gravity direction (for orientation heuristics)
static float gAx = 0.0f, gAy = 0.0f, gAz = 0.0f;
static const float GRAV_LP_ALPHA = 0.05f; // small alpha for gravity estimate

// ---------------------------- Flex calibration and filtering ----------------------------

static int flexMinRaw[NUM_FINGERS];
static int flexMaxRaw[NUM_FINGERS];

static float flexNorm[NUM_FINGERS];       // normalized 0–100 (raw)
static float flexSmooth[NUM_FINGERS];     // normalized 0–100 (smoothed)

// ---------------------------- Finger state classification ----------------------------

enum BendState : uint8_t { STRAIGHT = 0, SLIGHT = 1, BENT = 2 };
static BendState state[NUM_FINGERS];

// ---------------------------- Debounce state ----------------------------

static char lastPrinted = '\0';
static char lastCandidate = '\0';
static uint8_t stableCount = 0;
static uint32_t lastPrintMs = 0;

// ---------------------------- Helpers ----------------------------

static float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static float absf(float v) { return (v < 0.0f) ? -v : v; }

static float sqrtf_approx(float x) {
  // Arduino has sqrtf, but some cores only have sqrt. Use sqrt for portability.
  return (float)sqrt((double)x);
}

static void classifyFingers() {
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    const float v = flexSmooth[i];
    if (v <= FLEX_THRESHOLD_LOW) state[i] = STRAIGHT;
    else if (v >= FLEX_THRESHOLD_HIGH) state[i] = BENT;
    else state[i] = SLIGHT;
  }
}

static bool isStraight(Finger f) { return state[f] == STRAIGHT; }
static bool isBent(Finger f)     { return state[f] == BENT; }
static bool isSlight(Finger f)   { return state[f] == SLIGHT; }

static bool noneStraightAllFingers() {
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    if (state[i] == STRAIGHT) return false;
  }
  return true;
}

static bool allSlightAllFingers() {
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    if (state[i] != SLIGHT) return false;
  }
  return true;
}

static bool allBentExceptThumb() {
  return isBent(INDEX) && isBent(MIDDLE) && isBent(RING) && isBent(PINKY);
}

static float avgFlexAllFingers() {
  float s = 0.0f;
  for (uint8_t i = 0; i < NUM_FINGERS; i++) s += flexSmooth[i];
  return s / (float)NUM_FINGERS;
}

// ---------------------------- Flex calibration ----------------------------

static void calibrateFlexSensors() {
  Serial.println(F("Traductor calibration starting."));
  Serial.println(F("For the next several seconds: flex fully, then relax fully, repeatedly."));
  Serial.println(F("This records min/max for each flex sensor."));

  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    flexMinRaw[i] = 1023;
    flexMaxRaw[i] = 0;
    flexSmooth[i] = 0.0f;
    flexNorm[i] = 0.0f;
  }

  const uint32_t start = millis();
  uint32_t lastSample = 0;

  while (millis() - start < CALIBRATION_MS) {
    const uint32_t now = millis();
    if (now - lastSample < CALIBRATION_SAMPLE_MS) continue;
    lastSample = now;

    for (uint8_t i = 0; i < NUM_FINGERS; i++) {
      const int raw = analogRead(FLEX_PINS[i]);
      if (raw < flexMinRaw[i]) flexMinRaw[i] = raw;
      if (raw > flexMaxRaw[i]) flexMaxRaw[i] = raw;
    }
  }

  Serial.println(F("Calibration complete. Min/Max raw values:"));
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    Serial.print(F("Finger "));
    Serial.print(i);
    Serial.print(F(": min="));
    Serial.print(flexMinRaw[i]);
    Serial.print(F(" max="));
    Serial.println(flexMaxRaw[i]);

    // Fail gracefully if calibration span is too small
    if (flexMaxRaw[i] - flexMinRaw[i] < 20) {
      Serial.print(F("Warning: small calibration span on finger "));
      Serial.print(i);
      Serial.println(F(". Using default [0..1023] mapping for that finger."));
      flexMinRaw[i] = 0;
      flexMaxRaw[i] = 1023;
    }
  }

  Serial.println(F("Start signing. Recognized letters will print when stable."));
}

// ---------------------------- Flex reading and smoothing ----------------------------

static void readFlexSensors() {
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    const int raw = analogRead(FLEX_PINS[i]);

    // Normalize to 0..100 as described in README
    const int mn = flexMinRaw[i];
    const int mx = flexMaxRaw[i];

    float norm = 0.0f;
    if (mx > mn) {
      norm = ((float)(raw - mn) * 100.0f) / (float)(mx - mn);
    } else {
      // Should not happen due to calibration guard, but fail safely.
      norm = (float)raw * (100.0f / 1023.0f);
    }
    norm = clampf(norm, 0.0f, 100.0f);
    flexNorm[i] = norm;

    // EMA smoothing
    flexSmooth[i] = (FLEX_EMA_ALPHA * norm) + ((1.0f - FLEX_EMA_ALPHA) * flexSmooth[i]);
  }
}

// ---------------------------- IMU reading and motion/orientation ----------------------------

static bool readIMU(float &ax, float &ay, float &az, bool &motionEvent, bool &isSideways, bool &isDownward) {
  motionEvent = false;
  isSideways = false;
  isDownward = false;

  if (!imuAvailable) return false;

  // Read IMU data
  lsm.read();
  sensors_event_t a, m, g, temp;
  lsm.getEvent(&a, &m, &g, &temp);

  ax = a.acceleration.x;
  ay = a.acceleration.y;
  az = a.acceleration.z;

  // Jerk-based motion detection:
  // README says use ACCEL_THRESHOLD (5.0 m/s^2) to detect significant motion.
  if (haveLastAccel) {
    const float dx = ax - lastAx;
    const float dy = ay - lastAy;
    const float dz = az - lastAz;
    const float jerkMag = sqrtf_approx(dx*dx + dy*dy + dz*dz);
    if (jerkMag >= ACCEL_THRESHOLD) {
      motionEvent = true;
      lastMotionMs = millis();
    }
  }
  lastAx = ax; lastAy = ay; lastAz = az;
  haveLastAccel = true;

  // Gravity estimate for rough orientation heuristics (optional).
  // Note: depends on sensor mounting orientation on glove.
  gAx = (1.0f - GRAV_LP_ALPHA) * gAx + GRAV_LP_ALPHA * ax;
  gAy = (1.0f - GRAV_LP_ALPHA) * gAy + GRAV_LP_ALPHA * ay;
  gAz = (1.0f - GRAV_LP_ALPHA) * gAz + GRAV_LP_ALPHA * az;

  // Convert to "g fractions" using 9.81
  const float gx = gAx / 9.81f;
  const float gy = gAy / 9.81f;
  const float gz = gAz / 9.81f;

  // "Sideways" heuristic: one axis has strong lateral gravity component
  // "Downward" heuristic: one axis has strong gravity component in the "down" direction
  // Because mounting is unknown, these are best-effort and may need tuning or disabling.
  if (ORIENT_SIDEWAYS_G_MIN > 0.0f) {
    // Treat large |gx| as "sideways" by default (adjust if needed for your mount)
    if (absf(gx) >= ORIENT_SIDEWAYS_G_MIN) isSideways = true;
  }
  if (ORIENT_DOWN_G_MIN > 0.0f) {
    // Treat large |gy| as "downward" by default (adjust if needed for your mount)
    if (absf(gy) >= ORIENT_DOWN_G_MIN) isDownward = true;
  }

  return true;
}

// ---------------------------- Letter recognition ----------------------------

/*
  Letter mapping, based on README descriptions, translated into measurable rules:

  Flex sensors measure bend (0 straight to 100 bent). We classify each finger:
    straight: <= 20
    slightly bent: (20..80)
    bent: >= 80

  README handshapes contain details that flex sensors cannot directly measure (thumb crossing, finger separation).
  Where needed, we apply reasonable heuristics using:
    - thumb flex degree,
    - index-middle flex difference,
    - motion events,
    - optional orientation heuristics.

  Dynamic letters:
    - J: same as I, plus motion.
    - Z: index extended with motion while in Z-base.

  If multiple letters match, priority order below attempts to reduce collisions.
*/
static char recognizeLetter(bool motionEvent, bool isSideways, bool isDownward) {
  // Precompute a few common patterns
  const bool fistCore = allBentExceptThumb();  // index/middle/ring/pinky bent
  const float thumbV = flexSmooth[THUMB];
  const float idxV = flexSmooth[INDEX];
  const float midV = flexSmooth[MIDDLE];
  const float ringV = flexSmooth[RING];
  const float pinkV = flexSmooth[PINKY];
  const float avgAll = avgFlexAllFingers();

  // 1) I and J (pinky up)
  // I: Pinky straight up, all other fingers folded down, thumb across folded fingers
  if (isStraight(PINKY) && isBent(INDEX) && isBent(MIDDLE) && isBent(RING)) {
    // Thumb in I is "rests across folded fingers" which we approximate as not-straight.
    if (!isStraight(THUMB)) {
      // J: same handshape as I, with pinky tracing a J in air (motion)
      if (imuAvailable && (millis() - lastMotionMs) <= J_MOTION_WINDOW_MS) return 'J';
      return 'I';
    }
  }

  // 2) Y: Thumb and pinky extended out. Index/middle/ring folded down.
  if (isStraight(THUMB) && isStraight(PINKY) && isBent(INDEX) && isBent(MIDDLE) && isBent(RING)) {
    return 'Y';
  }

  // 3) W: Index, middle, ring straight and separated; pinky folded; thumb tucked.
  // Separation is not measurable; we use finger states only.
  if (isStraight(INDEX) && isStraight(MIDDLE) && isStraight(RING) && isBent(PINKY) && isBent(THUMB)) {
    return 'W';
  }

  // 4) B: Fingers straight and together; thumb crosses palm (tucked).
  // Together is not measurable; we use states.
  if (isStraight(INDEX) && isStraight(MIDDLE) && isStraight(RING) && isStraight(PINKY) && isBent(THUMB)) {
    return 'B';
  }

  // 5) F: Thumb and index touch forming circle; middle/ring/pinky straight up.
  // Touch is not measurable; we approximate as thumb+index slightly bent while others straight.
  if (isStraight(MIDDLE) && isStraight(RING) && isStraight(PINKY)) {
    if ((isSlight(INDEX) || isBent(INDEX)) && (isSlight(THUMB) || isBent(THUMB))) {
      // Avoid colliding with B (already handled) where index is straight.
      return 'F';
    }
  }

  // 6) X: Index bent into a hook; other fingers folded; thumb along side/front of folded fingers.
  // Hook is approximated as index slightly bent while others bent.
  if (isSlight(INDEX) && isBent(MIDDLE) && isBent(RING) && isBent(PINKY) && !isStraight(THUMB)) {
    return 'X';
  }

  // 7) "K/P" family: Index and middle extended up and slightly apart; thumb touches middle; ring/pinky folded.
  // Thumb touching middle is not measurable; approximate as thumb not bent-deep (not a fist thumb).
  if (isStraight(INDEX) && isStraight(MIDDLE) && isBent(RING) && isBent(PINKY) && !isBent(THUMB)) {
    // P: same as K but oriented downward
    if (imuAvailable && isDownward) return 'P';
    return 'K';
  }

  // 8) "U/V/R/H" family: Index and middle extended; ring/pinky folded; thumb folded down or tucked
  if (isStraight(INDEX) && isStraight(MIDDLE) && isBent(RING) && isBent(PINKY) && isBent(THUMB)) {
    // H: index and middle extended together sideways; thumb tucked; ring/pinky down
    if (imuAvailable && isSideways) return 'H';

    // U: index and middle together (not measurable) -> use small flex difference
    // V: index and middle separated -> use larger flex difference
    // R: index and middle crossed -> not measurable, heuristic: larger flex difference plus slightly bent values
    const float diffIM = absf(idxV - midV);

    // R heuristic: both are near-straight but not perfectly, and show larger mismatch
    if ((diffIM >= INDEX_MIDDLE_DIFF_FOR_R) && (idxV > FLEX_THRESHOLD_LOW) && (midV > FLEX_THRESHOLD_LOW)) {
      return 'R';
    }

    if (diffIM <= INDEX_MIDDLE_DIFF_FOR_U) return 'U';
    return 'V';
  }

  // 9) "G/Q/L" family:
  // G: index and thumb extended parallel (sideways pinch); others folded; hand held sideways
  // Q: same as G but oriented downward
  // L: index up and thumb out; others folded (upright L)
  if (isStraight(THUMB) && isStraight(INDEX) && isBent(MIDDLE) && isBent(RING) && isBent(PINKY)) {
    if (imuAvailable && isDownward) return 'Q';
    if (imuAvailable && isSideways) return 'G';
    return 'L';
  }

  // 10) D and Z:
  // D: index straight up; middle/ring/pinky folded; thumb touches middle (approx: thumb slightly bent, not deep)
  // Z: index extended tracing a Z in air (motion) while other fingers folded
  if (isStraight(INDEX) && isBent(MIDDLE) && isBent(RING) && isBent(PINKY)) {
    // Z-base approximation: thumb folded (bent) plus recent motion
    if (isBent(THUMB) && imuAvailable && (millis() - lastMotionMs) <= Z_MOTION_WINDOW_MS) {
      return 'Z';
    }
    // D approximation: thumb not fully bent
    if (!isBent(THUMB)) return 'D';
  }

  // 11) A, S, T, plus M/N approximation (fist family)
  // A: fist; thumb along side of index (approx: thumb straighter)
  // S: fist; thumb crosses over front of folded fingers (approx: thumb bent but not super deep)
  // T: fist; thumb tucked between index and middle (approx: thumb very bent)
  if (fistCore) {
    if (thumbV <= THUMB_STRAIGHT_MAX_FOR_A) return 'A';

    if (thumbV >= THUMB_DEEP_TUCK_FOR_T) return 'T';

    // M/N are described as thumb tucked under fingers (inside), not crossing front.
    // Not directly measurable. Approximate:
    // - If thumb is quite bent (inside) but not as extreme as T, return N or M.
    // - Distinguish M vs N by ring finger bend strength (very rough heuristic).
    if (thumbV >= THUMB_INNER_TUCK_FOR_MN) {
      // M: thumb under three fingers (index, middle, ring)
      // N: thumb under two fingers (index, middle)
      // Heuristic: if ring is "more bent" than others, lean M.
      // This is a best-effort approximation; adjust constants if needed.
      if (ringV >= (FLEX_THRESHOLD_HIGH + 5.0f)) return 'M';
      return 'N';
    }

    return 'S';
  }

  // 12) C, O, E:
  // C: hand curved into a C (approx: all fingers slightly bent, average lower)
  // O: fingertips meet thumb forming O (approx: all fingers slightly bent, average higher)
  // E: fingertips curl toward thumb (approx: none straight, average quite high, thumb bent)
  if (noneStraightAllFingers()) {
    // E heuristic first to avoid colliding with O
    if (avgAll >= E_AVG_MIN && (isBent(THUMB) || thumbV >= 70.0f)) {
      return 'E';
    }

    // C/O heuristic when all are slight (best match to "curved")
    if (allSlightAllFingers()) {
      if (avgAll < CURVE_AVG_SPLIT_CO) return 'C';
      return 'O';
    }
  }

  // 13) Remaining letters with simple flex-only approximations:

  // N already approximated above, but if user signs with less extreme thumb, allow it here too.
  // (Keep minimal, do not add more complexity than needed.)

  // (No confident match)
  return '\0';
}

// ---------------------------- Debounce and output ----------------------------

static void handleOutput(char candidate) {
  if (candidate == '\0') {
    // Reset stability when nothing matches.
    lastCandidate = '\0';
    stableCount = 0;
    return;
  }

  if (candidate == lastCandidate) {
    if (stableCount < 255) stableCount++;
  } else {
    lastCandidate = candidate;
    stableCount = 1;
  }

  const uint32_t now = millis();
  if (stableCount >= STABLE_REQUIRED_COUNT) {
    // Print only if changed and not too fast
    if (candidate != lastPrinted && (now - lastPrintMs) >= MIN_PRINT_INTERVAL_MS) {
      Serial.println(candidate);
      lastPrinted = candidate;
      lastPrintMs = now;
    }
  }
}

// ---------------------------- Setup and loop ----------------------------

static void setupIMU() {
  // Attempt IMU init
  imuAvailable = lsm.begin();
  if (!imuAvailable) {
    Serial.println(F("Warning: LSM9DS1 not detected. Continuing without IMU features (motion, orientation)."));
    return;
  }

  // Configure ranges (common settings)
  lsm.setupAccel(lsm.LSM9DS1_ACCELRANGE_2G);
  lsm.setupMag(lsm.LSM9DS1_MAGGAIN_4GAUSS);
  lsm.setupGyro(lsm.LSM9DS1_GYROSCALE_245DPS);

  Serial.println(F("LSM9DS1 detected and initialized."));
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);

  Serial.println(F("Traductor ASL Alphabet Translator starting..."));

  Wire.begin();
  setupIMU();

  // Initialize raw reads to avoid uninitialized smoothing
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    pinMode(FLEX_PINS[i], INPUT);
    flexSmooth[i] = 0.0f;
  }

  calibrateFlexSensors();

  // Initialize IMU state
  haveLastAccel = false;
  lastMotionMs = 0;
}

void loop() {
  // Read flex
  readFlexSensors();
  classifyFingers();

  // Read IMU (if available)
  float ax = 0.0f, ay = 0.0f, az = 0.0f;
  bool motionEvent = false;
  bool isSideways = false;
  bool isDownward = false;

  if (imuAvailable) {
    readIMU(ax, ay, az, motionEvent, isSideways, isDownward);
  }

  // Recognize letter
  const char candidate = recognizeLetter(motionEvent, isSideways, isDownward);

  // Optional sensor debug
  if (DEBUG_PRINT_SENSORS) {
    Serial.print(F("Flex: "));
    for (uint8_t i = 0; i < NUM_FINGERS; i++) {
      Serial.print(flexSmooth[i], 1);
      Serial.print(i == NUM_FINGERS - 1 ? F(" | ") : F(", "));
    }
    if (imuAvailable) {
      Serial.print(F("a=("));
      Serial.print(ax, 2); Serial.print(F(","));
      Serial.print(ay, 2); Serial.print(F(","));
      Serial.print(az, 2); Serial.print(F(") "));
      Serial.print(F("motion=")); Serial.print(motionEvent ? F("1") : F("0"));
      Serial.print(F(" side=")); Serial.print(isSideways ? F("1") : F("0"));
      Serial.print(F(" down=")); Serial.print(isDownward ? F("1") : F("0"));
    }
    Serial.print(F(" | cand="));
    Serial.println(candidate ? candidate : '-');
  }

  // Debounce and print
  handleOutput(candidate);

  delay(20); // ~50 Hz loop
}

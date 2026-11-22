// ESP32-C3 Super Mini. Arduino ESP32 core 3.x.
// MAX30102 heart rate + MPU6050 rep counter -> SSD1306 OLED + ESP-NOW.
//
// ARDUINO IDE SETTINGS
//   Board: "ESP32C3 Dev Module" (or "Nologo ESP32C3 Super Mini")
//   Tools > USB CDC On Boot: Enabled   (otherwise Serial Monitor shows nothing)
//
// WIRING: all three devices share ONE I2C bus (they have different addresses)
//   SDA -> GPIO8   (MPU6050 SDA, MAX30102 SDA, OLED SDA)
//   SCL -> GPIO9   (MPU6050 SCL, MAX30102 SCL, OLED SCL)
//   3V3 and GND to all three.   MPU6050 0x68, MAX30102 0x57, OLED 0x3C
//
// REPS: tracks the gravity direction with the gyro, integrates vertical
// acceleration into vertical speed, and counts a move each time the speed
// clearly changes direction. The speed a move must reach adapts to how fast
// the patient moves.

#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>
#include <math.h>
#include <DFRobot_MAX30102.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ---------- Pins ----------
constexpr int SDA_PIN = 8;
constexpr int SCL_PIN = 9;

constexpr int LED_GREEN = 6;
constexpr int LED_RED   = 7;

// ---------- Exercise heart rate range ----------
constexpr int HR_LOW  = 50;    // below this = out of range (red)
constexpr int HR_HIGH = 150;   // above this = out of range (red)

// ---------- Rep counter settings ----------
constexpr uint32_t SAMPLE_MS           = 10;    // ~100 readings per second
constexpr float    MIN_MOVE_SPEED      = 0.08f; // m/s: the slowest move that can ever count
constexpr float    MOVE_FRACTION       = 0.4f;  // a move must reach this fraction of your typical peak speed
constexpr float    REVERSE_FRACTION    = 0.5f;  // a reversal must reach this fraction of the last move's peak
constexpr float    START_TYPICAL_SPEED = 0.35f; // first guess of your typical peak speed (m/s); learned after that
constexpr float    VELOCITY_TAU_S      = 3.0f;  // speed estimate slowly leaks back to 0 (stops drift)
constexpr float    GRAVITY_TAU_S       = 2.0f;  // how slowly the gravity estimate follows the accelerometer
constexpr float    QUIET_MS2           = 0.6f;  // "still" = acceleration within this of gravity...
constexpr float    QUIET_GYRO          = 0.3f;  // ...and rotation below this (rad/s)...
constexpr uint32_t QUIET_TIME_MS       = 150;   // ...for this long
constexpr uint32_t MIN_MOVE_MS         = 300;   // minimum time between direction changes
constexpr bool     PRINT_MOVES         = true;  // log every move and its peak speed
constexpr bool     PRINT_READINGS      = false; // true: print "accel speed" for the Serial Plotter

// What counts as one rep:
//   COUNT_FULL_CYCLE = true  -> a move in REP_STARTS_UP's direction followed by
//                               a move in the opposite direction = 1 rep
//   COUNT_FULL_CYCLE = false -> every move in REP_STARTS_UP's direction = 1 rep
constexpr bool COUNT_FULL_CYCLE = true;
constexpr bool REP_STARTS_UP    = true;      // false if your rep starts with a downward move

// ---------- Heart rate settings ----------
constexpr uint32_t FINGER_THRESHOLD = 10000; // IR below this = no finger (tune)
constexpr uint32_t HR_SAMPLE_MS     = 35;    // sensor makes a sample every 40 ms (25 Hz)
constexpr float    HR_MIN_AMPLITUDE = 20.0f; // smallest pulse (ADC counts) accepted as a beat
constexpr uint32_t MIN_BEAT_MS      = 300;   // 200 bpm
constexpr uint32_t MAX_BEAT_MS      = 1500;  // 40 bpm
constexpr int      BEAT_HISTORY     = 5;     // intervals averaged (median)
constexpr int      MIN_BEATS        = 3;     // intervals needed before reporting
constexpr bool     PRINT_HR_SIGNAL  = false; // true: print "raw filtered" for the Serial Plotter

// Band-pass filter: keeps only frequencies a heartbeat can have
constexpr float    HR_FS            = 25.0f; // sensor sample rate after averaging (Hz)
constexpr float    HR_HIGHPASS_HZ   = 0.6f;  // removes slow drift, breathing, pressure changes (~36 bpm)
constexpr float    HR_LOWPASS_HZ    = 3.5f;  // removes noise faster than a heartbeat (~210 bpm)

// Motion gating: arm movement swamps the pulse signal, so pause beat detection
// while moving and keep showing the last good value
constexpr float    HR_MOTION_MS2    = 1.5f;  // acceleration change counted as "moving"
constexpr float    HR_MOTION_GYRO   = 1.0f;  // rotation (rad/s) counted as "moving"
constexpr uint32_t HR_MOTION_HOLD_MS = 500;  // keep ignoring beats this long after motion stops
constexpr uint32_t HR_MAX_HOLD_MS   = 10000; // give up on the held value after this long without a good beat

// ---------- Sending / display ----------
constexpr uint32_t SEND_INTERVAL_MS = 1000;  // heartbeat; also sends instantly on a new rep
constexpr uint32_t DISPLAY_MS       = 300;   // fastest OLED redraw (each redraw blocks ~25 ms)
constexpr bool     PRINT_SENDS      = true; // true: log every ESP-NOW send
const char *PATIENT_NAME = "Group 48";

// Receiver's STA MAC address
uint8_t receiverMAC[] = {0x30, 0x76, 0xF5, 0x91, 0x5F, 0x94};

typedef struct {
  char name[16];
  int heartRate;
  int reps;
} patientInfo;

// ---------- OLED ----------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
bool displayReady = false;

void initializeDisplay() {
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("SSD1306 not found");
    return;
  }
  displayReady = true;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.display();
}

void showStatus(const char *line) {
  if (!displayReady) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.print(line);
  display.display();
}

void showReading(const char *name, int heartRate, int reps) {
  if (!displayReady) return;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(name);

  display.setTextSize(3);
  display.setCursor(0, 16);
  display.print(heartRate);
  display.setTextSize(1);
  display.print(" bpm");

  display.setCursor(0, 52);
  display.print("Reps: ");
  display.print(reps);

  display.display();
}

// ---------- ESP-NOW ----------
void onDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  if (PRINT_SENDS || status != ESP_NOW_SEND_SUCCESS) {
    Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Send OK" : "Send FAILED");
  }
}

void setupSending(const uint8_t *mac) {
  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("[FAILED] esp_now_init error");
    return;
  }

  esp_now_register_send_cb(onDataSent);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, mac, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("[FAILED] Could not add peer");
    return;
  }
}

void sendData(const char *name, int heartRate, int reps) {
  patientInfo packet = {};
  strlcpy(packet.name, name, sizeof(packet.name));
  packet.heartRate = heartRate;
  packet.reps = reps;

  if (PRINT_SENDS) {
    Serial.printf("Sending: %s, HR %d, reps %d\n", packet.name, packet.heartRate, packet.reps);
  }

  esp_err_t result = esp_now_send(receiverMAC, (uint8_t *)&packet, sizeof(packet));
  if (result != ESP_OK) {
    Serial.println("esp_now_send error");
  }
}

// =====================================================================
//                              HEART RATE
// =====================================================================
DFRobot_MAX30102 particleSensor;
bool hrSensorReady = false;
uint32_t lastHrSample = 0;

int heartRate = 0;                        // latest reported BPM (0 = none)

uint32_t beatIntervals[BEAT_HISTORY];
int beatCount = 0, beatIdx = 0;
bool haveBeat = false;
uint32_t lastBeatMs = 0;
int rejectStreak = 0;

uint32_t lastAcceptedMs = 0;              // time of the last beat that passed all checks
uint32_t lastMotionMs = 0;                // set by the rep counter whenever the arm moves

// Second-order IIR filter (biquad), Butterworth response
struct Biquad {
  float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
  float z1 = 0, z2 = 0;

  void setup(bool highpass, float fc, float fs) {
    const float w0 = 2.0f * PI * fc / fs;
    const float cw = cosf(w0);
    const float alpha = sinf(w0) / (2.0f * 0.7071f);
    const float a0 = 1.0f + alpha;
    if (highpass) {
      b0 = (1.0f + cw) / 2.0f / a0;
      b1 = -(1.0f + cw) / a0;
    } else {
      b0 = (1.0f - cw) / 2.0f / a0;
      b1 = (1.0f - cw) / a0;
    }
    b2 = b0;
    a1 = -2.0f * cw / a0;
    a2 = (1.0f - alpha) / a0;
  }

  float step(float x) {
    const float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }

  void reset() { z1 = z2 = 0; }
};

Biquad hrHighpass, hrLowpass;

float irBaseline = 0, envelope = 0;
float p0 = 0, p1 = 0, p2 = 0;             // last 3 filtered values -> peak detection
uint32_t prevSampleMs = 0;
int warmup = 0;

void clearBeats() {
  beatCount = 0;
  beatIdx = 0;
  rejectStreak = 0;
}

void resetHeartRate() {
  clearBeats();
  haveBeat = false;
  heartRate = 0;
  irBaseline = 0;
  envelope = 0;
  hrHighpass.reset();
  hrLowpass.reset();
  p0 = p1 = p2 = 0;
  warmup = 0;
}

// Median of stored beat intervals (robust to a single bad beat)
uint32_t medianInterval() {
  uint32_t sorted[BEAT_HISTORY];
  memcpy(sorted, beatIntervals, beatCount * sizeof(uint32_t));
  for (int i = 1; i < beatCount; i++) {      // insertion sort
    uint32_t key = sorted[i];
    int j = i - 1;
    while (j >= 0 && sorted[j] > key) { sorted[j + 1] = sorted[j]; j--; }
    sorted[j + 1] = key;
  }
  if (beatCount % 2 == 1) return sorted[beatCount / 2];
  return (sorted[beatCount / 2 - 1] + sorted[beatCount / 2]) / 2;
}

void updateZoneLeds() {
  const bool valid   = heartRate > 0;
  const bool inRange = heartRate >= HR_LOW && heartRate <= HR_HIGH;
  digitalWrite(LED_GREEN, valid && inRange);
  digitalWrite(LED_RED,   valid && !inRange);
}

// Called once for every detected heartbeat peak (time t in ms).
void handleBeat(uint32_t t) {
  if (haveBeat) {
    const uint32_t dt = t - lastBeatMs;
    if (dt > MAX_BEAT_MS) {
      clearBeats();                          // lost the pulse for a while: start over
    } else {
      bool ok = true;
      if (beatCount >= MIN_BEATS) {          // reject intervals far from the recent median
        const uint32_t med = medianInterval();
        const uint32_t diff = dt > med ? dt - med : med - dt;
        if (diff > med * 0.3f) ok = false;
      }
      if (ok) {
        beatIntervals[beatIdx] = dt;
        beatIdx = (beatIdx + 1) % BEAT_HISTORY;
        if (beatCount < BEAT_HISTORY) beatCount++;
        rejectStreak = 0;
        lastAcceptedMs = t;
        if (beatCount >= MIN_BEATS) {
          const int bpm = (int)(60000UL / medianInterval());
          heartRate = (bpm >= 30 && bpm <= 220) ? bpm : 0;
        }
      } else if (++rejectStreak >= 4) {
        clearBeats();                        // readings keep disagreeing: start over
      }
    }
  }
  haveBeat = true;
  lastBeatMs = t;
}

// Feed one IR sample into the beat detector.
void processIR(float ir, uint32_t now) {
  const uint32_t peakT = prevSampleMs;       // a peak at p1 happened one sample ago
  prevSampleMs = now;

  // Remove the large DC level first so the band-pass starts without a big jump
  if (irBaseline == 0) irBaseline = ir;
  irBaseline += 0.02f * (ir - irBaseline);
  // Each beat pushes blood into the finger and LOWERS reflected IR, so invert
  // the signal to make beats show up as peaks.
  const float ac = irBaseline - ir;
  const float s = hrLowpass.step(hrHighpass.step(ac));   // 0.6-3.5 Hz band-pass
  p0 = p1; p1 = p2; p2 = s;

  if (PRINT_HR_SIGNAL) Serial.printf("%.1f %.1f\n", ac, s);

  if (warmup < 50) { ++warmup; return; }     // ~2 s for the filters to settle

  // Arm is moving: the signal is mostly motion, not pulse. Skip detection,
  // keep the last heart rate, and don't let an interval span the motion.
  if (now - lastMotionMs < HR_MOTION_HOLD_MS) {
    haveBeat = false;
    envelope = 0;
    return;
  }

  envelope = fmaxf(s, envelope * 0.985f);    // recent peak height, decays slowly

  if (p1 > p0 && p1 >= p2 && p1 > HR_MIN_AMPLITUDE && p1 > 0.5f * envelope &&
      (!haveBeat || peakT - lastBeatMs >= MIN_BEAT_MS)) {
    handleBeat(peakT);
  }
}

void updateHeartRate() {
  if (!hrSensorReady || millis() - lastHrSample < HR_SAMPLE_MS) return;

  // getIR() waits for the next sensor sample, normally only a few ms because
  // we call it just before one is due.
  const uint32_t ir = particleSensor.getIR();
  const uint32_t now = millis();
  lastHrSample = now;

  if (ir < FINGER_THRESHOLD) {               // no finger: clear everything
    resetHeartRate();
    return;
  }
  processIR((float)ir, now);

  if (haveBeat && now - lastBeatMs > 3000) { // no beats for 3 s while still: start over
    clearBeats();
    haveBeat = false;
  }
  if (heartRate > 0 && now - lastAcceptedMs > HR_MAX_HOLD_MS) {
    heartRate = 0;                           // held value is too old to trust
    clearBeats();
  }
}

// =====================================================================
//                              REP COUNTER
// =====================================================================
Adafruit_MPU6050 mpu;
float restX, restY, restZ;
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;
float gravityMagnitude;
float gX, gY, gZ;                 // current gravity direction in sensor coordinates
float velocity = 0;               // vertical speed, m/s (+ = up)
float prevVertical = 0;           // previous vertical acceleration (trapezoid integration)
float peakSpeed = 0;              // fastest speed in the current move
float typicalSpeed = START_TYPICAL_SPEED;   // learned peak speed of your moves
int8_t moveDir = 0;               // current move: 1 up, -1 down, 0 none
bool mpuReady = false;
bool quietTiming = false;
uint32_t lastSample = 0;
uint32_t lastMove = 0;
uint32_t quietSince = 0;
uint32_t lastDebug = 0;
uint32_t prevRepMs = 0;

int reps = 0;
bool firstHalfDone = false;   // for full-cycle counting

void addRep() {
  ++reps;
  Serial.printf("REP %d\n", reps);
}

// Called for every detected up/down move. Turns moves into reps.
void registerMove(bool up) {
  if (!COUNT_FULL_CYCLE) {
    if (up == REP_STARTS_UP) addRep();
    return;
  }
  const bool expected = firstHalfDone ? !REP_STARTS_UP : REP_STARTS_UP;
  if (up != expected) return;            // wrong direction: ignore
  if (firstHalfDone) {
    addRep();
    firstHalfDone = false;
  } else {
    firstHalfDone = true;
  }
}

// When move ends, log it and learn how fast this person moves.
void finishMove() {
  if (moveDir == 0) return;
  if (PRINT_MOVES) {
    Serial.printf("   (%s move peaked at %.2f m/s)\n", moveDir > 0 ? "up" : "down", peakSpeed);
  }
  // Limit how much one odd move can change the learned speed
  const float p = fminf(fmaxf(peakSpeed, 0.5f * typicalSpeed), 2.0f * typicalSpeed);
  typicalSpeed += 0.3f * (p - typicalSpeed);
}

// Calibration needs one continuous second of nearly unchanged readings.
// Also measures the gyro's zero offset.
bool calibrate() {
  Serial.println("Keep the sensor still in your normal holding position...");
  float sumX = 0, sumY = 0, sumZ = 0;
  float sumGX = 0, sumGY = 0, sumGZ = 0;
  float previousX = 0, previousY = 0, previousZ = 0;
  int count = 0;
  const uint32_t start = millis();
  while (millis() - start < 15000) {
    sensors_event_t a, g, temperature;
    if (!mpu.getEvent(&a, &g, &temperature)) return false;
    const float x = a.acceleration.x;
    const float y = a.acceleration.y;
    const float z = a.acceleration.z;
    const float magnitude = sqrtf(x*x + y*y + z*z);
    const float rotation = sqrtf(g.gyro.x*g.gyro.x + g.gyro.y*g.gyro.y +
                                 g.gyro.z*g.gyro.z);
    const float change = sqrtf((x-previousX)*(x-previousX) +
                               (y-previousY)*(y-previousY) +
                               (z-previousZ)*(z-previousZ));
    if (fabsf(magnitude - 9.81f) > 1.2f || rotation > 0.35f ||
        (count > 0 && change > 0.5f)) {
      count = 0;
      sumX = sumY = sumZ = 0;
      sumGX = sumGY = sumGZ = 0;
    } else {
      sumX += x;  sumY += y;  sumZ += z;
      sumGX += g.gyro.x;  sumGY += g.gyro.y;  sumGZ += g.gyro.z;
      ++count;
    }
    previousX = x;
    previousY = y;
    previousZ = z;
    if (count >= 100) {
      restX = sumX / count;
      restY = sumY / count;
      restZ = sumZ / count;
      gyroBiasX = sumGX / count;
      gyroBiasY = sumGY / count;
      gyroBiasZ = sumGZ / count;
      gX = restX;  gY = restY;  gZ = restZ;
      return true;
    }
    delay(SAMPLE_MS);
  }
  return false;
}

// One accelerometer step: track gravity, estimate vertical speed, detect moves.
void updateRepCounter(uint32_t now) {
  sensors_event_t a, g, temperature;
  if (!mpu.getEvent(&a, &g, &temperature)) {
    Serial.println("ERROR: MPU6050 read failed. Rep counting stopped; check wiring and reset.");
    mpuReady = false;
    return;
  }

  // Real elapsed time, so any loop delays don't distort the integration
  float dt = prevRepMs ? (now - prevRepMs) * 0.001f : SAMPLE_MS * 0.001f;
  prevRepMs = now;
  if (dt > 0.05f) dt = 0.05f;

  const float ax = a.acceleration.x, ay = a.acceleration.y, az = a.acceleration.z;
  const float wx = g.gyro.x - gyroBiasX;
  const float wy = g.gyro.y - gyroBiasY;
  const float wz = g.gyro.z - gyroBiasZ;

  const float magnitude = sqrtf(ax*ax + ay*ay + az*az);
  const float rotation  = sqrtf(wx*wx + wy*wy + wz*wz);

  // Tell the heart rate code when the arm is moving
  if (fabsf(magnitude - gravityMagnitude) > HR_MOTION_MS2 || rotation > HR_MOTION_GYRO) {
    lastMotionMs = now;
  }

  // Stillness detection
  const bool quiet = fabsf(magnitude - gravityMagnitude) < QUIET_MS2 && rotation < QUIET_GYRO;
  if (quiet) {
    if (!quietTiming) { quietTiming = true; quietSince = now; }
  } else {
    quietTiming = false;
  }
  const bool still = quietTiming && now - quietSince >= QUIET_TIME_MS;

  // Rotate the gravity estimate with the gyro, so tilting the device during a
  // lift doesn't leak gravity into the vertical reading.
  const float cx = wy*gZ - wz*gY;
  const float cy = wz*gX - wx*gZ;
  const float cz = wx*gY - wy*gX;
  gX -= cx*dt;  gY -= cy*dt;  gZ -= cz*dt;

  // Pull it gently toward the accelerometer to cancel gyro drift
  // (strongly when still, because then the accelerometer is pure gravity).
  const float k = still ? 0.1f : dt / GRAVITY_TAU_S;
  gX += k*(ax - gX);  gY += k*(ay - gY);  gZ += k*(az - gZ);
  const float gMag = sqrtf(gX*gX + gY*gY + gZ*gZ);

  // Acceleration along "up", with gravity removed
  const float vertical = (ax*gX + ay*gY + az*gZ) / gMag - gMag;

  if (still) {
    finishMove();           // a pause ends the current move
    velocity     = 0;       // not moving: kill any drift
    prevVertical = 0;
    peakSpeed    = 0;
    moveDir      = 0;       // next move in either direction can register
  } else {
    velocity += 0.5f * (vertical + prevVertical) * dt;
    velocity *= expf(-dt / VELOCITY_TAU_S);
    prevVertical = vertical;
  }

  if (PRINT_READINGS && now - lastDebug >= 20) {
    lastDebug = now;
    Serial.printf("%.2f %.2f\n", vertical, velocity * 10.0f);   // speed x10 to be visible
  }

  // Report a move when the speed clearly heads in a new direction
  const float base  = fmaxf(MIN_MOVE_SPEED, MOVE_FRACTION * typicalSpeed);
  const float speed = fabsf(velocity);
  const int8_t dir  = velocity > 0 ? 1 : -1;
  if (dir == moveDir) {
    peakSpeed = fmaxf(peakSpeed, speed);
  } else {
    const float needed = moveDir == 0 ? base : fmaxf(base, REVERSE_FRACTION * peakSpeed);
    if (speed > needed && now - lastMove >= MIN_MOVE_MS) {
      finishMove();
      moveDir = dir;
      peakSpeed = speed;
      lastMove = now;
      if (PRINT_MOVES) {
        Serial.printf("MOVE %s (needed %.2f m/s)\n", dir > 0 ? "UP" : "DOWN", needed);
      }
      registerMove(dir > 0);
    }
  }
}

// Type 'r' in the Serial Monitor to reset the rep count.
void handleSerial() {
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == 'r' || c == 'R') {
      reps = 0;
      firstHalfDone = false;
      Serial.println("Reps reset to 0");
    }
  }
}

// =====================================================================
//                              SETUP / LOOP
// =====================================================================
uint32_t lastSend = 0;
int lastSentHR = -1;
int lastSentReps = -1;

uint32_t lastDisplay = 0;
int shownHR = -1;
int shownReps = -1;

// Redraw only when something changed, and not too often. each redraw blocks
// the loop for ~25 ms, which would make the rep counter miss motion.
void updateDisplay(uint32_t now) {
  if ((heartRate != shownHR || reps != shownReps) && now - lastDisplay >= DISPLAY_MS) {
    showReading(PATIENT_NAME, heartRate, reps);
    shownHR = heartRate;
    shownReps = reps;
    lastDisplay = now;
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\nHR + rep counter sender (ESP32-C3)");

  Wire.begin(SDA_PIN, SCL_PIN, 400000);

  initializeDisplay();
  setupSending(receiverMAC);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_RED, OUTPUT);

  // MAX30102
  hrHighpass.setup(true,  HR_HIGHPASS_HZ, HR_FS);
  hrLowpass.setup(false, HR_LOWPASS_HZ,  HR_FS);
  hrSensorReady = particleSensor.begin();
  if (hrSensorReady) {
    // 100 Hz / 4 averaging = 25 Hz effective
    particleSensor.sensorConfiguration(50, SAMPLEAVG_4, MODE_MULTILED,
                                       SAMPLERATE_100, PULSEWIDTH_411,
                                       ADCRANGE_16384);
    Serial.println("MAX30102 ready");
  } else {
    Serial.println("ERROR: MAX30102 not found. Check SDA=GPIO8, SCL=GPIO9, power. Heart rate disabled.");
  }

  // MPU6050
  if (!mpu.begin(0x68, &Wire) && !mpu.begin(0x69, &Wire)) {
    Serial.println("ERROR: MPU6050 not found. Check SDA=GPIO8, SCL=GPIO9, power. Rep counting disabled.");
    return;
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  delay(200);

  showStatus("Hold still...\nCalibrating");
  if (!calibrate()) {
    Serial.println("ERROR: Calibration failed. Hold still and press RESET to retry. Rep counting disabled.");
    return;
  }
  gravityMagnitude = sqrtf(restX*restX + restY*restY + restZ*restZ);
  mpuReady = true;
  Serial.println("Ready! Do your reps. Send 'r' to reset the count.");
}

void loop() {
  const uint32_t now = millis();

  if (mpuReady && now - lastSample >= SAMPLE_MS) {
    lastSample = now;
    updateRepCounter(now);
  }

  updateHeartRate();
  updateZoneLeds();
  handleSerial();

  // Send on a new rep, a new HR value, or every SEND_INTERVAL_MS
  if (reps != lastSentReps || heartRate != lastSentHR || now - lastSend >= SEND_INTERVAL_MS) {
    sendData(PATIENT_NAME, heartRate, reps);
    lastSentReps = reps;
    lastSentHR = heartRate;
    lastSend = now;
  }

  updateDisplay(now);

  delay(1);
}

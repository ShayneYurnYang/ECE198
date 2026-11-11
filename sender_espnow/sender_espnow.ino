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
//   (If you want other pins, change SDA_PIN / SCL_PIN: any free GPIO works.)
//
// HEART RATE: the old library call blocked for ~4 s, which would freeze the
// rep counter. This version reads one sample every ~35 ms and finds heartbeats
// itself, so everything runs in loop() with no tasks and no bus conflicts.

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

constexpr int LED_GREEN  = 4;
constexpr int LED_ORANGE = 6;
constexpr int LED_RED    = 7;

//---------- Exercise heartrate range ----------
constexpr int HR_LOW  = 100;   // below this = orange
constexpr int HR_HIGH = 150;   // above this = red

// ---------- Rep counter settings (ported from the working accelerometer sketch) ----------
constexpr uint32_t SAMPLE_MS        = 10;    // ~100 readings per second
constexpr float    TRIGGER_MS2      = 3.0f;  // Lower = more sensitive
constexpr float    QUIET_MS2        = 1.0f;
constexpr float    STILL_CHANGE_MS2 = 0.8f;
constexpr uint32_t COOLDOWN_MS      = 450;
constexpr uint32_t QUIET_TIME_MS    = 200;
constexpr bool     PRINT_READINGS   = false; // true: print X/Y/Z for debugging

// What counts as one rep:
//   COUNT_FULL_CYCLE = true  -> one movement in REP_STARTS_UP's direction followed
//                               by one in the opposite direction = 1 rep
//   COUNT_FULL_CYCLE = false -> every movement in REP_STARTS_UP's direction = 1 rep
constexpr bool COUNT_FULL_CYCLE = true;
constexpr bool REP_STARTS_UP    = true;      // false if your rep starts with a downward move

// ---------- Heart rate settings ----------
constexpr uint32_t FINGER_THRESHOLD = 50000; // IR below this = no finger (tune)
constexpr uint32_t HR_SAMPLE_MS     = 35;    // sensor makes a sample every 40 ms (25 Hz)
constexpr float    HR_MIN_AMPLITUDE = 20.0f; // smallest pulse (ADC counts) accepted as a beat
constexpr uint32_t MIN_BEAT_MS      = 300;   // 200 bpm
constexpr uint32_t MAX_BEAT_MS      = 1500;  // 40 bpm
constexpr int      BEAT_HISTORY     = 5;     // intervals averaged (median)
constexpr int      MIN_BEATS        = 3;     // intervals needed before reporting
constexpr bool     PRINT_HR_SIGNAL  = false; // true: print "ir filtered" for the Serial Plotter

// ---------- Sending ----------
constexpr uint32_t SEND_INTERVAL_MS = 1000;  // heartbeat; also sends instantly on a new rep
const char *PATIENT_NAME = "John";

// Receiver's STA MAC address
uint8_t receiverMAC[] = {0x8C, 0x94, 0xDF, 0x46, 0x52, 0x64};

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
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Send OK" : "Send FAILED");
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

  Serial.println("Sending: " + String(packet.name) + ", HR " + String(packet.heartRate) + ", reps " + String(packet.reps));
  showReading(packet.name, packet.heartRate, packet.reps);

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

float irBaseline = 0, envelope = 0;
float a0 = 0, a1 = 0, a2 = 0;             // last 3 filtered values -> 3-point average
float p0 = 0, p1 = 0, p2 = 0;             // last 3 smoothed values -> peak detection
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
  irBaseline = 0;
  envelope = 0;
  a0 = a1 = a2 = 0;
  p0 = p1 = p2 = 0;
  warmup = 0;
  heartRate = 0;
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
  const bool valid = heartRate > 0;
  digitalWrite(LED_ORANGE, valid && heartRate < HR_LOW);
  digitalWrite(LED_GREEN,  valid && heartRate >= HR_LOW && heartRate <= HR_HIGH);
  digitalWrite(LED_RED,    valid && heartRate > HR_HIGH);
}

// Called once for every detected heartbeat peak (time t in ms).
void handleBeat(uint32_t t) {
  if (haveBeat) {
    const uint32_t dt = t - lastBeatMs;
    if (dt > MAX_BEAT_MS) {
      clearBeats();                          // lost the pulse for a while: start over
      heartRate = 0;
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
        if (beatCount >= MIN_BEATS) {
          const int bpm = (int)(60000UL / medianInterval());
          heartRate = (bpm >= 30 && bpm <= 220) ? bpm : 0;
        }
      } else if (++rejectStreak >= 4) {
        clearBeats();                        // readings keep disagreeing: start over
        heartRate = 0;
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

  if (irBaseline == 0) irBaseline = ir;
  irBaseline += 0.02f * (ir - irBaseline);   // slow moving average = DC level
  // Each beat pushes blood into the finger and LOWERS reflected IR, so invert
  // the signal to make beats show up as peaks.
  const float ac = irBaseline - ir;
  a0 = a1; a1 = a2; a2 = ac;
  const float s = (a0 + a1 + a2) / 3.0f;
  p0 = p1; p1 = p2; p2 = s;
  envelope = fmaxf(s, envelope * 0.985f);    // recent peak height, decays slowly

  if (PRINT_HR_SIGNAL) Serial.printf("%.0f %.1f\n", ir - irBaseline, s);

  if (++warmup < 50) return;                 // ~2 s for the baseline to settle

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

  if (haveBeat && now - lastBeatMs > 3000) { // no beats for 3 s: reading is stale
    clearBeats();
    heartRate = 0;
  }
}

// =====================================================================
//                              REP COUNTER
// =====================================================================
Adafruit_MPU6050 mpu;
float restX, restY, restZ;
float quietX, quietY, quietZ;
float quietSumX, quietSumY, quietSumZ;
uint32_t quietSamples = 0;
float gravityMagnitude;
bool mpuReady = false;
bool armed = false;
bool quietTiming = false;
uint8_t positiveSamples = 0;
uint8_t negativeSamples = 0;
uint32_t lastSample = 0;
uint32_t lastGesture = 0;
uint32_t quietSince = 0;
uint32_t lastDebug = 0;

int reps = 0;
bool firstHalfDone = false;   // for full-cycle counting

void addRep() {
  ++reps;
  Serial.printf("REP %d\n", reps);
}

// Called for every detected flick. Turns up/down flicks into reps.
void registerFlick(bool up) {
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

// Calibration needs one continuous second of nearly unchanged readings.
bool calibrate() {
  Serial.println("Keep the sensor still in your normal holding position...");
  float sumX = 0, sumY = 0, sumZ = 0;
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
    } else {
      sumX += x;
      sumY += y;
      sumZ += z;
      ++count;
    }
    previousX = x;
    previousY = y;
    previousZ = z;
    if (count >= 100) {
      restX = sumX / count;
      restY = sumY / count;
      restZ = sumZ / count;
      return true;
    }
    delay(SAMPLE_MS);
  }
  return false;
}

// One accelerometer step: read, detect a flick, hand it to registerFlick().
void updateRepCounter(uint32_t now) {
  sensors_event_t a, g, temperature;
  if (!mpu.getEvent(&a, &g, &temperature)) {
    Serial.println("ERROR: MPU6050 read failed. Rep counting stopped; check wiring and reset.");
    mpuReady = false;
    return;
  }

  const float dx = a.acceleration.x - restX;
  const float dy = a.acceleration.y - restY;
  const float dz = a.acceleration.z - restZ;
  const float restMagnitude = sqrtf(restX*restX + restY*restY + restZ*restZ);
  // At rest the accelerometer points upward. Project the change onto that
  // direction, so the sensor need not be mounted with a particular axis up.
  const float vertical = (dx*restX + dy*restY + dz*restZ) / restMagnitude;
  const float magnitude = sqrtf(a.acceleration.x*a.acceleration.x +
                                a.acceleration.y*a.acceleration.y +
                                a.acceleration.z*a.acceleration.z);
  const float rotation = sqrtf(g.gyro.x*g.gyro.x + g.gyro.y*g.gyro.y +
                               g.gyro.z*g.gyro.z);
  const bool quiet = fabsf(magnitude - gravityMagnitude) < QUIET_MS2 && rotation < 0.5f;

  if (PRINT_READINGS && now - lastDebug >= 100) {
    lastDebug = now;
    Serial.printf("X:%.2f Y:%.2f Z:%.2f Vertical:%.2f m/s^2\n",
                  a.acceleration.x, a.acceleration.y, a.acceleration.z, vertical);
  }

  if (!armed) {
    // Both a minimum cooldown and a still period are required to rearm.
    // This suppresses the opposite acceleration as the hand stops.
    const float qdx = a.acceleration.x - quietX;
    const float qdy = a.acceleration.y - quietY;
    const float qdz = a.acceleration.z - quietZ;
    const bool stableWindow = !quietTiming ||
        qdx*qdx + qdy*qdy + qdz*qdz < STILL_CHANGE_MS2*STILL_CHANGE_MS2;
    if (quiet && stableWindow) {
      if (!quietTiming) {
        quietTiming = true;
        quietSince = now;
        quietX = a.acceleration.x;
        quietY = a.acceleration.y;
        quietZ = a.acceleration.z;
        quietSumX = quietSumY = quietSumZ = 0;
        quietSamples = 0;
      }
      quietSumX += a.acceleration.x;
      quietSumY += a.acceleration.y;
      quietSumZ += a.acceleration.z;
      ++quietSamples;
      if (now - lastGesture >= COOLDOWN_MS && now - quietSince >= QUIET_TIME_MS) {
        // Refresh the upward direction only after a stable pause.
        restX = quietSumX / quietSamples;
        restY = quietSumY / quietSamples;
        restZ = quietSumZ / quietSamples;
        armed = true;
        positiveSamples = negativeSamples = 0;
      }
    } else {
      quietTiming = false;
    }
    return;
  }

  // Two consecutive samples reject isolated spikes.
  positiveSamples = vertical > TRIGGER_MS2 ? positiveSamples + 1 : 0;
  negativeSamples = vertical < -TRIGGER_MS2 ? negativeSamples + 1 : 0;
  if (positiveSamples >= 2 || negativeSamples >= 2) {
    const bool up = positiveSamples >= 2;
    Serial.println(up ? "FLICK UP" : "FLICK DOWN");
    registerFlick(up);
    lastGesture = now;
    armed = false;
    quietTiming = false;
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

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\nHR + rep counter sender (ESP32-C3)");

  Wire.begin(SDA_PIN, SCL_PIN, 400000);
  
  initializeDisplay();
  setupSending(receiverMAC);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_ORANGE, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  // MAX30102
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

  delay(1);
}

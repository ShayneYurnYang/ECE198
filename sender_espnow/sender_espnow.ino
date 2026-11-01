#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>
#include <DFRobot_MAX30102.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// Screen Variables
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

//display
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

void initializeDisplay(){
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("SSD1306 not found");
    return;
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
}

void showReading(const char *name, int heartRate, int reps) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // Name
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(name);

  // Heart rate (big)
  display.setTextSize(3);
  display.setCursor(0, 16);
  display.print(heartRate);
  display.setTextSize(1);
  display.print(" bpm");

  // Reps
  display.setCursor(0, 52);
  display.print("Reps: ");
  display.print(reps);

  display.display();   // nothing appears until this is called
}


// Receiver's STA MAC address
uint8_t receiverMAC[] = {0x8C, 0x94, 0xDF, 0x46, 0x52, 0x64};

typedef struct {
  char name[16];
  int heartRate;
  int reps;
} patientInfo;

// ---------- MAX30102 ----------
DFRobot_MAX30102 particleSensor;
const uint32_t FINGER_THRESHOLD = 50000;   // IR below this = no finger (tune)

// ---------- HR smoothing ----------
const int NUM_READINGS = 3;    // readings combined per reported HR (each = 100 samples, ~4 s)
const int MIN_READINGS = 2;    // need at least this many before reporting
int hrHistory[NUM_READINGS];
int hrCount = 0, hrIdx = 0;
int invalidStreak = 0;         // consecutive invalid readings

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

// Returns heart rate in BPM from one 100-sample batch, or 0 if invalid
int readHeartRate() {
  int32_t spo2, heartRate;
  int8_t spo2Valid, heartRateValid;

  particleSensor.heartrateAndOxygenSaturation(&spo2, &spo2Valid, &heartRate, &heartRateValid);

  if (!heartRateValid || heartRate < 30 || heartRate > 220) return 0;
  return heartRate;
}

void resetHistory() {
  hrCount = 0;
  hrIdx = 0;
  invalidStreak = 0;
}

void addReading(int hr) {
  hrHistory[hrIdx] = hr;
  hrIdx = (hrIdx + 1) % NUM_READINGS;
  if (hrCount < NUM_READINGS) hrCount++;
}

// Median of stored readings (robust to a single outlier)
int medianHR() {
  int sorted[NUM_READINGS];
  memcpy(sorted, hrHistory, hrCount * sizeof(int));

  for (int i = 1; i < hrCount; i++) {        // insertion sort
    int key = sorted[i], j = i - 1;
    while (j >= 0 && sorted[j] > key) { sorted[j + 1] = sorted[j]; j--; }
    sorted[j + 1] = key;
  }

  if (hrCount % 2 == 1) return sorted[hrCount / 2];
  return (sorted[hrCount / 2 - 1] + sorted[hrCount / 2]) / 2;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  setupSending(receiverMAC);

  // ESP32 default I2C pins: SDA = GPIO21, SCL = GPIO22
  while (!particleSensor.begin()) {
    Serial.println("MAX30102 not found!");
    delay(1000);
  }

  // 100 Hz / 4 averaging = 25 Hz effective (required by the HR algorithm)
  particleSensor.sensorConfiguration(50, SAMPLEAVG_4, MODE_MULTILED,
                                     SAMPLERATE_100, PULSEWIDTH_411,
                                     ADCRANGE_16384);
}

void loop() {
  // No finger: clear history, send 0, wait
  if (particleSensor.getIR() < FINGER_THRESHOLD) {
    resetHistory();
    sendData("John", 0, 10+random(1,11));
    delay(2000);
    return;
  }

  int hr = readHeartRate();              // blocks ~4 s (100 samples)

  if (hr > 0) {
    addReading(hr);
    invalidStreak = 0;
  } else if (++invalidStreak >= NUM_READINGS) {
    resetHistory();                      // too many bad readings: data is stale
  }

  int reportedHR = (hrCount >= MIN_READINGS) ? medianHR() : 0;
  sendData("John", reportedHR, 10+random(1,11));
}
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// Receiver's STA MAC address 
uint8_t receiverMAC[] = {0x8C, 0x94, 0xDF, 0x46, 0x52, 0x64};
const int WIFI_CHANNEL = 1; 

const char PATIENT_NAME[] = "John"; // set per patient (15 characters max)

// Packet sent to the receiver
typedef struct 
{
  char name[16];
  int heartRate;
  int reps;
} patientInfo;

const unsigned long SAMPLE_INTERVAL_MS = 10;  // read the sensor 100 times per second
const unsigned long PRINT_INTERVAL_MS = 100;  // print data 10 times per second
unsigned long lastSample = 0;
unsigned long lastPrint = 0;

const float START_ANGLE = 15.0; // rep starts once the arm passes this angle
const float FULL_ANGLE = 45.0;  // rep counts as full if it reaches this angle (TODO: calibrate per patient)

float accel[3];       // x, y, z acceleration in g
float smooth[3];      // smoothed acceleration (mostly gravity)
float startAccel[3];  // smoothed acceleration at the start position
float angle = 0;      // how far the arm has moved from the start position, in degrees

bool inRep = false;
float peakAngle = 0;
unsigned long repStartTime = 0;
int fullReps = 0;
int partialReps = 0;

int heartRate = 0;    // no heart rate sensor yet, so always 0 

// Callback: confirms whether the last send succeeded
void onDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Send OK" : "Send FAILED");
}

// Sets up ESP-NOW and adds the receiver as a peer
void setupSending(const uint8_t *mac) {
  WiFi.mode(WIFI_STA); // ESP-NOW needs STA mode, but does NOT connect to any network
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE); // same channel as the receiver

  if (esp_now_init() != ESP_OK) {
    Serial.println("[FAILED] esp_now_init error");
    return;
  }

  esp_now_register_send_cb(onDataSent);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, mac, 6);
  peerInfo.channel = WIFI_CHANNEL;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("[FAILED] Could not add peer");
    return;
  }
}

// Packs the name, heart rate and rep count into a packet and sends it to the receiver
void sendData(const char *name, int heartRate, int reps) {
  patientInfo packet = {};
  strlcpy(packet.name, name, sizeof(packet.name));
  packet.heartRate = heartRate;
  packet.reps = reps;

  Serial.println("Sending: " + String(packet.name) + ", HR " + String(packet.heartRate) + ", reps " + String(packet.reps));

  esp_err_t result = esp_now_send(receiverMAC, (uint8_t *)&packet, sizeof(packet));
  if (result != ESP_OK) {
    Serial.println("esp_now_send error");
  }
}

// Reads the accelerometer into accel[]
// Makes fake data for a slow rep arm curl lasting 3 s
void readAccel() {
  //  replace with real accelerometer reading
  float fakeAngle = 30.0 * (1 - cos(2 * PI * millis() / 3000.0)); // moves between 0 and 60 degrees
  accel[0] = sin(radians(fakeAngle));
  accel[1] = 0.0;
  accel[2] = cos(radians(fakeAngle));
}

// Smooths the readings so quick jolts don't count as movement
void smoothAccel() {
  for (int i = 0; i < 3; i++) {
    smooth[i] = smooth[i] + 0.2 * (accel[i] - smooth[i]);
  }
}

// Angle between the current direction of gravity and the start position
float getAngle() {
  float dot = 0, magA = 0, magB = 0;
  for (int i = 0; i < 3; i++) {
    dot += smooth[i] * startAccel[i];
    magA += smooth[i] * smooth[i];
    magB += startAccel[i] * startAccel[i];
  }
  float c = constrain(dot / (sqrt(magA) * sqrt(magB)), -1.0, 1.0);
  return degrees(acos(c));
}

// Watches the angle and counts a rep when the arm goes up and comes back down
void checkForRep() {
  unsigned long now = millis();

  if (!inRep && angle > START_ANGLE) { // arm started moving up
    inRep = true;
    peakAngle = angle;
    repStartTime = now;
  }

  if (inRep) {
    if (angle > peakAngle) peakAngle = angle;

    if (angle < START_ANGLE) { //rep finished
      inRep = false;
      unsigned long repTime = now - repStartTime;
      if (repTime < 400) return; // too quick

      if (peakAngle >= FULL_ANGLE) fullReps++;
      else partialReps++;

      Serial.println("REP," + String(fullReps + partialReps) + "," + String(peakAngle, 1) + "," +
                     String(repTime) + "," + (peakAngle >= FULL_ANGLE ? "full" : "partial"));

      sendData(PATIENT_NAME, heartRate, fullReps); // tell the receiver the new rep count
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  setupSending(receiverMAC);

  //  start the accelerometer here

  // Save the start position (keep the arm still at the start)
  readAccel();
  for (int i = 0; i < 3; i++) {
    smooth[i] = accel[i];
    startAccel[i] = accel[i];
  }

  Serial.println("Collecting data: ");
  Serial.println("DATA,time_ms,x,y,z,angle  |  REP,number,peak_angle,time_ms,type");
  sendData(PATIENT_NAME, heartRate, 0); //  receiver starts from zero
}

void loop() {
  unsigned long now = millis();

  if (now - lastSample >= SAMPLE_INTERVAL_MS) {
    lastSample = now;
    readAccel();
    smoothAccel();
    angle = getAngle();
    checkForRep();
  }

  if (now - lastPrint >= PRINT_INTERVAL_MS) {
    lastPrint = now;
    Serial.println("DATA," + String(now) + "," + String(accel[0], 2) + "," + String(accel[1], 2) + "," +
                   String(accel[2], 2) + "," + String(angle, 1));
  }
}

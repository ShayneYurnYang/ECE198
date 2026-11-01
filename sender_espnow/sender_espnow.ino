#include <WiFi.h>
#include <esp_now.h>

// Receiver's STA MAC address
uint8_t receiverMAC[] = {0x8C, 0x94, 0xDF, 0x46, 0x52, 0x64};

typedef struct {
  char name[16];
  int heartRate;
  int reps;
} patientInfo;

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

  esp_err_t result = esp_now_send(receiverMAC, (uint8_t *)&packet, sizeof(packet));
  if (result != ESP_OK) {
    Serial.println("esp_now_send error");
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  setupSending(receiverMAC);
}

void loop() {
  sendData("John", 72+random(1,11), 10+random(1,11));
  delay(2000);
  sendData("Jill", 72+random(1,11), 10+random(1,11));
  delay(2000);
  sendData("Jayden", 72+random(1,11), 10+random(1,11));
  delay(2000);
  sendData("Audrey", 72+random(1,11), 10+random(1,11));
  delay(2000);
}
#include <WiFi.h>
#include <esp_now.h>

// Receiver's STA MAC address (from the receiver's serial monitor)
uint8_t receiverMAC[] = {0x8C, 0x94, 0xDF, 0x46, 0x52, 0x64};

const unsigned long SEND_INTERVAL_MS = 5000; // send every 5 seconds
unsigned long lastSend = 0;
int counter = 0;

// Callback: confirms whether the last send succeeded
void onDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Send OK" : "Send FAILED");
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  WiFi.mode(WIFI_STA); // ESP-NOW needs STA mode, but does NOT connect to any network

  if (esp_now_init() != ESP_OK) {
    Serial.println("[FAILED] esp_now_init error");
    return;
  }

  esp_now_register_send_cb(onDataSent);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, receiverMAC, 6);
  peerInfo.channel = 0; // use current Wi-Fi channel
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("[FAILED] Could not add peer");
    return;
  }

  Serial.println("Ready. Sending a number every 5 seconds...");
  lastSend = millis() - SEND_INTERVAL_MS; // send the first one immediately
}

void loop() {
  unsigned long now = millis();
  if (now - lastSend >= SEND_INTERVAL_MS) {
    lastSend = now;

    Serial.println("Sending: " + String(counter));
    esp_err_t result = esp_now_send(receiverMAC, (uint8_t*)&counter, sizeof(counter));
    if (result != ESP_OK) {
      Serial.println("esp_now_send error");
    }
    counter++;
  }
}

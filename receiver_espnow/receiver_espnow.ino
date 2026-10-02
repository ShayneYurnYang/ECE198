#include <WiFi.h>
#include <esp_now.h>

#define LED_PIN 2

volatile bool newData = false;
volatile int receivedValue = 0;

// Callback: runs whenever a packet arrives. Keep it short (no delay() here).
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(int)) return;
  memcpy((void*)&receivedValue, data, sizeof(receivedValue));
  newData = true;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH); // LED off (active-low)

  WiFi.mode(WIFI_STA);
  delay(1000);

  // Paste this MAC into the SENDER sketch
  Serial.print("This receiver's MAC address: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("[FAILED] esp_now_init error");
    return;
  }

  esp_now_register_recv_cb(onDataRecv);
  Serial.println("Ready. Waiting for numbers...");
}

void loop() {
  if (newData) {
    newData = false;
    Serial.println("Received: " + String(receivedValue));

    digitalWrite(LED_PIN, LOW);  // LED on
    delay(500);
    digitalWrite(LED_PIN, HIGH); // LED off
  }
}

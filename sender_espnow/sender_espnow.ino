#include <WiFi.h>
#include <esp_now.h>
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

void setup() {
  Serial.begin(115200);
  delay(1000);

  setupSending(receiverMAC);
  initializeDisplay();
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

  //display
  // Must clear the display before putting anything on it
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(5, 0);
  display.display();

}
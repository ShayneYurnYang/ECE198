#include <WiFi.h>
#include <esp_now.h>
#include <WebServer.h>

#define LED_PIN 2
#define DEMO_MODE true   // set to false once a real sender is available

const char* apName     = "FitTracker";
const char* apPassword = "use-a-long-random-password";  // 8+ chars

WebServer server(80);

// Must match the struct in the sender sketch exactly
typedef struct {
  float bpm;
  int reps;
} SensorData;

volatile float bpm = 0;
volatile int reps = 0;
volatile bool newData = false;

unsigned long ledOffAt = 0;
unsigned long lastDemo = 0;

void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(SensorData)) return;
  SensorData d;
  memcpy(&d, data, sizeof(d));
  bpm = d.bpm;
  reps = d.reps;
  newData = true;
}

const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<style>body{font-family:sans-serif;text-align:center;margin-top:40px}
.v{font-size:64px;font-weight:bold}</style></head><body>
<div>Heart rate (BPM)</div><div class="v" id="bpm">--</div>
<div>Reps</div><div class="v" id="reps">0</div>
<script>
setInterval(async()=>{
  const d = await (await fetch('/data')).json();
  document.getElementById('bpm').textContent = d.bpm>0 ? d.bpm : '--';
  document.getElementById('reps').textContent = d.reps;
},500);
</script></body></html>
)rawliteral";

void handleRoot() { server.send_P(200, "text/html", PAGE); }

void handleData() {
  String json = "{\"bpm\":" + String((int)bpm) + ",\"reps\":" + String((int)reps) + "}";
  server.send(200, "application/json", json);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);  // LED off (active-low)

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(apName, apPassword, 1, 0, 2);  // channel 1, max 2 clients

  Serial.print("This receiver's MAC address: ");
  Serial.println(WiFi.macAddress());
  Serial.print("Web server at: http://");
  Serial.println(WiFi.softAPIP());  // 192.168.4.1

  if (esp_now_init() != ESP_OK) {
    Serial.println("[FAILED] esp_now_init error");
    return;
  }
  esp_now_register_recv_cb(onDataRecv);

  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.begin();
  Serial.println("Ready.");
}

void loop() {
  server.handleClient();

#if DEMO_MODE
  if (millis() - lastDemo >= 1000) {
    lastDemo = millis();
    bpm = constrain(bpm + random(-3, 4) + (bpm == 0 ? 70 : 0), 60, 160);
    reps = reps + 1;
    newData = true;
  }
#endif

  if (newData) {
    newData = false;
    Serial.printf("Received: bpm=%.0f reps=%d\n", (float)bpm, (int)reps);
    digitalWrite(LED_PIN, LOW);   // LED on
    ledOffAt = millis() + 100;
  }
  if (ledOffAt && millis() > ledOffAt) {
    digitalWrite(LED_PIN, HIGH);  // LED off
    ledOffAt = 0;
  }
}
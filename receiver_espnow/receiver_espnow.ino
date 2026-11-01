// RepTracker receiver (classic ESP32)
// - Receives {name, heartRate, reps} packets from wearables over ESP-NOW
// - Logs every packet to /log.csv on the ESP32's flash (LittleFS)
// - Hosts its own Wi-Fi network with a live page and a CSV download

#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <esp_now.h>
#include <esp_mac.h>

// ---------- Settings ----------
#define LED_PIN 2            // onboard LED on most classic ESP32 boards (do NOT use GPIO 6-11)
#define LED_ON  HIGH
#define LED_OFF LOW

const char* AP_SSID = "RepTracker";
const char* AP_PASS = "change-me-123";   // 8+ characters; change this
const char* WEB_USER = "admin";               // login for the website
const char* WEB_PASS = "choose-a-password";   // change this
#define AP_CHANNEL 1                      // wearables must use this channel too
#define LOG_FILE "/log.csv"
#define MAX_PATIENTS 8

// ---------- Packet (must match the sender's struct exactly) ----------
typedef struct {
  char name[16];
  int heartRate;
  int reps;
} Packet;

struct Latest {
  char name[16];
  int hr;
  int reps;
  uint32_t ms;
};

Latest latest[MAX_PATIENTS];
int nLatest = 0;

QueueHandle_t rxQueue;
WebServer server(80);

// ---------- Web page ----------
const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1"><title>RepTracker</title>
<style>
body{font-family:Arial,sans-serif;margin:16px}
table{border-collapse:collapse;width:100%}
th{background:#1f3864;color:#fff}
td,th{padding:8px;border:1px solid #bbb;text-align:center}
tr:nth-child(even){background:#eef2f8}
</style></head><body>
<h2>RepTracker</h2>
<table><thead><tr><th>Patient</th><th>HR (bpm)</th><th>Reps</th><th>Last seen</th></tr></thead>
<tbody id="b"></tbody></table>
<p><a href="/data.csv">Download CSV</a> &middot;
<a href="#" onclick="clr();return false">Clear log</a></p>
<script>
async function tick(){
  try{
    const r = await (await fetch('/latest')).json();
    document.getElementById('b').innerHTML = r.map(p =>
      `<tr><td>${p.name}</td><td>${p.hr}</td><td>${p.reps}</td><td>${p.ago}s ago</td></tr>`).join('');
  }catch(e){}
}
async function clr(){ if(confirm('Delete all logged data?')) await fetch('/clear'); }
setInterval(tick,1000); tick();
</script></body></html>
)rawliteral";

// ---------- Helpers ----------
// Returns true if the browser sent the right login; otherwise asks for it
bool requireLogin() {
  if (server.authenticate(WEB_USER, WEB_PASS)) return true;
  server.requestAuthentication(BASIC_AUTH, "RepTracker");
  return false;
}
// Keep names safe for CSV, JSON and HTML
void cleanName(char* s) {
  s[15] = '\0';
  for (char* p = s; *p; p++) {
    if (!(isalnum((unsigned char)*p) || *p == ' ' || *p == '-' || *p == '_')) *p = '_';
  }
}

void ensureLogFile() {
  if (!LittleFS.exists(LOG_FILE)) {
    File f = LittleFS.open(LOG_FILE, FILE_WRITE);
    if (f) {
      f.println("time,patient,hr,reps");
      f.close();
    }
  }
}

// Runs in the Wi-Fi task: only copy the packet into a queue, nothing slow
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(Packet)) return;
  Packet p;
  memcpy(&p, data, sizeof(p));
  xQueueSend(rxQueue, &p, 0);
}

void handlePacket(Packet& p) {
  cleanName(p.name);
  float t = millis() / 1000.0;

  // 1) append to the CSV log
  File f = LittleFS.open(LOG_FILE, FILE_APPEND);
  if (f) {
    f.printf("%.1f,%s,%d,%d\n", t, p.name, p.heartRate, p.reps);
    f.close();
  }

  // 2) update the live "latest reading" for this patient
  int idx = -1;
  for (int i = 0; i < nLatest; i++) {
    if (strcmp(latest[i].name, p.name) == 0) { idx = i; break; }
  }
  if (idx < 0 && nLatest < MAX_PATIENTS) idx = nLatest++;
  if (idx >= 0) {
    strncpy(latest[idx].name, p.name, 16);
    latest[idx].hr = p.heartRate;
    latest[idx].reps = p.reps;
    latest[idx].ms = millis();
  }

  // 3) print a row and blink
  Serial.printf("%8.1f | %-16s | %4d | %4d\n", t, p.name, p.heartRate, p.reps);
  digitalWrite(LED_PIN, LED_ON);
  delay(30);
  digitalWrite(LED_PIN, LED_OFF);
}

// ---------- Setup / loop ----------
void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LED_OFF);

  if (!LittleFS.begin(true)) Serial.println("LittleFS failed to mount");
  ensureLogFile();

  rxQueue = xQueueCreate(16, sizeof(Packet));

  WiFi.mode(WIFI_AP_STA);                    // AP for the website, STA side for ESP-NOW
  WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL);

  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  Serial.printf("Receiver MAC (paste into sender): %02X:%02X:%02X:%02X:%02X:%02X\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  Serial.print("Page at http://");
  Serial.println(WiFi.softAPIP());

  if (esp_now_init() != ESP_OK) {
    Serial.println("[FAILED] esp_now_init error");
    return;
  }
  esp_now_register_recv_cb(onDataRecv);

  server.on("/", []() {
    if (!requireLogin()) return;
    server.send_P(200, "text/html", PAGE);
  });

  server.on("/latest", []() {
    if (!requireLogin()) return;
    String j = "[";
    for (int i = 0; i < nLatest; i++) {
      if (i) j += ",";
      j += "{\"name\":\"" + String(latest[i].name) + "\",\"hr\":" + latest[i].hr +
           ",\"reps\":" + latest[i].reps +
           ",\"ago\":" + (millis() - latest[i].ms) / 1000 + "}";
    }
    j += "]";
    server.send(200, "application/json", j);
  });

  server.on("/data.csv", []() {
    if (!requireLogin()) return;
    File f = LittleFS.open(LOG_FILE, "r");
    if (!f) { server.send(404, "text/plain", "no log"); return; }
    server.sendHeader("Content-Disposition", "attachment; filename=data.csv");
    server.streamFile(f, "text/csv");
    f.close();
  });

  server.on("/clear", []() {
    if (!requireLogin()) return;
    LittleFS.remove(LOG_FILE);
    ensureLogFile();
    nLatest = 0;
    server.send(200, "text/plain", "cleared");
  });

  server.begin();

  Serial.println("  Time   | Patient          |   HR | Reps");
}

void loop() {
  server.handleClient();
  Packet p;
  while (xQueueReceive(rxQueue, &p, 0) == pdTRUE) handlePacket(p);
}
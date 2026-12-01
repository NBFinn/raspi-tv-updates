/*
  Raspi-TV Alarmwache – ESP32-Sensor
  ===================================
  Hört mit einem I2S-Mikrofon (INMP441) auf den Alarm des Omnipod 5 und meldet ihn an Raspi-TV
  (Alarmwache auf dem Pi, Port 8790). Raspi-TV schickt den Alarm an Home Assistant (kritischer Push
  ans iPhone / die Apple Watch) und zeigt ihn auf dem Fernseher und den runden Displays.

  Wichtig: Das ist eine zusätzliche Hilfe. Der Alarm des Geräts selbst bleibt die eigentliche Warnung.

  Verdrahtung INMP441 → ESP32 (DevKit):
    VDD → 3V3      GND → GND      L/R → GND
    SCK → GPIO 26  WS  → GPIO 25  SD  → GPIO 33
  LED (eingebaut) an GPIO 2, Taste BOOT (GPIO 0): 2 s halten = Alarmton anlernen.

  Arduino IDE: Board „ESP32 Dev Module“ (esp32-Boardpaket 2.x oder 3.x). Keine Zusatz-Bibliotheken.

  Ablauf:
    - verbindet sich mit dem WLAN, schickt jede Minute POST /ping an den Pi (Lebenszeichen)
    - erkennt angelernte Töne (Goertzel-Filter, 50-ms-Stücke, 16 kHz):
        Alarm bei <BEEPS> Pieptönen innerhalb <WINDOW> Sekunden oder einem Dauerton ≥ <CONT> Sekunden
    - Alarm → POST /alarm (wiederholt bis der Pi antwortet); nach 2 Minuten Ruhe → POST /clear
    - ist der Pi nicht erreichbar und HA_WEBHOOK gesetzt, geht der Alarm direkt an Home Assistant
    - Webseite http://<ESP-IP>/ : Pegel, angelernte Töne, Anlernen, Testalarm, Alarm beenden
*/
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <driver/i2s.h>
#include <math.h>

// ------------------------------------------------------------------ Einstellungen (anpassen!)
const char* WIFI_SSID  = "DEIN-WLAN";
const char* WIFI_PASS  = "DEIN-WLAN-PASSWORT";
const char* PI_HOST    = "192.168.1.42";        // IP des Raspi-TV
const uint16_t PI_PORT = 8790;
const char* TOKEN      = "TOKEN-AUS-RASPI-TV";   // Raspi-TV: Einstellungen → Home Assistant & Alarmwache → ESP32-Sensor → „X-Token“
// Optional: direkt an Home Assistant, falls der Pi nicht antwortet (leer = aus)
// z. B. "http://192.168.1.50:8123/api/webhook/omnipod_alarm_xyz" – läuft HA auf dem Pi, hilft das nicht.
const char* HA_WEBHOOK = "";
const char* DEVICE_NAME = "Omnipod 5";

int   BEEPS  = 3;      // so viele Pieptöne …
int   WINDOW = 20;     // … innerhalb so vieler Sekunden = Alarm
float CONT   = 4;      // oder Dauerton so viele Sekunden
int   SENS   = 3;      // Empfindlichkeit 1 (wenig) … 5 (viel)
int   TOL    = 30;     // Toleranz in Hz um den angelernten Ton

// ------------------------------------------------------------------ Hardware
#define PIN_SCK 26
#define PIN_WS  25
#define PIN_SD  33
#define PIN_LED 2
#define PIN_BTN 0
#define RATE  16000
#define FRAME 800                        // 50 ms
const float SENS_THR[6] = {0, .62, .5, .4, .3, .22};

WebServer web(80);
Preferences prefs;
float tones[3] = {0, 0, 0};
int   nTones = 0;
int16_t frame[FRAME];
int32_t raw[FRAME];

// Zustand
float level = -99;
float hitHz = 0;
int   onRun[3] = {0, 0, 0};
unsigned long beeps[16];
int   nBeeps = 0;
bool  alarm = false;
bool  alarmSent = false;
String alarmReason = "";
unsigned long alarmAt = 0, lastHit = 0, lastPing = 0, lastSendTry = 0;
String lastResult = "–";

// Anlernen
#define LEARN_KEEP 36
int16_t* learnBuf = nullptr;              // LEARN_KEEP Stücke
float learnEnergy[LEARN_KEEP];
bool  learning = false;
unsigned long learnUntil = 0;
String learnMsg = "";

// ------------------------------------------------------------------ Mikrofon
void micBegin() {
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  cfg.sample_rate = RATE;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;   // Pegel bleibt bei -99 dB? → ONLY_RIGHT probieren
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 6;
  cfg.dma_buf_len = 400;
  i2s_pin_config_t pins = {};
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = PIN_SCK;
  pins.ws_io_num = PIN_WS;
  pins.data_out_num = I2S_PIN_NO_CHANGE;
  pins.data_in_num = PIN_SD;
  i2s_driver_install(I2S_NUM_0, &cfg, 0, nullptr);
  i2s_set_pin(I2S_NUM_0, &pins);
}

bool micRead() {
  size_t got = 0;
  if (i2s_read(I2S_NUM_0, raw, sizeof(raw), &got, pdMS_TO_TICKS(200)) != ESP_OK || got < sizeof(raw)) return false;
  int64_t sum = 0;
  for (int i = 0; i < FRAME; i++) { int32_t v = raw[i] >> 14; sum += v; frame[i] = (int16_t)constrain(v, -32768, 32767); }
  int16_t dc = sum / FRAME;                                   // Gleichanteil weg
  for (int i = 0; i < FRAME; i++) frame[i] -= dc;
  return true;
}

// ------------------------------------------------------------------ Ton-Erkennung (wie auf dem Pi)
float frameEnergy(const int16_t* s) {
  float e = 0;
  for (int i = 0; i < FRAME; i++) e += (float)s[i] * s[i];
  return e;
}

float goertzel(const int16_t* s, float hz, float energy) {
  if (energy <= 0) return 0;
  float k = 2 * cosf(2 * PI * hz / RATE), s1 = 0, s2 = 0;
  for (int i = 0; i < FRAME; i++) { float s0 = s[i] + k * s1 - s2; s2 = s1; s1 = s0; }
  float power = s1 * s1 + s2 * s2 - k * s1 * s2;
  return fminf(1, 2 * power / (FRAME * energy));
}

void startAlarm(const String& why);

void detect(unsigned long t) {
  float e = frameEnergy(frame);
  float rms = sqrtf(e / FRAME);
  level = rms > 0 ? 20 * log10f(rms / 32768) : -99;
  float thr = SENS_THR[constrain(SENS, 1, 5)];
  int hit = -1;
  if (level > -55) {
    for (int i = 0; i < nTones && hit < 0; i++) {
      float r = fmaxf(goertzel(frame, tones[i], e), fmaxf(goertzel(frame, tones[i] - TOL / 2.0, e), goertzel(frame, tones[i] + TOL / 2.0, e)));
      if (r >= thr) hit = i;
    }
  }
  hitHz = hit >= 0 ? tones[hit] : 0;
  if (hit >= 0) lastHit = t;
  int longest = 0;
  for (int i = 0; i < nTones; i++) {
    if (i == hit) onRun[i]++;
    else {
      if (onRun[i] >= 2 && nBeeps < 16) beeps[nBeeps++] = t;   // ≥ 100 ms = ein Piepton
      onRun[i] = 0;
    }
    longest = max(longest, onRun[i]);
  }
  int k = 0;                                                  // alte Pieptöne vergessen
  for (int i = 0; i < nBeeps; i++) if (t - beeps[i] <= (unsigned long)WINDOW * 1000) beeps[k++] = beeps[i];
  nBeeps = k;
  float cont = longest * (float)FRAME / RATE;
  if (nBeeps >= BEEPS) { startAlarm(String(nBeeps) + " Pieptöne"); nBeeps = 0; memset(onRun, 0, sizeof(onRun)); }
  else if (cont >= CONT) { startAlarm("Dauerton " + String((int)cont) + " s"); memset(onRun, 0, sizeof(onRun)); }
}

// ------------------------------------------------------------------ Anlernen
void learnStart(int secs) {
  if (!learnBuf) learnBuf = (int16_t*)malloc(sizeof(int16_t) * FRAME * LEARN_KEEP);
  if (!learnBuf) { learnMsg = "Zu wenig Speicher"; return; }
  for (int i = 0; i < LEARN_KEEP; i++) learnEnergy[i] = -1;
  learning = true;
  learnUntil = millis() + secs * 1000UL;
  learnMsg = "Hört zu – jetzt den Alarm abspielen …";
}

void learnFeed() {                                            // lauteste Stücke behalten
  float e = frameEnergy(frame);
  int lo = 0;
  for (int i = 1; i < LEARN_KEEP; i++) if (learnEnergy[i] < learnEnergy[lo]) lo = i;
  if (e > learnEnergy[lo]) { learnEnergy[lo] = e; memcpy(learnBuf + lo * FRAME, frame, sizeof(frame)); }
}

void learnFinish() {
  learning = false;
  learnMsg = "Wird ausgewertet …";
  float bestS[3] = {0, 0, 0}, bestHz[3] = {0, 0, 0};
  static float score[286];                                    // 300 … 6000 Hz in 20-Hz-Schritten
  for (int b = 0; b < 286; b++) {
    float hz = 300 + b * 20, s = 0;
    for (int i = 0; i < LEARN_KEEP; i++) if (learnEnergy[i] > 0) s += goertzel(learnBuf + i * FRAME, hz, learnEnergy[i]);
    score[b] = s;
    if ((b & 15) == 0) { web.handleClient(); yield(); }
  }
  for (int pick = 0; pick < 3; pick++) {                      // drei stärkste, mind. 150 Hz auseinander
    int best = -1;
    for (int b = 0; b < 286; b++) {
      float hz = 300 + b * 20;
      bool near = false;
      for (int p = 0; p < pick; p++) if (fabsf(hz - bestHz[p]) <= 150) near = true;
      if (!near && (best < 0 || score[b] > score[best])) best = b;
    }
    if (best >= 0) { bestS[pick] = score[best]; bestHz[pick] = 300 + best * 20; }
  }
  if (bestS[0] <= 0 || learnEnergy[0] < 0) { learnMsg = "Nichts gehört – lauter abspielen und nochmal"; return; }
  nTones = 0;
  for (int p = 0; p < 3; p++) if (bestS[p] >= .35 * bestS[0]) tones[nTones++] = bestHz[p];
  prefs.putBytes("tones", tones, sizeof(tones));
  prefs.putInt("n", nTones);
  learnMsg = "Angelernt: ";
  for (int i = 0; i < nTones; i++) learnMsg += String((int)tones[i]) + " Hz ";
  free(learnBuf);
  learnBuf = nullptr;
}

// ------------------------------------------------------------------ Melden
int post(const String& url, const String& body, bool token) {
  if (WiFi.status() != WL_CONNECTED) return -1;
  HTTPClient http;
  http.setConnectTimeout(3000);
  http.setTimeout(5000);
  if (!http.begin(url)) return -1;
  http.addHeader("Content-Type", "application/json");
  if (token) http.addHeader("X-Token", TOKEN);
  int code = http.POST(body);
  http.end();
  return code;
}

String piUrl(const char* path) { return String("http://") + PI_HOST + ":" + PI_PORT + path; }

bool sendAlarm() {
  String body = "{\"source\":\"ESP32\",\"reason\":\"" + alarmReason + "\",\"test\":" +
                (alarmReason.startsWith("Testalarm") ? "true" : "false") + "}";
  int code = post(piUrl("/alarm"), body, true);
  lastResult = "Pi: " + String(code);
  if (code == 200 || code == 409) return true;                // 409 = Alarmwache am Pi ausgeschaltet
  if (strlen(HA_WEBHOOK)) {
    // gleiches Format wie die Meldung vom Pi → dieselbe Home-Assistant-Automation passt
    String b = String("{\"source\":\"ESP32 (Pi nicht erreichbar)\",\"name\":\"") + DEVICE_NAME +
               "\",\"test\":" + (alarmReason.startsWith("Testalarm") ? "true" : "false") + ",\"time\":0}";
    int c2 = post(HA_WEBHOOK, b, false);
    lastResult += " · HA direkt: " + String(c2);
    if (c2 >= 200 && c2 < 300) return true;
  }
  return false;
}

void startAlarm(const String& why) {
  if (alarm) return;
  alarm = true;
  alarmSent = false;
  alarmReason = why;
  alarmAt = millis();
  lastSendTry = 0;
  Serial.println("ALARM: " + why);
}

void stopAlarm(bool tellPi) {
  if (!alarm) return;
  alarm = false;
  if (tellPi) post(piUrl("/clear"), "{}", true);
}

// ------------------------------------------------------------------ Webseite
String json() {
  String t = "[";
  for (int i = 0; i < nTones; i++) t += (i ? "," : "") + String((int)tones[i]);
  t += "]";
  return String("{\"level\":") + String(level, 1) + ",\"hit\":" + String((int)hitHz) + ",\"tones\":" + t +
         ",\"alarm\":" + (alarm ? "true" : "false") + ",\"reason\":\"" + alarmReason + "\",\"sent\":" + (alarmSent ? "true" : "false") +
         ",\"learning\":" + (learning ? "true" : "false") + ",\"learn\":\"" + learnMsg + "\",\"last\":\"" + lastResult +
         "\",\"wifi\":" + String(WiFi.RSSI()) + ",\"ip\":\"" + WiFi.localIP().toString() + "\"}";
}

const char PAGE[] PROGMEM = R"HTML(<!doctype html><html lang="de"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Alarmwache ESP32</title><style>
:root{color-scheme:dark;--bg:#0d0f14;--p:#171a22;--t:#eef0f5;--m:#9aa1b2;--a:#4f8cff;--r:#ff4d5e}
body{margin:0;background:var(--bg);color:var(--t);font:16px system-ui,sans-serif;padding:16px;max-width:520px;margin:auto}
h1{font-size:22px}.c{background:var(--p);border-radius:14px;padding:14px;margin:10px 0}.m{color:var(--m);font-size:14px}
.bar{height:10px;background:#262a36;border-radius:5px;overflow:hidden;margin-top:8px}.bar i{display:block;height:100%;background:var(--a)}
button{font:inherit;border:0;border-radius:10px;padding:10px 14px;margin:4px 4px 0 0;background:#262a36;color:var(--t)}
.al{background:var(--r);color:#fff}</style>
<h1>Alarmwache · ESP32</h1>
<div class="c" id="st">…</div>
<div class="c"><b>Pegel</b> <span id="lv" class="m"></span><div class="bar"><i id="b"></i></div></div>
<div class="c"><b>Angelernte Töne</b><div id="tn" class="m"></div><div id="lm" class="m"></div>
<button onclick="go('learn')">Alarmton anlernen (8 s)</button></div>
<div class="c"><button onclick="go('test')">Testalarm</button><button onclick="go('clear')">Alarm beenden</button>
<div id="ls" class="m"></div></div>
<script>
async function go(c){await fetch('/'+c,{method:'POST'});up()}
async function up(){try{const s=await (await fetch('/status')).json();
st.className='c'+(s.alarm?' al':'');st.textContent=s.alarm?('ALARM: '+s.reason+(s.sent?' · gemeldet':' · wird gemeldet …')):'Wacht · WLAN '+s.wifi+' dBm · '+s.ip;
lv.textContent=s.level.toFixed(0)+' dB'+(s.hit?' · Ton '+s.hit+' Hz erkannt':'');b.style.width=Math.max(0,Math.min(100,(s.level+80)*1.6))+'%';
tn.textContent=s.tones.length?s.tones.join(' Hz, ')+' Hz':'noch keine – bitte anlernen';lm.textContent=s.learn;ls.textContent='Letzte Meldung: '+s.last}catch(e){}}
setInterval(up,500);up()</script>)HTML";

void webBegin() {
  web.on("/", [] { web.send(200, "text/html; charset=utf-8", PAGE); });
  web.on("/status", [] { web.send(200, "application/json", json()); });
  web.on("/learn", HTTP_POST, [] { learnStart(8); web.send(200, "application/json", "{\"ok\":true}"); });
  web.on("/test", HTTP_POST, [] { startAlarm("Testalarm vom ESP32"); web.send(200, "application/json", "{\"ok\":true}"); });
  web.on("/clear", HTTP_POST, [] { stopAlarm(true); web.send(200, "application/json", "{\"ok\":true}"); });
  web.begin();
}

// ------------------------------------------------------------------ Start / Schleife
void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BTN, INPUT_PULLUP);
  prefs.begin("alarmwache", false);
  nTones = constrain(prefs.getInt("n", 0), 0, 3);
  if (nTones) prefs.getBytes("tones", tones, sizeof(tones));
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  micBegin();
  webBegin();
  Serial.println("Alarmwache ESP32 gestartet");
}

void loop() {
  unsigned long t = millis();
  web.handleClient();

  // Taste BOOT 2 s → anlernen
  static unsigned long btnDown = 0;
  if (digitalRead(PIN_BTN) == LOW) { if (!btnDown) btnDown = t; else if (t - btnDown > 2000 && !learning) { learnStart(8); btnDown = t + 600000; } }
  else btnDown = 0;

  if (micRead()) {
    if (learning) { learnFeed(); if (millis() > learnUntil) learnFinish(); }
    else detect(t);
  }

  // Alarm melden (alle 5 s erneut, bis der Pi bestätigt) und nach 2 min Ruhe beenden
  if (alarm && !alarmSent && (lastSendTry == 0 || t - lastSendTry > 5000)) { lastSendTry = t; alarmSent = sendAlarm(); }
  if (alarm && t - alarmAt > 120000 && t - lastHit > 120000) stopAlarm(true);

  // Lebenszeichen
  if (t - lastPing > 60000 || lastPing == 0) {
    lastPing = t;
    int c = post(piUrl("/ping"), "{}", true);
    if (!alarm) lastResult = "Lebenszeichen: " + String(c);
  }

  // LED: an = Alarm, kurz blinken = wacht, schnell = kein WLAN
  bool on = alarm ? true : WiFi.status() != WL_CONNECTED ? (t / 150) % 2 : (t % 3000) < 60;
  digitalWrite(PIN_LED, learning ? (t / 400) % 2 : on);
}

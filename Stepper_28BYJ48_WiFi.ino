/*
 * ============================================================================
 *  28BYJ-48 + ULN2003 + Arduino UNO R4 WiFi  --  WEB CONTROL (WiFi Station)
 *  SMOOTH version: stepping runs on a hardware TIMER INTERRUPT, so the motor
 *  keeps perfectly uniform pulses no matter what the web server is doing.
 * ============================================================================
 *
 *  SETUP:
 *    1) Put your WiFi name + password in WIFI_SSID / WIFI_PASS below.
 *    2) Upload, open Serial Monitor @ 115200 -> it prints the IP to open,
 *       e.g.  ">>> Open http://192.168.1.42/".
 *
 *  WIRING:
 *    IN1->D8   IN2->D9   IN3->D10   IN4->D11
 *    ULN2003 '-'(GND) -> Arduino GND   (REQUIRED common ground)
 *    ULN2003 '+'      -> Arduino 5V
 *    Motor 5-pin plug -> driver white socket
 *    >>> Keep the yellow power jumper on the ULN2003 board. <<<
 *
 *  WHY IT'S SMOOTH:
 *    A periodic FspTimer ISR ticks at TICK_HZ. A software divider (stepTicks)
 *    fires exactly one motor step every N ticks -> evenly spaced pulses,
 *    decoupled from WiFi/HTTP timing. Speed = change the divider, not the loop.
 * ============================================================================
 */

#include <WiFiS3.h>
#include "FspTimer.h"

// ============================ USER SETTINGS =================================
const char* WIFI_SSID = "YOUR_WIFI_NAME";     // <-- your 2.4GHz network
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";      // <-- your password

const uint8_t IN1 = 8, IN2 = 9, IN3 = 10, IN4 = 11;

const long   STEPS_PER_REV   = 4096;   // half-step (use 2048 for full-step)
const float  DEFAULT_RPM     = 12.0;
const float  MAX_RPM         = 15.0;   // 28BYJ-48 practical ceiling
const float  MIN_RPM         = 1.0;
const bool   INVERT_DIRECTION = false; // flip if CW/CCW come out reversed

const bool          AUTO_RELEASE = true;   // de-energize coils after a move
const unsigned long HOLD_MS      = 1200;   // ...this long after finishing

const uint32_t TICK_HZ = 10000;        // timer tick rate (100us). Higher = finer.
// ===========================================================================

WiFiServer server(80);
FspTimer   stepTimer;
bool       timerRunning = false;

// -------- Half-step table (IN1..IN4) --------
const uint8_t HALF_STEP[8][4] = {
  {1,0,0,0},{1,1,0,0},{0,1,0,0},{0,1,1,0},
  {0,0,1,0},{0,0,1,1},{0,0,0,1},{1,0,0,1}
};

// -------- Motion state (shared with the ISR -> volatile) --------
volatile long     currentPos     = 0;
volatile long     targetPos      = 0;
volatile bool     continuous     = false;
volatile int      contDir        = +1;
volatile uint8_t  phaseIndex     = 0;
volatile uint32_t stepTicks      = 1000;   // timer ticks between motor steps
volatile uint32_t tickCount      = 0;
volatile bool     coilsEnergized = false;

float             rpm            = DEFAULT_RPM;
bool              pendingRelease = false;
unsigned long     finishedAt     = 0;

// ---------------------------- Motor primitives -----------------------------
inline void applyPhase(uint8_t i) {
  digitalWrite(IN1, HALF_STEP[i][0]);
  digitalWrite(IN2, HALF_STEP[i][1]);
  digitalWrite(IN3, HALF_STEP[i][2]);
  digitalWrite(IN4, HALF_STEP[i][3]);
  coilsEnergized = true;
}
void releaseCoils() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  coilsEnergized = false;
}
inline void stepMotorOnce(int dir) {
  if (INVERT_DIRECTION) dir = -dir;
  phaseIndex = (uint8_t)((phaseIndex + (dir > 0 ? 1 : 7)) & 0x07);
  applyPhase(phaseIndex);
  currentPos += (dir > 0 ? 1 : -1) * (INVERT_DIRECTION ? -1 : 1);
}

// Convert RPM into a whole number of timer ticks per step (smooth divider).
void setRpm(float v) {
  if (v < MIN_RPM) v = MIN_RPM;
  if (v > MAX_RPM) v = MAX_RPM;
  rpm = v;
  float sps = (rpm * STEPS_PER_REV) / 60.0;   // steps per second
  if (sps < 1.0) sps = 1.0;
  uint32_t t = (uint32_t)lround((double)TICK_HZ / sps);
  if (t < 1) t = 1;
  stepTicks = t;
}

// ------------------------------ TIMER ISR ----------------------------------
// Runs at TICK_HZ. Emits one motor step every stepTicks ticks -> uniform.
void onTick(timer_callback_args_t * /*p_args*/) {
  bool need = false; int dir = 0;
  if (continuous)                     { need = true; dir = contDir; }
  else if (currentPos != targetPos)   { need = true; dir = (targetPos > currentPos) ? +1 : -1; }

  if (!need) { tickCount = 0; return; }
  if (++tickCount < stepTicks) return;
  tickCount = 0;
  stepMotorOnce(dir);
}

bool startStepTimer() {
  uint8_t type;
  int8_t ch = FspTimer::get_available_timer(type);
  if (ch < 0) ch = FspTimer::get_available_timer(type, true);
  if (ch < 0) return false;
  FspTimer::force_use_of_pwm_reserved_timer();
  if (!stepTimer.begin(TIMER_MODE_PERIODIC, type, ch, (float)TICK_HZ, 0.0f, onTick)) return false;
  if (!stepTimer.setup_overflow_irq()) return false;
  if (!stepTimer.open())  return false;
  if (!stepTimer.start()) return false;
  return true;
}

// ---------------------------- Motion commands ------------------------------
// (wrap multi-variable updates so the ISR can't step in the middle)
void cmdRun(int dir)  { pendingRelease = false; contDir = dir; continuous = true; }
void cmdStop()        { pendingRelease = false; noInterrupts(); continuous = false; targetPos = currentPos; interrupts(); releaseCoils(); }
void cmdHold()        { pendingRelease = false; noInterrupts(); continuous = false; targetPos = currentPos; interrupts(); }
void cmdZero()        { noInterrupts(); currentPos = 0; targetPos = 0; interrupts(); }
void moveDegrees(float d) {
  long steps = lround((d / 360.0) * STEPS_PER_REV);
  if (steps == 0) return;
  pendingRelease = false;
  noInterrupts();
  continuous = false;
  targetPos = currentPos + steps;
  interrupts();
}

// Auto-release + software fallback stepping (only steps if the timer failed).
void serviceMotor() {
  if (!timerRunning) {                 // fallback: step in software
    static unsigned long lastUs = 0;
    bool need = false; int dir = 0;
    if (continuous)                   { need = true; dir = contDir; }
    else if (currentPos != targetPos) { need = true; dir = (targetPos > currentPos) ? +1 : -1; }
    if (need) {
      unsigned long now = micros();
      unsigned long interval = stepTicks * (1000000UL / TICK_HZ);
      if (now - lastUs >= interval) { lastUs = now; stepMotorOnce(dir); }
    }
  }

  // Detect the moment motion stops, then release coils after HOLD_MS.
  static bool wasBusy = false;
  bool busy = continuous || (currentPos != targetPos);
  if (wasBusy && !busy) { finishedAt = millis(); pendingRelease = true; }
  wasBusy = busy;
  if (AUTO_RELEASE && pendingRelease && !busy && (millis() - finishedAt >= HOLD_MS)) {
    releaseCoils();
    pendingRelease = false;
  }
}

// ------------------------------ Status -------------------------------------
String modeStr() {
  if (continuous) return contDir > 0 ? "run cw" : "run ccw";
  if (currentPos != targetPos) return "moving";
  return coilsEnergized ? "hold" : "idle";
}
String statusJson() {
  long pos = currentPos;
  float deg = (pos * 360.0) / STEPS_PER_REV;
  String s = "{";
  s += "\"pos\":"    + String(pos)   + ",";
  s += "\"deg\":"    + String(deg, 2) + ",";
  s += "\"rpm\":"    + String(rpm, 1) + ",";
  s += "\"mode\":\"" + modeStr()      + "\"}";
  return s;
}

// ------------------------------ Web page -----------------------------------
const char PAGE_HTML[] =
"<!DOCTYPE html><html><head><meta charset=\"utf-8\">"
"<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
"<title>28BYJ-48 Control</title><style>"
"body{font-family:system-ui,Arial,sans-serif;background:#0f1220;color:#e8eaf0;"
"margin:0;padding:18px;max-width:520px;margin:auto;}"
"h1{font-size:1.15rem;text-align:center;}"
".card{background:#191d31;border-radius:14px;padding:16px;margin:12px 0;}"
"button{font-size:1rem;padding:14px;border:0;border-radius:12px;background:#2a2f4a;"
"color:#fff;cursor:pointer;}button:active{transform:scale(.97);}"
".row{display:flex;gap:10px;}.row>button{flex:1;}"
".stop{background:#c0392b;}.go{background:#2e7d54;}"
"input[type=number]{width:100%;padding:12px;border-radius:10px;border:1px solid #333;"
"background:#10131f;color:#fff;font-size:1rem;box-sizing:border-box;}"
"input[type=range]{width:100%;}"
".stat{font-family:monospace;font-size:.95rem;line-height:1.7;}"
"label{font-size:.85rem;color:#9aa0b5;}</style></head><body>"
"<h1>28BYJ-48 Stepper &mdash; UNO R4 WiFi</h1>"
"<div class=\"card\"><div class=\"row\">"
"<button onclick=\"cmd('runccw')\">&#9664; Run CCW</button>"
"<button class=\"stop\" onclick=\"cmd('stop')\">&#9632; STOP</button>"
"<button onclick=\"cmd('runcw')\">Run CW &#9654;</button></div></div>"
"<div class=\"card\"><label>Move by angle (degrees)</label>"
"<input id=\"ang\" type=\"number\" value=\"90\" step=\"1\">"
"<div class=\"row\" style=\"margin-top:10px;\">"
"<button class=\"go\" onclick=\"mv('ccw')\">&#9664; Go CCW</button>"
"<button class=\"go\" onclick=\"mv('cw')\">Go CW &#9654;</button></div>"
"<div class=\"row\" style=\"margin-top:10px;\">"
"<button onclick=\"jog('ccw',10)\">-10&deg;</button>"
"<button onclick=\"jog('cw',10)\">+10&deg;</button>"
"<button onclick=\"jog('ccw',90)\">-90&deg;</button>"
"<button onclick=\"jog('cw',90)\">+90&deg;</button></div></div>"
"<div class=\"card\"><label>Speed: <span id=\"rv\">12</span> RPM</label>"
"<input id=\"rpm\" type=\"range\" min=\"1\" max=\"15\" value=\"12\" oninput=\"srpm(this.value)\">"
"<div class=\"row\" style=\"margin-top:10px;\">"
"<button onclick=\"cmd('zero')\">Set Zero</button></div></div>"
"<div class=\"card stat\" id=\"stat\">connecting&hellip;</div>"
"<script>"
"function api(q){return fetch('/cmd?'+q).then(r=>r.json()).then(render).catch(()=>{});}"
"function cmd(a){return api('a='+a);}"
"function mv(d){return api('a='+d+'&v='+(+document.getElementById('ang').value||0));}"
"function jog(d,v){return api('a='+d+'&v='+v);}"
"function srpm(v){document.getElementById('rv').textContent=v;return api('a=rpm&v='+v);}"
"function render(s){document.getElementById('stat').innerHTML="
"'position: '+s.deg.toFixed(1)+'&deg;  ('+s.pos+' steps)<br>'+"
"'speed: '+s.rpm.toFixed(1)+' RPM<br>'+'mode: '+s.mode;}"
"function poll(){fetch('/status').then(r=>r.json()).then(render).catch(()=>{});}"
"setInterval(poll,700);poll();"
"</script></body></html>";

// --------------------------- HTTP utilities --------------------------------
String getParam(const String& query, const String& key) {
  int k = query.indexOf(key + "=");
  if (k < 0) return "";
  k += key.length() + 1;
  int amp = query.indexOf('&', k);
  return (amp < 0) ? query.substring(k) : query.substring(k, amp);
}
void sendJson(WiFiClient& c, const String& body) {
  c.println(F("HTTP/1.1 200 OK"));
  c.println(F("Content-Type: application/json"));
  c.println(F("Connection: close"));
  c.print(F("Content-Length: ")); c.println(body.length());
  c.println();
  c.print(body);
}
void sendHtml(WiFiClient& c) {
  c.println(F("HTTP/1.1 200 OK"));
  c.println(F("Content-Type: text/html; charset=utf-8"));
  c.println(F("Connection: close"));
  c.print(F("Content-Length: ")); c.println((unsigned)strlen(PAGE_HTML));
  c.println();
  c.print(PAGE_HTML);
}
void send404(WiFiClient& c) {
  c.println(F("HTTP/1.1 404 Not Found"));
  c.println(F("Connection: close"));
  c.println();
}
void handleCmd(const String& query) {
  String a = getParam(query, "a");
  float  v = getParam(query, "v").toFloat();
  if      (a == "runcw")  cmdRun(+1);
  else if (a == "runccw") cmdRun(-1);
  else if (a == "stop")   cmdStop();
  else if (a == "hold")   cmdHold();
  else if (a == "zero")   cmdZero();
  else if (a == "cw")     moveDegrees(+v);
  else if (a == "ccw")    moveDegrees(-v);
  else if (a == "rev")    moveDegrees(v * 360.0);
  else if (a == "rpm")    setRpm(v);
}

// ------------------------------- WiFi --------------------------------------
bool hasValidIP() {
  IPAddress ip = WiFi.localIP();
  return (WiFi.status() == WL_CONNECTED) && (ip != IPAddress(0, 0, 0, 0));
}
void connectWiFi() {
  if (WiFi.status() == WL_NO_MODULE) {
    Serial.println(F("ERROR: WiFi module not found (update R4 firmware)."));
    while (true) { delay(1000); }
  }
  int attempt = 0;
  while (!hasValidIP()) {
    attempt++;
    Serial.print(F("Connecting to \"")); Serial.print(WIFI_SSID);
    Serial.print(F("\"  (attempt ")); Serial.print(attempt); Serial.println(F(") ..."));
    WiFi.disconnect();
    delay(300);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    unsigned long t0 = millis();
    while (millis() - t0 < 15000) {
      if (hasValidIP()) break;
      delay(100);
    }
    if (!hasValidIP()) {
      Serial.print(F("  no IP yet (status=")); Serial.print(WiFi.status());
      Serial.print(F(", ip=")); Serial.print(WiFi.localIP());
      Serial.println(F("). Retrying...  [check password / 2.4GHz / router DHCP]"));
    }
  }
  Serial.println(F("\nWiFi connected!"));
  Serial.print(F("   SSID : ")); Serial.println(WiFi.SSID());
  Serial.print(F("   RSSI : ")); Serial.print(WiFi.RSSI()); Serial.println(F(" dBm"));
  Serial.print(F(">>> Open  http://")); Serial.print(WiFi.localIP()); Serial.println(F("/  in your browser"));
}

// ------------------------------- Arduino -----------------------------------
void setup() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  releaseCoils();

  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 2000) {}

  setRpm(DEFAULT_RPM);
  timerRunning = startStepTimer();
  Serial.println(timerRunning ? F("Stepping: hardware timer ISR (smooth)")
                              : F("Stepping: software fallback (timer unavailable)"));

  connectWiFi();
  server.begin();
}

void loop() {
  serviceMotor();

  WiFiClient client = server.available();
  if (!client) return;

  // Read the HTTP request. Motion is on the timer ISR, so this never
  // interrupts the motor -- we just service auto-release here.
  String reqLine, cur;
  bool gotFirst = false, done = false;
  unsigned long t0 = millis();
  while (client.connected() && !done && (millis() - t0 < 1500)) {
    serviceMotor();
    while (client.available()) {
      char ch = client.read();
      if (ch == '\r') continue;
      if (ch == '\n') {
        if (!gotFirst) { reqLine = cur; gotFirst = true; }
        if (cur.length() == 0) { done = true; break; }   // blank line => headers end
        cur = "";
      } else {
        cur += ch;
        if (cur.length() > 200) cur = cur.substring(cur.length() - 200);
      }
    }
  }

  // Parse "GET /path?query HTTP/1.1"
  int s1 = reqLine.indexOf(' ');
  int s2 = reqLine.indexOf(' ', s1 + 1);
  String url = (s1 >= 0 && s2 > s1) ? reqLine.substring(s1 + 1, s2) : "/";
  String path = url, query = "";
  int q = url.indexOf('?');
  if (q >= 0) { path = url.substring(0, q); query = url.substring(q + 1); }

  if (path == "/")            sendHtml(client);
  else if (path == "/status") sendJson(client, statusJson());
  else if (path == "/cmd")  { handleCmd(query); sendJson(client, statusJson()); }
  else                        send404(client);

  client.flush();
  client.stop();
}

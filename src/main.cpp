/*
 * ESP32 Rotor Controller for Yaesu G-450CDC (DC Motor) using BTS7960/IBT-2
 * Protocol: Yaesu GS-232(A) over TCP (Telnet) via Wi-Fi
 *
 * Now with Wi-Fi Setup Portal:
 * - On first boot (no credentials) OR if STA connect fails, the ESP32 opens an AP:
 *   SSID:  "Rotor-Setup-XXXX" (XXXX = last 2 bytes of MAC)
 *   PASS:  "rotor1234"
 *   Portal: http://192.168.4.1  (Captive portal via DNS)
 *   Enter SSID/Password → stored in NVS → reboot → connect as STA
 *
 * Features
 * - AZ control with shortest path (0–360 or 0–450 degrees)
 * - Softstart/stop, dead time during direction change
 * - Brake modes: Coast (B0), Active brake (B1), PWM brake (B2, recommended)
 * - Park function (P/Pxxx), configuration storage (NVS)
 * - Calibration via Telnet (M adcMin adcMax), range (L 0 360 | L 0 450)
 * - Configurable ADC filter (F <n> samples), status report (R)
 *
 * Hardware
 * - ESP32 (Arduino Core)
 * - BTS7960/IBT-2 H-Bridge (6–27 V motor power, 3.3 V logic compatible)
 * - Yaesu G-450CDC (DC motor, 4-wire: 2x motor, 2x potentiometer)
 *
 * Pin assignment (default)
 *   RPWM -> GPIO 25 (LEDC channel 0)
 *   LPWM -> GPIO 26 (LEDC channel 1)
 *   R_EN -> GPIO 27
 *   L_EN -> GPIO 14
 *   ADC  -> GPIO 34 (Pot via divider/RC)
 *
 * Power supply
 *   - Motor: 20–24 V DC (fused)
 *   - ESP32: 5 V (USB) — connect GND of ESP32 and BTS7960 (star point)
 *
 * (c) 2025 — Provided without warranty. Use at your own risk.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <esp_wifi.h>
#include <math.h>

#ifndef ARDUINO_ARCH_ESP32
#error "Please select an ESP32 board (Espressif ESP32 Core)."
#endif

// ===== WLAN Defaults (overridden by saved creds) =====
const uint16_t TCP_PORT = 23;
const uint32_t WIFI_CONNECT_TIMEOUT_MS = 20000; // 20 s
const char *AP_PASSWORD = "rotor1234";          // 8+ chars required
const byte DNS_PORT = 53;

// Globals for Wi-Fi
String g_wifi_ssid = "";
String g_wifi_pass = "";
bool g_sta_connected = false;

// TCP server (GS-232)
WiFiServer server(TCP_PORT);
WiFiClient client;

// Setup portal
DNSServer dnsServer;
WebServer web(80);

// Portal control
bool portalActive = false;
uint32_t portalStartMs = 0;

// ===== Board Selection (set via platformio.ini build_flags) =====
// #define BOARD_ESP32_CLASSIC
// #define BOARD_ESP32_C3_DEVKIT
// #define BOARD_ESP32_C3_SUPERMINI

#if defined(BOARD_ESP32_C3_SUPERMINI)
// ESP32-C3 SuperMini
const int PIN_FORCE_PORTAL = 9; // BOOT button
const int PIN_RPWM = 4;
const int PIN_LPWM = 5;
const int PIN_REN = 2;
const int PIN_LEN = 3;
const int PIN_POT = 0; // ADC1_CH0

#elif defined(BOARD_ESP32_C3_DEVKIT)
// ESP32-C3 DevKitM-1 (Espressif)
const int PIN_FORCE_PORTAL = 9;
const int PIN_RPWM = 6;
const int PIN_LPWM = 7;
const int PIN_REN = 4;
const int PIN_LEN = 5;
const int PIN_POT = 1;

#else
// Classic ESP32 DevKit / WROOM
const int PIN_FORCE_PORTAL = 0; // BOOT button
const int PIN_RPWM = 25;
const int PIN_LPWM = 26;
const int PIN_REN = 27;
const int PIN_LEN = 14;
const int PIN_POT = 34;
#endif

// Position ADC
const int ADC_BITS = 12; // 0..4095

// LEDC (PWM)
const int LEDC_CH_R = 0;
const int LEDC_CH_L = 1;
const int LEDC_FREQ = 2000; // 2 kHz
const int LEDC_RES = 10;    // 0..1023

Preferences prefs;

// Defaults (will be written to NVS on first boot)
struct Config
{
  int adcMin = 800;        // Raw value at AZ_MIN
  int adcMax = 3500;       // Raw value at AZ_MAX
  float azMinDeg = 0.0f;   // 0
  float azMaxDeg = 360.0f; // 360 (or 450)
  int parkDeg = 0;         // Park angle
  // Brake config
  int brakeMode = 2;  // 0=Coast, 1=Active, 2=PWM (recommended)
  int brakePwm = 550; // 0..1023 (counter-torque for B2)
  int brakeMs = 250;  // Duration in ms (B1/B2)
  // ADC filter
  int fWin = 10; // Moving-average window (1..64)
} cfg;

// ===== Motion/Control =====
float currentAz = 0.0f;
float targetAz = NAN;
const float AZ_TOL_DEG = 2.5f;

const int PWM_MAX = 900; // 0..1023
const int PWM_MIN = 300; // Minimum PWM against friction/play
const int RAMP_MS = 400; // ms for softstart/stop
const uint32_t DIR_CHANGE_DEADBAND_MS = 300;

enum Direction
{
  STOP = 0,
  CW = 1,
  CCW = 2
};
Direction motState = STOP;
uint32_t lastMotorOff = 0;
int currentPwm = 0;

String rxBuf;

// ======== Wi-Fi Credential Storage ========
void saveWiFiCreds(const String &ssid, const String &pass)
{
  prefs.begin("rotor", false);
  prefs.putString("wifi_ssid", ssid);
  prefs.putString("wifi_pass", pass);
  prefs.end();
}

void loadWiFiCreds()
{
  prefs.begin("rotor", true);
  g_wifi_ssid = prefs.getString("wifi_ssid", "");
  g_wifi_pass = prefs.getString("wifi_pass", "");
  prefs.end();
}

void saveConfig()
{
  prefs.begin("rotor", false);
  prefs.putInt("adcMin", cfg.adcMin);
  prefs.putInt("adcMax", cfg.adcMax);
  prefs.putFloat("azMin", cfg.azMinDeg);
  prefs.putFloat("azMax", cfg.azMaxDeg);
  prefs.putInt("parkDeg", cfg.parkDeg);
  prefs.putInt("brakeMode", cfg.brakeMode);
  prefs.putInt("brakePwm", cfg.brakePwm);
  prefs.putInt("brakeMs", cfg.brakeMs);
  prefs.putInt("fWin", cfg.fWin);
  prefs.end();
}

void loadConfig()
{
  prefs.begin("rotor", true);
  if (prefs.isKey("adcMin"))
  {
    cfg.adcMin = prefs.getInt("adcMin", cfg.adcMin);
    cfg.adcMax = prefs.getInt("adcMax", cfg.adcMax);
    cfg.azMinDeg = prefs.getFloat("azMin", cfg.azMinDeg);
    cfg.azMaxDeg = prefs.getFloat("azMax", cfg.azMaxDeg);
    cfg.parkDeg = prefs.getInt("parkDeg", cfg.parkDeg);
    cfg.brakeMode = prefs.getInt("brakeMode", cfg.brakeMode);
    cfg.brakePwm = prefs.getInt("brakePwm", cfg.brakePwm);
    cfg.brakeMs = prefs.getInt("brakeMs", cfg.brakeMs);
    cfg.fWin = prefs.getInt("fWin", cfg.fWin);
  }
  else
  {
    prefs.end();
    saveConfig();
    return;
  }
  prefs.end();
}

// ======== Wi-Fi Station Connect ========
bool connectWiFiSTA(uint32_t timeoutMs = WIFI_CONNECT_TIMEOUT_MS)
{
  if (g_wifi_ssid.isEmpty())
    return false;
  WiFi.mode(WIFI_STA);
  WiFi.begin(g_wifi_ssid.c_str(), g_wifi_pass.c_str());
  Serial.printf("Connecting to SSID '%s'", g_wifi_ssid.c_str());
  uint32_t t0 = millis();
  wl_status_t st;
  do
  {
    delay(300);
    Serial.print(".");
    st = WiFi.status();
    if (st == WL_CONNECTED)
    {
      Serial.println();
      Serial.print("IP: ");
      Serial.println(WiFi.localIP());
      return true;
    }
  } while (millis() - t0 < timeoutMs);
  Serial.println("\nWi-Fi connection failed.");
  return false;
}

// ======== Wi-Fi Setup Portal (AP + Captive) ========
String apSSID()
{
  uint8_t mac[6];
  WiFi.macAddress(mac);
  char b[32];
  snprintf(b, sizeof(b), "Rotor-Setup-%02X%02X", mac[4], mac[5]);
  return String(b);
}

const char HTML_INDEX[] PROGMEM = R"HTML(
<!doctype html><html><head><meta charset="utf-8">
<meta name=viewport content="width=device-width,initial-scale=1">
<title>Rotor Wi-Fi Setup</title>
<style>
body{font-family:sans-serif;margin:2rem;max-width:640px}
input,button,select{font-size:1rem;padding:.5rem;margin:.25rem 0;width:100%}
.card{border:1px solid #ccc;border-radius:12px;padding:1rem;margin:1rem 0;box-shadow:0 2px 6px #0001}
.btn{background:#0a7; color:#fff; border:none; border-radius:8px}
.btn-warn{background:#b40}
small{color:#444}
</style></head><body>
<h2>ESP32 Rotor – Wi-Fi Setup</h2>
<div class=card>
<form method=POST action="/save">
<label>SSID<br><input name=ssid placeholder="Wi-Fi Name" required></label>
<label>Password<br><input name=pass type=password placeholder="Wi-Fi Password"></label>
<button class=btn type=submit>Save & Reboot</button>
</form>
</div>
<div class=card>
<form method=POST action="/scan"><button class=btn>Scan Networks</button></form>
<ul>
%SCAN%
</ul>
</div>
<div class=card>
<form method=POST action="/reset"><button class="btn btn-warn">Delete stored credentials</button></form>
</div>
<p><small>This configuration is stored in NVS. After restart the ESP32 connects as station and starts the GS-232 server (Port 23).</small></p>
</body></html>
)HTML";

const char HTML_STATUS[] PROGMEM = R"HTML(
<!doctype html><html><head><meta charset="utf-8">
<meta name=viewport content="width=device-width,initial-scale=1">
<title>Rotor Status</title>
<style>
body{font-family:sans-serif;margin:2rem;max-width:640px}
.card{border:1px solid #ccc;border-radius:12px;padding:1rem;margin:1rem 0;box-shadow:0 2px 6px #0001}
h2{margin-top:0}
.value{font-size:2rem;font-weight:bold}
</style>
</head><body>
<h2>ESP32 Rotor – Status</h2>
<div class=card>
Aktuelle Position:<div id=cur class=value>--</div>
Soll-Position:<div id=tgt class=value>--</div>
Drehrichtung:<div id=dir class=value>--</div>
</div>
<script>
async function update(){
  try {
    let r=await fetch('/api/status');
    let j=await r.json();
    document.getElementById('cur').innerText=j.current.toFixed(1)+'°';
    document.getElementById('tgt').innerText=isNaN(j.target)?'--':j.target.toFixed(1)+'°';
    document.getElementById('dir').innerText=j.direction;
  } catch(e){ console.log(e); }
}
setInterval(update,500);
update();
</script>
</body></html>
)HTML";

String makeIndex(const String &scanList)
{
  String page(HTML_INDEX);
  page.replace("%SCAN%", scanList);
  return page;
}

void handleRoot()
{
  String scanHTML = "<li>No scans performed.</li>";
  web.setContentLength(CONTENT_LENGTH_UNKNOWN);
  web.send(200, "text/html", makeIndex(scanHTML));
}

void handleStatusJSON()
{
  String json = "{";
  json += "\"current\":" + String(currentAz, 1);
  if (isnan(targetAz))
    json += ",\"target\":NaN";
  else
    json += ",\"target\":" + String(targetAz, 1);

  String dirStr = "STOP";
  if (motState == CW)
    dirStr = "CW";
  else if (motState == CCW)
    dirStr = "CCW";

  json += ",\"direction\":\"" + dirStr + "\"";
  json += "}";
  web.send(200, "application/json", json);
}

void handleScan()
{
  int n = WiFi.scanNetworks();
  String li;
  for (int i = 0; i < n; i++)
  {
    li += "<li><b>" + WiFi.SSID(i) + "</b> (" + String(WiFi.RSSI(i)) + " dBm)" +
          (WiFi.encryptionType(i) != WIFI_AUTH_OPEN ? " 🔒" : " 🔓") + "</li>";
  }
  if (n <= 0)
    li = "<li>No networks found.</li>";
  web.send(200, "text/html", makeIndex(li));
}

void handleSave()
{
  if (!web.hasArg("ssid"))
  {
    web.send(400, "text/plain", "Bad Request");
    return;
  }
  String ssid = web.arg("ssid");
  String pass = web.arg("pass");
  saveWiFiCreds(ssid, pass);
  web.send(200, "text/html", "<meta charset='utf-8'>Saved. Restarting in 2s…");
  delay(2000);
  ESP.restart();
}

void handleResetCreds()
{
  saveWiFiCreds("", "");
  web.send(200, "text/html", "<meta charset='utf-8'>Credentials deleted. Restarting in 2s…");
  delay(2000);
  ESP.restart();
}

void startPortal()
{
  Serial.println("Starting Wi-Fi Setup Portal…");

  WiFi.persistent(false);
  WiFi.disconnect(true, true);
  delay(200);
  WiFi.setHostname("ESP32-Rotor");
  wifi_country_t country = {"DE", 1, 13, 20, WIFI_COUNTRY_POLICY_AUTO};
  esp_wifi_set_country(&country);
  WiFi.mode(WIFI_AP);
  String ssid = apSSID();
  IPAddress apIP(192, 168, 4, 1);
  WiFi.softAPConfig(apIP, apIP, IPAddress(255, 255, 255, 0));
  WiFi.softAP(ssid.c_str(), AP_PASSWORD, 6, 0, 4);
  delay(200);

  // DNS captive portal
  dnsServer.start(53, "*", apIP);

  // Web routes
  web.on("/", HTTP_GET, handleRoot);
  web.on("/scan", HTTP_POST, handleScan);
  web.on("/save", HTTP_POST, handleSave);
  web.on("/reset", HTTP_POST, handleResetCreds);
  web.onNotFound([]()
                 { web.sendHeader("Location","/"); web.send(302, "text/plain",""); });

  web.begin();
  Serial.printf("AP SSID: %s  PASS: %s  IP: %s\n", ssid.c_str(), AP_PASSWORD, WiFi.softAPIP().toString().c_str());
  Serial.println("Open http://192.168.4.1");

  // Mark portal active and return; main loop will service DNS/Web
  portalActive = true;
  portalStartMs = millis();
}

void servicePortal()
{
  if (!portalActive)
    return;
  dnsServer.processNextRequest();
  web.handleClient();
}

bool validAdcPin(int pin)
{
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  return (pin >= 0 && pin <= 4) || pin == 5 || pin == 6 || pin == 7; // conservative set; main ADC1: 0..4
#else
  return true; // classic ESP32: most pins valid; we use 34
#endif
}

// ===== Helpers =====
int readAdcAvg(int n = -1)
{
  if (n < 1)
    n = cfg.fWin;
  n = constrain(n, 1, 64);
  long s = 0;
  for (int i = 0; i < n; i++)
    s += analogRead(PIN_POT);
  return (int)(s / n);
}

float clampf(float v, float a, float b) { return fminf(fmaxf(v, a), b); }

// ADC → Degrees
float adcToDeg(int adc)
{
  if (cfg.adcMax == cfg.adcMin)
    return cfg.azMinDeg;
  float norm = (float)(adc - cfg.adcMin) / (float)(cfg.adcMax - cfg.adcMin);
  float deg = norm * (cfg.azMaxDeg - cfg.azMinDeg) + cfg.azMinDeg;
  return clampf(deg, cfg.azMinDeg, cfg.azMaxDeg);
}

// Modular distance (shortest path)
float spanDeg() { return (cfg.azMaxDeg - cfg.azMinDeg); }

float cwDistance(float from, float to)
{
  float s = spanDeg();
  float d = fmodf((to - from + s), s);
  if (d < 0)
    d += s;
  return d;
}
float ccwDistance(float from, float to)
{
  float s = spanDeg();
  float d = cwDistance(from, to);
  return (d > 0) ? (s - d) : 0;
}

// PWM
void pwmWrite(int ch, int val) { ledcWrite(ch, constrain(val, 0, (1 << LEDC_RES) - 1)); }

void motorCoast()
{
  pwmWrite(LEDC_CH_R, 0);
  pwmWrite(LEDC_CH_L, 0);
  digitalWrite(PIN_REN, LOW);
  digitalWrite(PIN_LEN, LOW);
  currentPwm = 0;
}

void motorStop()
{
  motorCoast();
  motState = STOP;
  lastMotorOff = millis();
}

void motorSet(Direction dir, int pwm)
{
  pwm = constrain(pwm, 0, PWM_MAX);
  if (dir == CW)
  {
    pwmWrite(LEDC_CH_L, 0);
    digitalWrite(PIN_REN, HIGH);
    digitalWrite(PIN_LEN, HIGH);
    pwmWrite(LEDC_CH_R, pwm);
  }
  else if (dir == CCW)
  {
    pwmWrite(LEDC_CH_R, 0);
    digitalWrite(PIN_REN, HIGH);
    digitalWrite(PIN_LEN, HIGH);
    pwmWrite(LEDC_CH_L, pwm);
  }
  else
  {
    motorStop();
    return;
  }
  currentPwm = pwm;
  motState = dir;
}

void rampTo(Direction dir, int targetPwm, int ms)
{
  int start = currentPwm;
  int steps = max(1, ms / 10);
  for (int i = 1; i <= steps; i++)
  {
    int val = start + (targetPwm - start) * i / steps;
    motorSet(dir, val);
    delay(10);
  }
}

int pwmForError(float errAbs)
{
  if (errAbs < AZ_TOL_DEG)
    return 0;
  float frac = fminf(errAbs / 40.0f, 1.0f); // scaled up to ~40°
  return PWM_MIN + (int)((PWM_MAX - PWM_MIN) * frac);
}

// ==== BRAKES ====
void brakeActive(int ms)
{ // short-circuit braking
  digitalWrite(PIN_REN, HIGH);
  digitalWrite(PIN_LEN, HIGH);
  pwmWrite(LEDC_CH_R, 0);
  pwmWrite(LEDC_CH_L, 0);
  delay(ms);
}

void brakePwm(Direction lastDir, int pwm, int ms)
{ // softer counter pulse
  Direction opp = (lastDir == CW) ? CCW : CW;
  int holdMs = max(0, ms - 2 * 80);
  rampTo(opp, pwm, 80);
  delay(holdMs);
  rampTo(opp, 0, 80);
  motorCoast();
}

void applyBrake(Direction lastDir)
{
  switch (cfg.brakeMode)
  {
  case 1:
    brakeActive(cfg.brakeMs);
    break; // active
  case 2:
    brakePwm(lastDir, cfg.brakePwm, cfg.brakeMs);
    break; // PWM
  default: /*0*/
    motorCoast();
    break; // coast
  }
  motState = STOP;
  lastMotorOff = millis();
}

// Main control loop
void applyMotion()
{
  currentAz = adcToDeg(readAdcAvg());

  if (isnan(targetAz))
  {
    if (motState != STOP)
    {
      rampTo(motState, 0, RAMP_MS);
      applyBrake(motState);
    }
    return;
  }

  float tgt = clampf(targetAz, cfg.azMinDeg, cfg.azMaxDeg);

  float cw = cwDistance(currentAz, tgt);
  float ccw = ccwDistance(currentAz, tgt);

  float err = (cw <= ccw) ? cw : -ccw;
  float aerr = fabs(err);

  if (aerr <= AZ_TOL_DEG)
  {
    rampTo(motState, 0, RAMP_MS);
    applyBrake(motState);
    targetAz = NAN;
    return;
  }

  Direction dir = (err >= 0) ? CW : CCW;

  // Dead time during direction change
  if ((motState != STOP) && (motState != dir))
  {
    rampTo(motState, 0, RAMP_MS);
    applyBrake(motState);
    uint32_t waited = millis() - lastMotorOff;
    if (waited < DIR_CHANGE_DEADBAND_MS)
      delay(DIR_CHANGE_DEADBAND_MS - waited);
  }

  int pwm = pwmForError(aerr);
  if (motState == STOP)
    rampTo(dir, pwm, RAMP_MS);
  else
    motorSet(dir, pwm);
}

// ===== GS-232 / Parser =====
String fmt3(int v)
{
  char b[4];
  snprintf(b, sizeof(b), "%03d", v);
  return String(b);
}
void sendAzEl()
{
  int az = (int)round(currentAz);
  az = constrain(az, (int)cfg.azMinDeg, (int)cfg.azMaxDeg);
  client.print("AZ" + fmt3(az) + " EL000\r");
}

void cmdReport()
{
  char b[224];
  snprintf(b, sizeof(b),
           "CFG adcMin=%d adcMax=%d azMin=%.0f azMax=%.0f park=%d brakeMode=%d brakePwm=%d brakeMs=%d fWin=%d\r",
           cfg.adcMin, cfg.adcMax, cfg.azMinDeg, cfg.azMaxDeg, cfg.parkDeg,
           cfg.brakeMode, cfg.brakePwm, cfg.brakeMs, cfg.fWin);
  client.print(b);
}

void handleLine(String line)
{
  line.trim();
  if (!line.length())
    return;
  String u = line;
  u.toUpperCase();

  // GS-232 core
  if (u == "C")
  {
    sendAzEl();
    return;
  }
  if (u == "S")
  {
    targetAz = NAN;
    rampTo(motState, 0, RAMP_MS);
    applyBrake(motState);
    client.print("OK\r");
    return;
  }
  if (u.startsWith("A") && u.length() >= 4)
  {
    int az = u.substring(1).toInt();
    targetAz = (float)az;
    client.print("OK\r");
    return;
  }
  if (u.startsWith("W"))
  {
    int sp = u.indexOf(' ');
    if (sp > 1)
    {
      int az = u.substring(1, sp).toInt();
      targetAz = (float)az;
      client.print("OK\r");
      return;
    }
  }

  // Park
  if (u == "P")
  {
    targetAz = (float)cfg.parkDeg;
    client.print("OK\r");
    return;
  }
  if (u.startsWith("P") && u.length() >= 2)
  {
    int p = u.substring(1).toInt();
    p = (int)clampf(p, cfg.azMinDeg, cfg.azMaxDeg);
    cfg.parkDeg = p;
    saveConfig();
    targetAz = (float)p;
    client.print("OK\r");
    return;
  }

  // Service: M <adcMin> <adcMax>
  if (u.startsWith("M "))
  {
    int sp = u.indexOf(' ');
    int sp2 = u.indexOf(' ', sp + 1);
    if (sp2 > sp)
    {
      int mn = u.substring(sp + 1, sp2).toInt();
      int mx = u.substring(sp2 + 1).toInt();
      if (mx > mn && mn >= 0)
      {
        cfg.adcMin = mn;
        cfg.adcMax = mx;
        saveConfig();
        client.print("OK\r");
        return;
      }
    }
  }

  // Service: L <azMin> <azMax>
  if (u.startsWith("L "))
  {
    int sp = u.indexOf(' ');
    int sp2 = u.indexOf(' ', sp + 1);
    if (sp2 > sp)
    {
      int mn = u.substring(sp + 1, sp2).toInt();
      int mx = u.substring(sp2 + 1).toInt();
      if (mx > mn && (mx - mn == 360 || (mx - mn) == 450))
      {
        cfg.azMinDeg = (float)mn;
        cfg.azMaxDeg = (float)mx;
        saveConfig();
        client.print("OK\r");
        return;
      }
    }
  }

  // Brakes
  if (u == "B0" || u == "B1" || u == "B2")
  {
    cfg.brakeMode = u.charAt(1) - '0';
    saveConfig();
    client.print("OK\r");
    return;
  }

  if (u.startsWith("BP "))
  {
    int v = u.substring(3).toInt();
    cfg.brakePwm = constrain(v, 0, (1 << LEDC_RES) - 1);
    saveConfig();
    client.print("OK\r");
    return;
  }

  if (u.startsWith("BT "))
  {
    int v = u.substring(3).toInt();
    cfg.brakeMs = max(0, v);
    saveConfig();
    client.print("OK\r");
    return;
  }

  if (u == "B?")
  {
    char b[48];
    snprintf(b, sizeof(b), "B%d BP=%d BT=%d\r", cfg.brakeMode, cfg.brakePwm, cfg.brakeMs);
    client.print(b);
    return;
  }

  // ADC filter
  if (u == "F?")
  {
    char b[24];
    snprintf(b, sizeof(b), "F=%d\r", cfg.fWin);
    client.print(b);
    return;
  }

  if (u.startsWith("F "))
  {
    int n = u.substring(2).toInt();
    n = constrain(n, 1, 64);
    cfg.fWin = n;
    saveConfig();
    client.print("OK\r");
    return;
  }

  if (u == "R")
  {
    cmdReport();
    return;
  }

  client.print("?\r");
}

void handleIO()
{
  if (!client || !client.connected())
    return;
  while (client.available())
  {
    char c = (char)client.read();
    if (c == '\r' || c == '\n')
    {
      if (rxBuf.length())
      {
        handleLine(rxBuf);
        rxBuf = "";
      }
    }
    else if (rxBuf.length() < 96)
      rxBuf += c;
  }
}

// ===== Setup/Loop =====
void setup()
{
  Serial.begin(115200);
  Serial.println("\nESP32 Rotor (BTS7960, GS-232 WiFi) + PWM Brake + ADC Filter + Wi-Fi Portal");

  // Load config & Wi-Fi creds
  loadConfig();
  loadWiFiCreds();

  // Optional: Force portal if BOOT button held at power-up
  pinMode(PIN_FORCE_PORTAL, INPUT_PULLUP);
  if (digitalRead(PIN_FORCE_PORTAL) == LOW)
  {
    Serial.println("Force-Portal: BOOT pressed -> Setup-AP starting");
    startPortal();
  }

  // Pins
  Serial.printf("Pins: RPWM=%d LPWM=%d R_EN=%d L_EN=%d ADC=%d ForcePin=%d\n", PIN_RPWM, PIN_LPWM, PIN_REN, PIN_LEN, PIN_POT, PIN_FORCE_PORTAL);

  pinMode(PIN_REN, OUTPUT);
  pinMode(PIN_LEN, OUTPUT);
  digitalWrite(PIN_REN, LOW);
  digitalWrite(PIN_LEN, LOW);

  // PWM (ESP32 Core v3.x API)
  ledcSetup(LEDC_CH_R, LEDC_FREQ, LEDC_RES);
  ledcAttachPin(PIN_RPWM, LEDC_CH_R);

  ledcSetup(LEDC_CH_L, LEDC_FREQ, LEDC_RES);
  ledcAttachPin(PIN_LPWM, LEDC_CH_L);

  motorStop();

  // ADC
  analogReadResolution(ADC_BITS);
  if (validAdcPin(PIN_POT))
    analogSetPinAttenuation(PIN_POT, ADC_11db); // up to ~3.3V
  else
    Serial.println("WARN: Invalid ADC pin for this board! Please adjust PIN_POT.");

  // Try connect as STA, otherwise open portal
  bool ok = false;
  if (!portalActive)
  {
    ok = connectWiFiSTA();
    if (!ok)
      startPortal();
  }
  server.begin();
  server.setNoDelay(true);
  Serial.printf("TCP-Server Port %u\n", TCP_PORT);

  if (!portalActive)
  {
    web.on("/", HTTP_GET, []()
           { web.send_P(200, "text/html", HTML_STATUS); });
    web.on("/status", HTTP_GET, []()
           { web.send_P(200, "text/html", HTML_STATUS); });
    web.on("/api/status", HTTP_GET, handleStatusJSON);
    web.begin();
  }
}

void loop()
{
  if (!client || !client.connected()) {
    if (client) {
      client.stop();
      motorStop();
    }
    WiFiClient inc = server.available();
    if (inc) {
      client = inc;
      client.setNoDelay(true);
      rxBuf = "";
      client.print("YAESU GS-232 (ESP32+BTS7960) AZ only + PWM Brake\r");
    }
  }

  if (portalActive) {
    servicePortal();        // Setup-Portal
  } else {
    web.handleClient();     // Status-Website
    handleIO();             // Telnet-Protokoll
  }

  applyMotion();
  delay(10);
}

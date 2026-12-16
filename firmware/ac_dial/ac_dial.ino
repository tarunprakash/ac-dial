// AC dial controller: runs on the ESP32 of the Waveshare Bus Servo Driver HAT (A), no laptop needed.
// Port of servo/ac_panel.py (tested on the AC 2026-12-16). SW1 must be on the ESP32 side.
//
//  - Mode dial (servo 1): six modes, one dial turn = 240 servo degrees, clicks 40 deg apart, every
//    move aims 3 deg past the click in the direction of travel (bracket flex). Multi-turn: angle
//    limits written 0/0 in RAM only; the unwrapped angle is tracked here and kept in flash.
//  - Temperature dial (servo 2): levels 1 (coldest, servo 265) to 10 (warmest, servo 80).
//  - Wi-Fi: first boot (or no known network) opens a hotspot "AC-Dial-Setup"; join it from a
//    phone and pick your network there. Then the page is at http://acdial.local
//  - Alexa: Sinric Pro, once secrets.h exists (see secrets.example.h).
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <WiFiManager.h>
#include "types.h"
#include "servo_bus.h"
#include "page.h"
#include "seed.h"

#if __has_include("secrets.h")
#include "secrets.h"
#define USE_SINRIC 1
#include <SinricPro.h>
#include "ac_device.h"
#else
#define USE_SINRIC 0
#endif

// ---------------- dial geometry (from the tests) ----------------
const uint8_t MODE_ID = 1, TEMP_ID = 2;
const int NMODES = 6;
const char *MODES[NMODES] = {"low cool", "warm", "exhaust", "off", "vent", "high cool"};  // clockwise
const double LAYOUT[NMODES] = {0, 40, 80, 120, 160, 200};
const int OFF_MODE = 3;
const double LOW_COOL = 118.0, TURN = 240.0, OVERSHOOT = 3.0, DRIFT_MAX = 1800.0;
const int MODE_TORQUE = 400, MODE_SPEED = 600;
const double TEMP_COLD = 265.0, TEMP_WARM = 80.0;   // 80 is the warm end (confirmed with Alexa colder/warmer 2026-12-16)
const int LEVELS = 10, TEMP_TORQUE = 300, TEMP_SPEED = 600;

Preferences prefs;
WebServer server(80);

// ---------------- mode servo tracking ----------------
double internalDeg = NAN, offsetDeg = 0;   // dial angle = internal + offset
int lastOnMode = 0;                         // what "power on" goes back to

double unwrapDeg(double rawDeg, double nearDeg) { return rawDeg + 360.0 * round((nearDeg - rawDeg) / 360.0); }
double dialDeg() { return internalDeg + offsetDeg; }

int modeAt(double dial) {
  double rel = fmod(fmod(dial - LOW_COOL, TURN) + TURN, TURN);
  for (int i = 0; i < NMODES; i++)
    if (fabs(rel - LAYOUT[i]) <= 12 || fabs(rel - LAYOUT[i] - TURN) <= 12) return i;
  return -1;
}

double modeTarget(int m, double dial, double internal) {
  double base = LOW_COOL + LAYOUT[m];
  double k0 = round((dial - base) / TURN);
  double best = NAN, bestD = 1e9, bestDrift = 1e9;
  for (int pass = 0; pass < 2 && isnan(best); pass++)
    for (int k = -1; k <= 1; k++) {
      double c = base + TURN * (k0 + k);
      double drift = fabs(internal + (c - dial));
      if (pass == 0 && drift > DRIFT_MAX) continue;
      double d = round(fabs(c - dial) * 10) / 10;
      if (d < bestD || (d == bestD && drift < bestDrift)) { best = c; bestD = d; bestDrift = drift; }
    }
  return best;
}

// Flash only when something changed (refreshCache runs this every 1.5 s).
double savedInternal = NAN, savedOffset = NAN; int savedLastOn = -1;
void saveMode() {
  if (isnan(savedInternal) || fabs(internalDeg - savedInternal) > 0.5) { prefs.putDouble("internal", internalDeg); savedInternal = internalDeg; }
  if (offsetDeg != savedOffset) { prefs.putDouble("offset", offsetDeg); savedOffset = offsetDeg; }
  if (lastOnMode != savedLastOn) { prefs.putInt("lastOn", lastOnMode); savedLastOn = lastOnMode; }
}

bool rawModeDeg(double &raw) {
  uint16_t v;
  if (!sts::read16(MODE_ID, sts::ADDR_PRESENT_POS, v)) return false;
  int steps = (v & 0x8000) ? -(v & 0x7FFF) : v;
  raw = (((steps % sts::STEPS) + sts::STEPS) % sts::STEPS) * sts::DEG_PER_STEP;
  return true;
}

// Work out the multi-turn position; re-arm multi-turn after the servo lost power.
bool syncMode() {
  double raw; uint16_t maxLim;
  if (!rawModeDeg(raw) || !sts::read16(MODE_ID, sts::ADDR_MAX_ANGLE, maxLim)) return false;
  if (maxLim == 0 && !isnan(internalDeg)) {
    internalDeg = unwrapDeg(raw, internalDeg);
  } else {
    double dial = isnan(internalDeg) ? raw : unwrapDeg(raw + offsetDeg, dialDeg());
    internalDeg = raw;
    offsetDeg = dial - raw;
    sts::write16(MODE_ID, sts::ADDR_MIN_ANGLE, 0);   // RAM only: the servo's EEPROM lock stays on
    sts::write16(MODE_ID, sts::ADDR_MAX_ANGLE, 0);
    Serial.printf("mode servo frame (re)started: reading %.1f, dial %.1f\n", raw, dial);
  }
  saveMode();
  return true;
}

// Wait for a move to finish or stall, then let go. Returns peak load %.
float waitMove(uint8_t id, double expectS);

Result goMode(int m) {
  if (!syncMode()) return {false, "The mode servo is not answering."};
  double target = modeTarget(m, dialDeg(), internalDeg);
  double delta = target - dialDeg();
  double aim = delta + (delta > 0 ? OVERSHOOT : delta < 0 ? -OVERSHOOT : 0);
  double start = internalDeg, targetInternal = start + aim;
  long steps = lround(targetInternal / sts::DEG_PER_STEP);
  if (!sts::startMove(MODE_ID, steps, MODE_TORQUE, MODE_SPEED)) return {false, "The mode servo is not answering."};
  float peak = waitMove(MODE_ID, fabs(aim) / sts::DEG_PER_STEP / MODE_SPEED);
  double raw;
  if (rawModeDeg(raw)) internalDeg = unwrapDeg(raw, targetInternal);
  if (m != OFF_MODE) lastOnMode = m;
  saveMode();
  int landed = modeAt(dialDeg());
  char buf[160];
  if (landed == m) snprintf(buf, sizeof buf, "Mode is %s. (effort %.1f%%)", MODES[m], peak);
  else snprintf(buf, sizeof buf, "Aimed for %s but the dial stopped %s. Effort %.1f%%.", MODES[m],
                landed < 0 ? "between clicks" : (String("on ") + MODES[landed]).c_str(), peak);
  return {landed == m, buf};
}

double tempAngle(double level) { return TEMP_COLD + (TEMP_WARM - TEMP_COLD) * (level - 1) / (LEVELS - 1); }
double tempLevel(double angle) { return 1 + (angle - TEMP_COLD) / (TEMP_WARM - TEMP_COLD) * (LEVELS - 1); }

Result goTemp(double level) {
  level = constrain(level, 1.0, (double)LEVELS);
  long target = constrain(lround(tempAngle(level) / sts::DEG_PER_STEP), 0L, (long)sts::STEPS - 1);
  sts::Status s;
  if (!sts::status(TEMP_ID, s)) return {false, "The temperature servo is not answering."};
  if (!sts::startMove(TEMP_ID, target, TEMP_TORQUE, TEMP_SPEED)) return {false, "The temperature servo is not answering."};
  float peak = waitMove(TEMP_ID, fabs(target - s.pos) / (double)TEMP_SPEED);
  sts::status(TEMP_ID, s);
  double off = (s.pos - target) * sts::DEG_PER_STEP;
  char buf[140];
  if (fabs(off) <= 4) snprintf(buf, sizeof buf, "Temperature at level %.1f. (effort %.1f%%)", level, peak);
  else snprintf(buf, sizeof buf, "Aimed for level %.1f but it stopped %.1f deg short. Effort %.1f%%.", level, fabs(off), peak);
  return {fabs(off) <= 4, buf};
}

// ---------------- commands: queued by the page / Alexa, run from loop() ----------------
Cmd pending = {NONE, 0, 0, 0, false};
int seqCounter = 0, doneSeq = 0;
bool lastOk = true; String lastText = "";
bool moving = false;

// cached readings for the page (never touch the bus from a web handler)
bool modeOk = false, tempOk = false; double tempDegCache = 0;

int queue(CmdType t, int mode, double level, bool fromAlexa) {
  pending = {t, mode, level, ++seqCounter, fromAlexa};
  return seqCounter;
}

#if USE_SINRIC
ACDial &acDevice = SinricPro[DEVICE_ID];
#ifdef HEATER_ID
#include <SinricProSwitch.h>
SinricProSwitch &heaterDevice = SinricPro[HEATER_ID];   // "Heater": on = Warm, off = Off
#endif
void reportToAlexa(bool fromAlexa);
#endif

void runPending() {
  if (pending.type == NONE) return;
  Cmd c = pending; pending.type = NONE;
  moving = true;
  Result r;
  if (c.type == MODE) r = goMode(c.mode);
  else if (c.type == TEMP) r = goTemp(c.level);
  else {  // the user says the dial is on c.mode right now: re-align, nothing moves
    if (syncMode()) {
      offsetDeg += modeTarget(c.mode, dialDeg(), internalDeg) - dialDeg();
      saveMode();
      r = {true, String("Got it: the dial is on ") + MODES[c.mode] + ". Nothing moved."};
    } else r = {false, "The mode servo is not answering."};
  }
  moving = false;
  lastOk = r.ok; lastText = r.text; doneSeq = c.seq;
  Serial.println(r.text);
#if USE_SINRIC
  reportToAlexa(c.fromAlexa);
#endif
}

void refreshCache() {
  modeOk = syncMode();
  sts::Status s;
  tempOk = sts::status(TEMP_ID, s);
  if (tempOk) tempDegCache = s.pos * sts::DEG_PER_STEP;
}

void serviceNetwork();

float waitMove(uint8_t id, double expectS) {
  uint32_t t0 = millis(), stillSince = 0;
  float peak = 0;
  while (millis() - t0 < (2 + expectS * 1.6) * 1000) {
    sts::Status s;
    if (sts::status(id, s)) {
      peak = max(peak, fabsf(s.load));
      if (s.speed == 0 && millis() - t0 > 500) {
        if (!stillSince) stillSince = millis();
        if (millis() - stillSince > 400) break;
      } else stillSince = 0;
    }
    serviceNetwork();   // keep the page and Alexa answered during a move
    delay(30);
  }
  sts::release(id);
  delay(150);
  return peak;
}

// ---------------- web page ----------------
String stateJson() {
  String j = "{";
  if (modeOk) {
    double d = dialDeg(); int m = modeAt(d);
    j += "\"mode\":{\"deg\":" + String(d, 1) + ",\"name\":" + (m < 0 ? String("null") : "\"" + String(MODES[m]) + "\"") +
         ",\"clock\":" + String((d - LOW_COOL) * 1.5 + 180, 1) + "},";
  } else j += "\"mode\":null,";
  if (tempOk) j += "\"temp\":{\"deg\":" + String(tempDegCache, 1) + ",\"level\":" + String(constrain(tempLevel(tempDegCache), 1.0, (double)LEVELS), 1) + "},";
  else j += "\"temp\":null,";
  j += "\"busy\":" + String(moving || pending.type != NONE ? "true" : "false");
  j += ",\"done\":" + String(doneSeq);
  j += ",\"ip\":\"" + WiFi.localIP().toString() + "\"";
  String t = lastText; t.replace("\"", "'");
  j += ",\"last\":{\"ok\":" + String(lastOk ? "true" : "false") + ",\"text\":\"" + t + "\"}}";
  return j;
}

int modeIndex(String name) {
  name.toLowerCase(); name.trim(); name.replace("_", " ");
  if (name == "hot" || name == "heat") return 1;   // other words for warm (the "Hot" Alexa mode)
  for (int i = 0; i < NMODES; i++) if (name == MODES[i]) return i;
  return -1;
}

void sendQueued(int seq) { server.send(200, "application/json", "{\"seq\":" + String(seq) + "}"); }

void setupWeb() {
  server.on("/", HTTP_GET, [] { server.send_P(200, "text/html; charset=utf-8", PAGE); });
  server.on("/state", HTTP_GET, [] { server.sendHeader("Cache-Control", "no-store"); server.send(200, "application/json", stateJson()); });
  server.on("/mode", HTTP_POST, [] {
    int m = modeIndex(server.arg("name"));
    if (m < 0) return server.send(400, "application/json", "{\"error\":\"unknown mode\"}");
    sendQueued(queue(MODE, m, 0, false));
  });
  server.on("/calibrate", HTTP_POST, [] {
    int m = modeIndex(server.arg("name"));
    if (m < 0) return server.send(400, "application/json", "{\"error\":\"unknown mode\"}");
    sendQueued(queue(CALIBRATE, m, 0, false));
  });
  server.on("/temp", HTTP_POST, [] {
    if (!server.hasArg("level")) return server.send(400, "application/json", "{\"error\":\"no level\"}");
    sendQueued(queue(TEMP, 0, server.arg("level").toFloat(), false));
  });
  server.begin();
}

// ---------------- Alexa (Sinric Pro) ----------------
#if USE_SINRIC
// Mode names as typed in the Sinric Pro device template (see secrets.example.h)
const char *ALEXA_MODES[NMODES] = {"Low Cool", "Warm", "Exhaust", "Off", "Vent", "High Cool"};

bool onPowerState(const String &, bool &state) {
  queue(MODE, state ? lastOnMode : OFF_MODE, 0, true);
  return true;
}
bool onSetMode(const String &, const String &, String &mode) {
  int m = modeIndex(mode);
  if (m < 0) return false;
  queue(MODE, m, 0, true);
  return true;
}
bool onRangeValue(const String &, const String &, int &value) {
  value = constrain(value, 1, LEVELS);
  queue(TEMP, 0, value, true);
  return true;
}
bool onAdjustRangeValue(const String &, const String &, int &delta) {
  int now = lround(constrain(tempLevel(tempDegCache), 1.0, (double)LEVELS));
  int value = constrain(now + delta, 1, LEVELS);
  queue(TEMP, 0, value, true);
  delta = value;   // Sinric expects the resulting absolute value back
  return true;
}

#ifdef HEATER_ID
const int WARM_MODE = 1;
bool onHeaterPower(const String &, bool &state) {
  if (state) queue(MODE, WARM_MODE, 0, true);
  else if (modeAt(dialDeg()) == WARM_MODE) queue(MODE, OFF_MODE, 0, true);   // only stops the heat, never the cooling
  return true;
}
#endif

// After a move: tell Alexa where the dials are. A command that came from Alexa already updated
// the device it was sent to, so then only the Heater (whose state follows the mode) is refreshed.
void reportToAlexa(bool fromAlexa) {
  int m = modeAt(dialDeg());
#ifdef HEATER_ID
  if (m >= 0) heaterDevice.sendPowerStateEvent(m == WARM_MODE);
#endif
  if (fromAlexa) return;
  if (m >= 0) {
    acDevice.sendPowerStateEvent(m != OFF_MODE);
    acDevice.sendModeEvent(MODE_INSTANCE, ALEXA_MODES[m], "PHYSICAL_INTERACTION");
  }
  if (tempOk) acDevice.sendRangeValueEvent(RANGE_INSTANCE, (int)lround(constrain(tempLevel(tempDegCache), 1.0, (double)LEVELS)));
}

void setupSinric() {
#ifdef HEATER_ID
  heaterDevice.onPowerState(onHeaterPower);
#endif
  acDevice.onPowerState(onPowerState);
  acDevice.onSetMode(MODE_INSTANCE, onSetMode);
  acDevice.onRangeValue(RANGE_INSTANCE, onRangeValue);
  acDevice.onAdjustRangeValue(RANGE_INSTANCE, onAdjustRangeValue);
  SinricPro.onConnected([] { Serial.println("Sinric Pro connected"); });
  SinricPro.onDisconnected([] { Serial.println("Sinric Pro disconnected"); });
  SinricPro.begin(APP_KEY, APP_SECRET);
}
#endif

void serviceNetwork() {
  server.handleClient();
#if USE_SINRIC
  SinricPro.handle();
#endif
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nAC dial controller starting");
  sts::begin();
  prefs.begin("acdial", false);
  if (prefs.isKey("internal")) {
    internalDeg = prefs.getDouble("internal");
    offsetDeg = prefs.getDouble("offset");
    lastOnMode = prefs.getInt("lastOn", 0);
  } else {   // first boot: carry over where the laptop page left the dial
    internalDeg = SEED_INTERNAL;
    offsetDeg = SEED_OFFSET;
    Serial.printf("first boot: seeded dial angle %.1f\n", internalDeg + offsetDeg);
  }
  refreshCache();
  Serial.printf("mode servo %s, temp servo %s\n", modeOk ? "ok" : "NOT answering", tempOk ? "ok" : "NOT answering");

  WiFi.setHostname("acdial");
  WiFiManager wm;
  wm.setConfigPortalTimeout(300);          // no one set it up in 5 minutes: restart and try again
  if (!wm.autoConnect("AC-Dial-Setup")) ESP.restart();
  WiFi.setSleep(false);                    // Wi-Fi power saving made replies take up to 3 s
  Serial.print("Wi-Fi connected: http://"); Serial.println(WiFi.localIP());
  if (MDNS.begin("acdial")) { MDNS.addService("http", "tcp", 80); Serial.println("also http://acdial.local"); }
  setupWeb();
#if USE_SINRIC
  setupSinric();
#endif
}

uint32_t lastRefresh = 0;

void loop() {
  serviceNetwork();
  runPending();
  if (millis() - lastRefresh > 1500) { refreshCache(); lastRefresh = millis(); }
  delay(2);
}

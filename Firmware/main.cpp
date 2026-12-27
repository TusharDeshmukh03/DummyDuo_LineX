//Team DummyDuo
//main.cpp
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <stdarg.h>
#if __has_include("esp_arduino_version.h")
  #include "esp_arduino_version.h"
#endif
#ifndef ESP_ARDUINO_VERSION_MAJOR
  #define ESP_ARDUINO_VERSION_MAJOR 2
#endif
#include "webpage.h"
#include "nav.h"

static const char* AP_SSID = "DummyDuo";
static const char* AP_PASS = "00011111";

// pins
#define PIN_MUX_S0 25
#define PIN_MUX_S1 33
#define PIN_MUX_S2 26
#define PIN_MUX_S3 27
#define PIN_MUX_DIN 32
#define PIN_PWMA 17
#define PIN_AIN1 19
#define PIN_AIN2 18
#define PIN_PWMB 23
#define PIN_BIN1 21
#define PIN_BIN2 22
#define PIN_SUCTION 5
#define PIN_LED_HB 12
#define PIN_LED_R 13
#define PIN_LED_L 14
#define PIN_SW1 34
#define PIN_SW2 35
#define PIN_ENC_LA 16
#define PIN_ENC_LB 4
#define PIN_ENC_RA 39
#define PIN_ENC_RB 36

#define PWM_HZ 20000
#define PWM_BITS 10
#define PWM_MAX 1023
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_ATTACH(pin, ch) ledcAttach(pin, PWM_HZ, PWM_BITS)
  #define PWM_WRITE(pin, ch, d) ledcWrite(pin, d)
#else
  #define PWM_ATTACH(pin, ch) do { ledcSetup(ch, PWM_HZ, PWM_BITS); ledcAttachPin(pin, ch); } while (0)
  #define PWM_WRITE(pin, ch, d) ledcWrite(ch, d)
#endif

enum State : uint8_t { ST_IDLE, ST_CAL, ST_RUN, ST_TEST };
enum CompPhase : uint8_t { CP_OFF, CP_WAIT, CP_CAL, CP_SELECT, CP_READY, CP_RUN };
struct Param { const char* key; const char* grp; const char* label; char t; void* p; float mn; float mx; };

//parameters
NavCfg cfg;
Nav nav(cfg);
float thrFrac = 0.5f, wheelMm = 30, cpr = 800, trackMm = 100;
float launchMm = 0, launchPct = 100, launchRampMm = 100;
int32_t turnMask = 0x0180, turnNeed = 1;              // used by auto-cal re-centring
int32_t thrDef = 2000, muxUs = 10, muxRev = 1, lineClr = 0, loopUs = 2000, adcN = 1;
int32_t encInvL = 0, encInvR = 1, invL = 1, invR = 0;
int32_t swLow = 1, ledInv = 0, hbMs = 500, ledMs = 100;
int32_t sucDuty = 400, sucAuto = 0, sucSpin = 1000;
int32_t autoBoot = 1, bootWait = 3000, calMs = 5000, calSpin = 1, calSpd = 300, calSweep = 250;
int32_t maxRunS = 180, stallMs = 600, dbgMs = 0;

#define P_F(k, g, l, v, mn, mx) { k, g, l, 'f', &v, mn, mx }
#define P_I(k, g, l, v, mn, mx) { k, g, l, 'i', &v, mn, mx }
#define P_X(k, g, l, v)         { k, g, l, 'x', &v, 0, 65535 }
Param PARAMS[] = {
  P_F("spd", "Speed", "Base speed", cfg.spd, 0, 1023),
  P_F("minSpd", "Speed", "Lowest curve speed", cfg.minSpd, 0, 1023),
  P_F("curveSlow", "Speed", "Curve slow-down 0..1", cfg.curveSlow, 0, 0.8f),
  P_F("hintSpd", "Speed", "Speed cap when wing sees a branch", cfg.hintSpd, 0, 1023),
  P_F("advSpd", "Speed", "Speed through corner/junction", cfg.advSpd, 0, 1023),
  P_F("turnSpd", "Speed", "Pivot speed", cfg.turnSpd, 0, 1023),
  P_F("turnSlow", "Speed", "Pivot speed near new line", cfg.turnSlow, 0, 1023),
  P_F("kp", "PID", "Kp", cfg.kp, 0, 1000),
  P_F("ki", "PID", "Ki", cfg.ki, 0, 100),
  P_F("kd", "PID", "Kd", cfg.kd, 0, 3000),
  P_F("errMax", "PID", "Error clamp (sensor pitches)", cfg.errMax, 1, 7.5f),
  P_I("pidRev", "PID", "Max reverse PWM", cfg.pidRev, 0, 1023),
  P_I("policy", "Route", "0=straight 1=right 2=left first", cfg.policy, 0, 2),
  P_I("tie", "Route", "Equal choice: 0=right 1=left", cfg.tie, 0, 1),
  P_I("takeBack", "Route", "Also take merging branches", cfg.takeBack, 0, 1),
  P_I("afterDead", "Route", "After U-turn take next branch", cfg.afterDead, 0, 1),
  P_F("swapMm", "Route", "Mirror L/R every N mm (0=off)", cfg.swapMm, 0, 100000),
  P_F("forkMm", "Route", "Diamond memory mm (0=off)", cfg.forkMm, 0, 3000),
  P_F("vMm", "Route", "Hold leg after sharp V mm", cfg.vMm, 0, 300),
  P_F("advMm", "Junction", "Trigger to junction turn mm", cfg.advMm, 0, 200),
  P_F("hintMm", "Junction", "Corner direction memory mm", cfg.hintMm, 5, 300),
  P_F("rearmMm", "Junction", "Re-arm distance mm", cfg.rearmMm, 0, 100),
  P_F("lostMm", "Junction", "Gap distance before search mm", cfg.lostMm, 3, 200),
  P_F("startIgn", "Junction", "Ignore junctions first mm", cfg.startIgn, 0, 500),
  P_I("legNeed", "Junction", "Wing sensors needed per side", cfg.legNeed, 1, 3),
  P_I("advHold", "Junction", "Hold heading by encoders", cfg.advHold, 0, 1),
  P_F("encKp", "Junction", "Heading hold gain", cfg.encKp, 0, 50),
  P_I("finCnt", "Finish", "Black if sensors on >=", cfg.finCnt, 8, 16),
  P_F("finLen", "Finish", "Black distance to confirm mm", cfg.finLen, 10, 300),
  P_F("finExtra", "Finish", "Extra mm into box", cfg.finExtra, 0, 200),
  P_F("minTurnDeg", "Turn", "Min rotation before capture", cfg.minTurnDeg, 5, 90),
  P_F("giveUpDeg", "Turn", "Give up turn after deg", cfg.maxTurnDeg, 90, 500),
  P_F("sweepDeg", "Turn", "U-turn: sweep one way up to deg", cfg.sweepDeg, 180, 500),
  P_I("recBrakeMs", "Turn", "Brake before U-turn ms", cfg.recBrakeMs, 0, 300),
  P_F("capX", "Turn", "Capture window (pitches)", cfg.capX, 0.5f, 4),
  P_I("settleMs", "Turn", "Brake before turn ms", cfg.settleMs, 0, 200),
  P_I("turnTmo", "Turn", "Turn timeout ms", cfg.turnTmo, 200, 8000),
  P_I("uDir", "Turn", "Search dir 0=left 1=right", cfg.uDir, 0, 1),
  P_F("recBackMm", "Safety", "Recovery back-up mm", cfg.recBackMm, 0, 200),
  P_I("recTmo", "Safety", "Recovery timeout ms", cfg.recTmo, 1000, 20000),
  P_I("maxRunS", "Safety", "Max run time s (0=off)", maxRunS, 0, 900),
  P_I("stallMs", "Safety", "Stall stop ms (0=off)", stallMs, 0, 3000),
  P_I("dbgMs", "Safety", "Run telemetry period ms (0=off)", dbgMs, 0, 2000),
  P_X("mLeft", "Masks", "Left wing", cfg.mLeft),
  P_X("mFrontC", "Masks", "Front centre", cfg.mFrontC),
  P_X("mRight", "Masks", "Right wing", cfg.mRight),
  P_X("turnMask", "Masks", "Cal re-centre sensors", turnMask),
  P_I("turnNeed", "Masks", "Cal re-centre count", turnNeed, 1, 8),
  P_F("thrFrac", "Sensors", "Threshold fraction", thrFrac, 0.1f, 0.9f),
  P_I("thrDef", "Sensors", "Fixed threshold (no cal)", thrDef, 0, 4095),
  P_I("muxUs", "Sensors", "MUX settle us", muxUs, 0, 200),
  P_I("muxRev", "Sensors", "MUX ch15 = left", muxRev, 0, 1),
  P_I("lineClr", "Sensors", "0=black line 1=white line", lineClr, 0, 1),
  P_I("loopUs", "Sensors", "Control period us", loopUs, 1000, 10000),
  P_I("adcN", "Sensors", "ADC samples", adcN, 1, 4),
  P_F("wheelMm", "Robot", "Wheel diameter mm", wheelMm, 5, 100),
  P_F("cpr", "Robot", "Encoder counts per rev", cpr, 10, 20000),
  P_F("trackMm", "Robot", "Effective wheel track mm", trackMm, 40, 250),
  P_I("invL", "Robot", "Invert left motor", invL, 0, 1),
  P_I("invR", "Robot", "Invert right motor", invR, 0, 1),
  P_I("encInvL", "Robot", "Invert left encoder", encInvL, 0, 1),
  P_I("encInvR", "Robot", "Invert right encoder", encInvR, 0, 1),
  P_F("launchMm", "Robot", "Soft launch mm (0=off)", launchMm, 0, 2000),
  P_F("launchPct", "Robot", "Soft launch %", launchPct, 10, 100),
  P_F("launchRampMm", "Robot", "Launch ramp mm", launchRampMm, 0, 1000),
  P_I("swLow", "IO", "Switch active-LOW", swLow, 0, 1),
  P_I("ledInv", "IO", "LEDs active-LOW", ledInv, 0, 1),
  P_I("hbMs", "IO", "Heartbeat ms", hbMs, 100, 5000),
  P_I("ledMs", "IO", "Turn LED pulse ms", ledMs, 20, 1000),
  P_I("sucDuty", "Suction", "PWM 0-1023", sucDuty, 0, 1023),
  P_I("sucAuto", "Suction", "Auto on at start", sucAuto, 0, 1),
  P_I("sucSpin", "Suction", "Spin-up ms", sucSpin, 0, 5000),
  P_I("autoBoot", "Competition", "Auto sequence at power-up", autoBoot, 0, 1),
  P_I("bootWait", "Competition", "Wait before auto-cal ms", bootWait, 0, 20000),
  P_I("calMs", "Competition", "Auto-cal ms", calMs, 1000, 30000),
  P_I("calSpin", "Competition", "Auto-cal sweeps itself", calSpin, 0, 1),
  P_I("calSpd", "Competition", "Auto-cal sweep speed", calSpd, 0, 1023),
  P_I("calSweep", "Competition", "Auto-cal sweep step ms", calSweep, 50, 2000),
};
const int NP = sizeof(PARAMS) / sizeof(PARAMS[0]);
float PDEF[sizeof(PARAMS) / sizeof(PARAMS[0])];

//  globals
Preferences prefs;
WebServer server(80);
SemaphoreHandle_t logMtx;
volatile State state = ST_IDLE;
const char* stName[] = { "IDLE", "CALIBRATING", "RUNNING", "TEST" };
volatile bool stopReq = false, abortFlag = false, reqStart = false;
volatile bool reqCal = false, calDoneReq = false, reqMtest = false;
#define LOG_N 200
#define LOG_W 128
char logBuf[LOG_N][LOG_W];
volatile uint32_t logSeq = 0;
uint16_t rawv[16]; float dark[16];
volatile uint16_t curMask = 0;
uint16_t calMin[16], calMax[16];
bool calValid = false, calActive = false;
volatile int32_t encL = 0, encR = 0;
volatile uint8_t encLs = 0, encRs = 0;
static const int8_t QT[16] = { 0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0 };
volatile int tL = 0, tR = 0;
char lastDec[96] = "-";
uint32_t loopNext = 0, overruns = 0;
uint32_t hbT = 0, ledOffL = 0, ledOffR = 0, fbT = 0, compT = 0;
bool hbOn = false, fbOn = false;
volatile bool finishLed = false, ledFast = false, evSw1 = false, evSw2 = false;
volatile uint8_t compPhase = CP_OFF;
int sucNow = 0;

//  logging 
void blog(const char* fmt, ...) {
  char tmp[LOG_W - 14];
  va_list ap; va_start(ap, fmt); vsnprintf(tmp, sizeof tmp, fmt, ap); va_end(ap);
  // never stall the control loop: drop the line if the web task holds the buffer
  if (!xSemaphoreTake(logMtx, state == ST_RUN ? 0 : pdMS_TO_TICKS(3))) return;
  uint32_t t = millis();
  snprintf(logBuf[logSeq % LOG_N], LOG_W, "%lu.%03lu %s", (unsigned long)(t / 1000), (unsigned long)(t % 1000), tmp);
  logSeq = logSeq + 1;
  xSemaphoreGive(logMtx);
}
const char* mstr(uint16_t m, char* b) { for (int i = 0; i < 16; i++) b[i] = ((m >> i) & 1) ? '#' : '.'; b[16] = 0; return b; }

// parameters: format / parse / persist 
float pget(const Param& p) { return p.t == 'f' ? *(float*)p.p : (float)*(int32_t*)p.p; }
void pset(Param& p, const char* s) {
  float v = (p.t == 'x') ? (float)strtol(s, NULL, 0) : (float)atof(s);
  if (v < p.mn) v = p.mn;
  if (v > p.mx) v = p.mx;
  if (p.t == 'f') *(float*)p.p = v; else *(int32_t*)p.p = (int32_t)lroundf(v);
}
void fmtParam(const Param& p, char* b, size_t n) {
  if (p.t == 'f') snprintf(b, n, "%g", *(float*)p.p);
  else if (p.t == 'x') snprintf(b, n, "0x%04X", (unsigned)*(int32_t*)p.p);
  else snprintf(b, n, "%ld", (long)*(int32_t*)p.p);
}
int findParam(const char* k) { for (int i = 0; i < NP; i++) if (!strcasecmp(PARAMS[i].key, k)) return i; return -1; }
void saveParams() {
  prefs.begin("maze", false);
  for (int i = 0; i < NP; i++) {
    if (PARAMS[i].t == 'f') prefs.putFloat(PARAMS[i].key, *(float*)PARAMS[i].p);
    else prefs.putInt(PARAMS[i].key, *(int32_t*)PARAMS[i].p);
  }
  prefs.end();
}
void loadParams() {
  prefs.begin("maze", false);
  for (int i = 0; i < NP; i++) {
    if (PARAMS[i].t == 'f') *(float*)PARAMS[i].p = prefs.getFloat(PARAMS[i].key, *(float*)PARAMS[i].p);
    else *(int32_t*)PARAMS[i].p = prefs.getInt(PARAMS[i].key, *(int32_t*)PARAMS[i].p);
  }
  prefs.end();
}
void saveCal() {
  prefs.begin("maze", false);
  prefs.putBytes("calMin", calMin, sizeof calMin);
  prefs.putBytes("calMax", calMax, sizeof calMax);
  prefs.putBool("calOK", calValid);
  prefs.end();
}
void loadCal() {
  prefs.begin("maze", false);
  calValid = prefs.getBool("calOK", false);
  if (calValid) { prefs.getBytes("calMin", calMin, sizeof calMin); prefs.getBytes("calMax", calMax, sizeof calMax); }
  prefs.end();
}

//  hardware 
void ledSet(int pin, bool on) { digitalWrite(pin, (on ^ (ledInv != 0)) ? HIGH : LOW); }
void pulseLeft()  { ledSet(PIN_LED_L, true); ledOffL = millis() + ledMs; if (!ledOffL) ledOffL = 1; }
void pulseRight() { ledSet(PIN_LED_R, true); ledOffR = millis() + ledMs; if (!ledOffR) ledOffR = 1; }
void finishLedOff() { finishLed = false; ledSet(PIN_LED_L, false); ledSet(PIN_LED_R, false); }

void motor(bool left, int v) {
  int in1 = left ? PIN_AIN1 : PIN_BIN1, in2 = left ? PIN_AIN2 : PIN_BIN2;
  int pin = left ? PIN_PWMA : PIN_PWMB, ch = left ? 0 : 1;
  (void)pin; (void)ch;
  if (left ? invL : invR) v = -v;
  v = constrain(v, -PWM_MAX, PWM_MAX);
  if (v > 0) { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else if (v < 0) { digitalWrite(in1, LOW); digitalWrite(in2, HIGH); }
  else { digitalWrite(in1, LOW); digitalWrite(in2, LOW); }
  PWM_WRITE(pin, ch, abs(v));
}
void setMotors(int l, int r) { tL = l; tR = r; motor(true, l); motor(false, r); }
void motorsBrake() {
  digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, HIGH); PWM_WRITE(PIN_PWMA, 0, PWM_MAX);
  digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, HIGH); PWM_WRITE(PIN_PWMB, 1, PWM_MAX);
  tL = tR = 0;
}
void suctionSet(int d) { sucNow = constrain(d, 0, PWM_MAX); PWM_WRITE(PIN_SUCTION, 2, sucNow); }

void IRAM_ATTR isrL() { uint8_t s = (digitalRead(PIN_ENC_LA) << 1) | digitalRead(PIN_ENC_LB); encL += QT[(encLs << 2) | s]; encLs = s; }
void IRAM_ATTR isrR() { uint8_t s = (digitalRead(PIN_ENC_RA) << 1) | digitalRead(PIN_ENC_RB); encR += QT[(encRs << 2) | s]; encRs = s; }
long encSL() { return encInvL ? -(long)encL : (long)encL; }
long encSR() { return encInvR ? -(long)encR : (long)encR; }
float mmPerCount() { return 3.14159265f * wheelMm / cpr; }
float encoderMm() { return 0.5f * (encSL() + encSR()) * mmPerCount(); }

// LEDs, switches, stop 
struct Btn {
  bool raw = false, stable = false; uint32_t t = 0;
  bool pressed(bool now_, uint32_t now) {
    if (now_ != raw) { raw = now_; t = now; }
    if (now - t >= 20 && stable != raw) { stable = raw; return stable; }
    return false;
  }
} b1, b2;

void pollSystem() {
  uint32_t now = millis();
  if (finishLed) {
    ledSet(PIN_LED_HB, true);
    if (now - fbT >= 80) { fbT = now; fbOn = !fbOn; ledSet(PIN_LED_L, fbOn); ledSet(PIN_LED_R, fbOn); }
  } else {
    if (now - hbT >= (ledFast ? 80u : (uint32_t)(hbMs / 2))) { hbT = now; hbOn = !hbOn; ledSet(PIN_LED_HB, hbOn); }
    if (ledOffL && (int32_t)(now - ledOffL) >= 0) { ledOffL = 0; ledSet(PIN_LED_L, false); }
    if (ledOffR && (int32_t)(now - ledOffR) >= 0) { ledOffR = 0; ledSet(PIN_LED_R, false); }
  }
  int lvl = swLow ? LOW : HIGH;
  if (b1.pressed(digitalRead(PIN_SW1) == lvl, now)) {
    evSw1 = true;
    if (state == ST_RUN) stopReq = true; else if (compPhase == CP_OFF && state == ST_IDLE) reqStart = true;
  }
  if (b2.pressed(digitalRead(PIN_SW2) == lvl, now)) {
    evSw2 = true;
    if (state != ST_IDLE || compPhase == CP_OFF) stopReq = true;
  }
  if (stopReq) abortFlag = true;
}
void pollDelay(uint32_t ms) { uint32_t t = millis(); while (millis() - t < ms && !abortFlag) { pollSystem(); delay(1); } }
void waitLoop() {
  uint32_t now = micros();
  if ((int32_t)(now - loopNext) > 0) overruns++;
  if ((int32_t)(now - loopNext) > (int32_t)(loopUs * 4)) loopNext = now;
  while ((int32_t)(micros() - loopNext) < 0) { }
  loopNext += loopUs;
}

// sensors 
uint16_t readSensors() {
  uint16_t m = 0;
  for (int c = 0; c < 16; c++) {
    digitalWrite(PIN_MUX_S0, c & 1); digitalWrite(PIN_MUX_S1, (c >> 1) & 1);
    digitalWrite(PIN_MUX_S2, (c >> 2) & 1); digitalWrite(PIN_MUX_S3, (c >> 3) & 1);
    if (muxUs > 0) delayMicroseconds(muxUs);
    uint32_t v = 0;
    for (int k = 0; k < adcN; k++) v += analogRead(PIN_MUX_DIN);
    v /= adcN;
    int i = muxRev ? 15 - c : c;
    rawv[i] = v;
    if (calActive) { if (v < calMin[i]) calMin[i] = v; if (v > calMax[i]) calMax[i] = v; }
    float lo = calMin[i], hi = calMax[i];
    bool useCal = calValid && !calActive && (hi - lo) >= 200;
    float thr = useCal ? lo + (hi - lo) * thrFrac : (float)thrDef;
    bool onLine = lineClr ? (v >= thr) : (v < thr);       // black line: low ADC
    if (onLine) {
      m |= (uint16_t)(1u << i);
      dark[i] = useCal ? constrain((lineClr ? (v - lo) : (hi - v)) / (hi - lo), 0.f, 1.f) : 1.f;
    } else dark[i] = 0;
  }
  curMask = m;
  return m;
}

float launchScale() {
  if (launchMm <= 0) return 1.f;
  float d = encoderMm(), lp = launchPct / 100.f;
  if (d <= launchMm) return lp;
  if (launchRampMm <= 0 || d >= launchMm + launchRampMm) return 1.f;
  return lp + (1.f - lp) * (d - launchMm) / launchRampMm;
}

//  the run
void navEvent(NavState s, const char* why, float odo) {
  char b[17];
  snprintf(lastDec, sizeof lastDec, "%s: %s", NAV_NAME[s], why);
  blog("%-7s %-22s %s v=%.0f", NAV_NAME[s], why, mstr(curMask, b), (double)odo);
}

void runLine() {
  state = ST_RUN; abortFlag = false; stopReq = false; finishLedOff();
  if (!calValid) blog("WARN no calibration - fixed threshold %ld", (long)thrDef);
  if (sucAuto) suctionSet(sucDuty);
  if (sucNow) pollDelay(sucSpin);
  encL = 0; encR = 0; overruns = 0;
  nav.trackMm = trackMm; nav.countsPerMm = 1.0f / mmPerCount(); nav.onEvent = navEvent; nav.reset();
  blog("=== RUN policy=%ld spd=%.0f kp=%.0f kd=%.0f ===", (long)cfg.policy, (double)cfg.spd, (double)cfg.kp, (double)cfg.kd);
  uint32_t t0 = millis(), stallT = t0, dbgT = t0;
  float stallL = 0, stallR = 0;
  loopNext = micros() + loopUs;

  while (!abortFlag) {
    waitLoop();
    uint16_t m = readSensors(); pollSystem();
    if (abortFlag) break;
    float k = mmPerCount(), sL = encSL() * k, sR = encSR() * k;
    uint32_t now = millis();
    NavState before = nav.state;
    NavOut o = nav.step({ m, dark, sL, sR, now, launchScale() });
    if (o.brake) motorsBrake(); else setMotors(o.l, o.r);
    if (nav.state == NV_TURN && before != NV_TURN) stallT = now;
    if (nav.state == NV_TURN && !o.brake) { if (o.l < o.r) pulseLeft(); else pulseRight(); }
    if (nav.state == NV_DONE || nav.state == NV_FAIL) break;

    if (maxRunS > 0 && now - t0 > (uint32_t)maxRunS * 1000) { blog("STOP: max run time"); break; }
    if (abs(tL) < 400 && abs(tR) < 400) { stallT = now; stallL = sL; stallR = sR; }
    else if (stallMs > 0 && now - stallT >= (uint32_t)stallMs) {
      if (fabsf(sL - stallL) + fabsf(sR - stallR) < 8) { blog("STOP: stall / encoder fault"); break; }
      stallT = now; stallL = sL; stallR = sR;
    }
    if (dbgMs > 0 && now - dbgT >= (uint32_t)dbgMs) {
      dbgT = now; char b[17];
      blog("DBG %s %s e=%.1f w=%.1f l=%d r=%d", NAV_NAME[nav.state], mstr(m, b), (double)nav.pos, (double)nav.nomW, (int)tL, (int)tR);
    }
  }
  motorsBrake();
  float secs = (millis() - t0) / 1000.0f;
  bool ok = (nav.state == NV_DONE);
  state = ST_IDLE;
  if (ok) finishLed = true;
  blog("%s time=%.2fs dist=%.0fmm overruns=%lu", ok ? "*** FINISH ***" : "RUN ended:", (double)secs, (double)encoderMm(), (unsigned long)overruns);
  suctionSet(0);
  stopReq = false; abortFlag = false; reqStart = false;
}

//calibration 
void clearFlags() { stopReq = false; abortFlag = false; reqStart = false; state = ST_IDLE; }
int finishCal() {
  int bad = 0;
  for (int i = 0; i < 16; i++) if (calMax[i] < calMin[i] || calMax[i] - calMin[i] < 200) { bad++; blog("WARN S%02d low contrast min=%u max=%u", i, calMin[i], calMax[i]); }
  calValid = bad < 16;
  if (calValid) saveCal();
  blog("CAL done: %d/16 sensors good", 16 - bad);
  return bad;
}
void calibrate() {
  state = ST_CAL; abortFlag = false; stopReq = false; calDoneReq = false;
  for (int i = 0; i < 16; i++) { calMin[i] = 4095; calMax[i] = 0; }
  calActive = true; loopNext = micros();
  blog("CAL: move so EVERY sensor sees line and floor, then 'caldone' or SW2");
  while (!calDoneReq && !abortFlag) { waitLoop(); readSensors(); pollSystem(); }
  calActive = false;
  finishCal(); clearFlags();
}
void recenter() {
  uint32_t t0 = millis();
  while (millis() - t0 < 1200 && !abortFlag) {
    waitLoop(); uint16_t m = readSensors(); pollSystem();
    if (__builtin_popcount(m & (uint16_t)turnMask) >= turnNeed) { motorsBrake(); blog("AUTOCAL: re-centred"); return; }
    bool l = (m & 0x00FF) != 0, r = (m & 0xFF00) != 0;
    int dir = (l && !r) ? -1 : +1;
    setMotors(dir * (int)calSpd, -dir * (int)calSpd);
  }
  motorsBrake(); blog("AUTOCAL: WARN could not re-centre");
}
void autoCalibrate() {
  state = ST_CAL; abortFlag = false; stopReq = false;
  for (int i = 0; i < 16; i++) { calMin[i] = 4095; calMax[i] = 0; }
  calActive = true; ledFast = true; loopNext = micros();
  uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)calMs && !abortFlag) {
    waitLoop(); readSensors(); pollSystem();
    if (calSpin) {
      uint32_t ph = ((millis() - t0) / (uint32_t)calSweep) % 4;
      int dir = (ph == 0 || ph == 3) ? +1 : -1;
      setMotors(dir * (int)calSpd, -dir * (int)calSpd);
    }
  }
  motorsBrake(); calActive = false;
  finishCal();
  if (calSpin && calValid) recenter();
  ledFast = false; clearFlags();
}

// competition (switch-only) sequence 
void showPolicy() { ledSet(PIN_LED_L, cfg.policy != 1); ledSet(PIN_LED_R, cfg.policy != 2); }
void compStep() {
  switch (compPhase) {
    case CP_WAIT:
      if (millis() - compT >= (uint32_t)bootWait) compPhase = CP_CAL;
      break;
    case CP_CAL:
      autoCalibrate();
      if (compPhase != CP_CAL) break;
      compPhase = CP_SELECT; evSw1 = evSw2 = false; showPolicy();
      blog("COMP: SW1 cycles route (both LEDs=straight, LED_1=right, LED_2=left), SW2 confirms");
      break;
    case CP_SELECT:
      if (evSw1) { evSw1 = false; cfg.policy = (cfg.policy + 1) % 3; showPolicy(); blog("COMP: policy=%ld", (long)cfg.policy); }
      if (evSw2) { evSw2 = false; finishLedOff(); compPhase = CP_READY; blog("COMP: ready - SW1 suction, SW2 start"); }
      break;
    case CP_READY:
      if (evSw1) { evSw1 = false; suctionSet(sucNow ? 0 : sucDuty); blog("suction %s", sucNow ? "ON" : "OFF"); }
      if (evSw2) {
        evSw2 = false; compPhase = CP_RUN;
        runLine();
        evSw1 = evSw2 = false;
        if (compPhase == CP_RUN) compPhase = CP_READY;
      }
      break;
    default: break;
  }
}

void motorTest() {
  state = ST_TEST; abortFlag = false; stopReq = false;
  for (int side = 0; side < 2; side++) {
    long e0 = side ? encSR() : encSL();
    if (side) setMotors(0, 400); else setMotors(400, 0);
    pollDelay(600); motorsBrake();
    long e1 = side ? encSR() : encSL();
    blog("MTEST %s: wheel must turn FORWARD, enc delta=%ld (want +)", side ? "RIGHT" : "LEFT", e1 - e0);
    pollDelay(250);
  }
  clearFlags();
}

// commands 
void handleCommand(String line) {
  line.trim(); if (!line.length()) return;
  blog("> %s", line.c_str());
  String cmd = line, rest = "";
  int sp = line.indexOf(' ');
  if (sp > 0) { cmd = line.substring(0, sp); rest = line.substring(sp + 1); rest.trim(); }
  cmd.toLowerCase();
  bool idle = (state == ST_IDLE);

  if (cmd == "help") {
    blog("start | stop | set <k> <v> | get <k> | save | load | defaults | cal | caldone | calshow");
    blog("mtest | enc0 | heading | sensors | suction on|off|<0-1023> | comp on|off|ready | reboot");
  } else if (cmd == "start") {
    if (!idle) blog("refused: busy");
    else if (compPhase == CP_OFF) reqStart = true;
    else if (compPhase == CP_READY) evSw2 = true;
    else blog("refused: finish the switch setup, or 'comp ready'");
  }
  else if (cmd == "stop") stopReq = true;
  else if (cmd == "set") {
    int s2 = rest.indexOf(' ');
    if (s2 < 0) { blog("usage: set <key> <value>"); return; }
    String k = rest.substring(0, s2), v = rest.substring(s2 + 1); v.trim();
    int i = findParam(k.c_str());
    if (i < 0) { blog("unknown key '%s'", k.c_str()); return; }
    pset(PARAMS[i], v.c_str());
    char b[24]; fmtParam(PARAMS[i], b, sizeof b); blog("%s = %s", PARAMS[i].key, b);
  } else if (cmd == "get") {
    int i = findParam(rest.c_str());
    if (i < 0) { blog("unknown key"); return; }
    char b[24]; fmtParam(PARAMS[i], b, sizeof b); blog("%s = %s (default %g)", PARAMS[i].key, b, (double)PDEF[i]);
  } else if (cmd == "save") { if (idle) { saveParams(); blog("saved"); } else blog("refused: busy"); }
  else if (cmd == "load") { if (idle) { loadParams(); blog("loaded"); } else blog("refused: busy"); }
  else if (cmd == "defaults") {
    if (!idle) { blog("refused: busy"); return; }
    for (int i = 0; i < NP; i++) { if (PARAMS[i].t == 'f') *(float*)PARAMS[i].p = PDEF[i]; else *(int32_t*)PARAMS[i].p = (int32_t)PDEF[i]; }
    blog("defaults restored (not saved until 'save')");
  } else if (cmd == "cal") { if (idle) reqCal = true; else blog("refused: busy"); }
  else if (cmd == "caldone") calDoneReq = true;
  else if (cmd == "calshow") { for (int i = 0; i < 16; i++) blog("S%02d min=%u max=%u raw=%u", i, calMin[i], calMax[i], rawv[i]); }
  else if (cmd == "sensors") { char b[17]; blog("%s", mstr(curMask, b)); }
  else if (cmd == "mtest") { if (idle) reqMtest = true; else blog("refused: busy"); }
  else if (cmd == "enc0") { encL = 0; encR = 0; blog("encoders zeroed"); }
  else if (cmd == "heading") blog("heading=%.1f deg (since enc0)", (double)((encSL() - encSR()) * mmPerCount() / trackMm * 57.29578f));
  else if (cmd == "suction") {
    if (!idle) { blog("refused: only while idle"); return; }
    rest.toLowerCase();
    if (rest == "on") suctionSet(sucDuty); else if (rest == "off") suctionSet(0); else suctionSet(rest.toInt());
    blog("suction PWM = %d", sucNow);
  } else if (cmd == "comp") {
    rest.toLowerCase();
    if (rest == "off") { compPhase = CP_OFF; blog("COMP off: SW1 start, SW2 stop"); }
    else if (!idle) blog("refused: busy");
    else if (rest == "ready") { compPhase = CP_READY; evSw1 = evSw2 = false; blog("COMP ready: SW1 suction, SW2 start"); }
    else { compPhase = CP_WAIT; compT = millis(); blog("COMP sequence restarted"); }
  } else if (cmd == "reboot") { blog("rebooting"); delay(100); ESP.restart(); }
  else blog("unknown command (try 'help')");
}

// web server (same endpoints and JSON keys as before)
void jsonEsc(String& out, const char* s) {
  for (; *s; s++) { if (*s == '"' || *s == '\\') { out += '\\'; out += *s; } else if ((uint8_t)*s >= 32) out += *s; }
}
void hRoot() { server.send_P(200, "text/html", PAGE); }
void hCmd() { handleCommand(server.arg("q")); server.send(200, "text/plain", "ok"); }
void hCfg() {
  String s; s.reserve(8000); s += "{\"p\":[";
  for (int i = 0; i < NP; i++) {
    char v[24]; fmtParam(PARAMS[i], v, sizeof v);
    if (i) s += ',';
    s += "{\"k\":\""; s += PARAMS[i].key; s += "\",\"g\":\""; s += PARAMS[i].grp;
    s += "\",\"l\":\""; s += PARAMS[i].label; s += "\",\"v\":\""; s += v; s += "\"}";
  }
  s += "]}";
  server.send(200, "application/json", s);
}
void hPoll() {
  uint32_t from = strtoul(server.arg("from").c_str(), NULL, 10);
  static char head[700];
  char mb[17]; uint16_t cm = curMask;
  for (int i = 0; i < 16; i++) mb[i] = ((cm >> i) & 1) ? '1' : '0';
  mb[16] = 0;
  snprintf(head, sizeof head,
    "{\"state\":\"%s\",\"mode\":0,\"mask\":\"%s\",\"err\":%.2f,\"l\":%d,\"r\":%d,\"el\":%ld,\"er\":%ld,\"mm\":%.1f,"
    "\"suc\":%d,\"cal\":%d,\"up\":%lu,\"dec\":\"%s\",\"raw\":\"\",\"rec\":\"\",\"saved\":\"\",\"idx\":0,\"raws\":[",
    stName[state], mb, (double)nav.error(), (int)tL, (int)tR, encSL(), encSR(), (double)encoderMm(),
    sucNow, calValid ? 1 : 0, (unsigned long)millis(), lastDec);
  String s; s.reserve(5000); s += head;
  for (int i = 0; i < 16; i++) { if (i) s += ','; s += String(rawv[i]); }
  s += "],\"log\":[";
  uint32_t end, start;
  if (xSemaphoreTake(logMtx, pdMS_TO_TICKS(30))) {
    end = logSeq; start = from;
    if (start > end) start = 0;
    if (end - start > 100) start = end - 100;
    for (uint32_t q = start; q < end; q++) {
      if (q != start) s += ',';
      s += '"'; jsonEsc(s, logBuf[q % LOG_N]); s += '"';
    }
    xSemaphoreGive(logMtx);
  } else end = from;
  s += "],\"seq\":"; s += String(end); s += "}";
  server.send(200, "application/json", s);
}
void webTask(void*) { for (;;) { server.handleClient(); delay(2); } }

// setup / loop
void setup() {
  Serial.begin(115200);
  logMtx = xSemaphoreCreateMutex();
  int outs[] = { PIN_MUX_S0, PIN_MUX_S1, PIN_MUX_S2, PIN_MUX_S3, PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2, PIN_LED_HB, PIN_LED_R, PIN_LED_L };
  for (int p : outs) pinMode(p, OUTPUT);
  pinMode(PIN_SW1, INPUT); pinMode(PIN_SW2, INPUT);
  pinMode(PIN_MUX_DIN, INPUT);
  pinMode(PIN_ENC_LA, INPUT_PULLUP); pinMode(PIN_ENC_LB, INPUT_PULLUP);
  pinMode(PIN_ENC_RA, INPUT); pinMode(PIN_ENC_RB, INPUT);
  PWM_ATTACH(PIN_PWMA, 0); PWM_ATTACH(PIN_PWMB, 1); PWM_ATTACH(PIN_SUCTION, 2);
  motorsBrake(); suctionSet(0);

  for (int i = 0; i < NP; i++) PDEF[i] = pget(PARAMS[i]);
  for (int i = 0; i < 16; i++) { calMin[i] = 4095; calMax[i] = 0; }
  loadParams(); loadCal();

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_MUX_DIN, ADC_11db);
  encLs = (digitalRead(PIN_ENC_LA) << 1) | digitalRead(PIN_ENC_LB);
  encRs = (digitalRead(PIN_ENC_RA) << 1) | digitalRead(PIN_ENC_RB);
  attachInterrupt(PIN_ENC_LA, isrL, CHANGE); attachInterrupt(PIN_ENC_LB, isrL, CHANGE);
  attachInterrupt(PIN_ENC_RA, isrR, CHANGE); attachInterrupt(PIN_ENC_RB, isrR, CHANGE);

  WiFi.mode(WIFI_AP); WiFi.softAP(AP_SSID, AP_PASS); WiFi.setSleep(false);
  server.on("/", hRoot); server.on("/c", hCmd); server.on("/cfg", hCfg); server.on("/p", hPoll);
  server.begin();
  xTaskCreatePinnedToCore(webTask, "web", 8192, NULL, 1, NULL, 0);

  blog("MazeBot line follower ready. cal=%s", calValid ? "yes" : "NO");
  if (autoBoot) { compPhase = CP_WAIT; compT = millis(); }
  else compPhase = CP_READY;
}

void loop() {
  static uint32_t lastRead = 0;
  pollSystem();
  if (compPhase != CP_OFF) compStep();
  if (stopReq) { stopReq = false; abortFlag = false; finishLedOff(); motorsBrake(); suctionSet(0); blog("STOP: motors and suction off"); }
  if (reqCal) { reqCal = false; calibrate(); }
  else if (reqMtest) { reqMtest = false; motorTest(); }
  else if (reqStart) { reqStart = false; runLine(); }
  if (millis() - lastRead >= 40) { lastRead = millis(); readSensors(); }
  delay(1);
}

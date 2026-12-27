// nav.h - hardware-independent line navigation (no Arduino calls, host-testable)
// Positions are in sensor pitches: x = index - 7.5 (negative = left). Distances in mm.
#pragma once
#include <stdint.h>
#include <math.h>

struct NavCfg {
  // drive (keys kept from the old firmware so saved values still load)
  float spd = 1023, kp = 300, ki = 0, kd = 1200, advSpd = 1023, turnSpd = 1023, encKp = 2;
  int32_t pidRev = 1023, settleMs = 20, turnTmo = 1500, uDir = 1, advHold = 1;
  // geometry masks
  int32_t mLeft = 0x0007, mRight = 0xE000, mFrontC = 0x03C0, legNeed = 1, finCnt = 14;
  float advMm = 30, lostMm = 20, finExtra = 0, startIgn = 30;
  // new
  int32_t policy = 0;          // 0 straight-first, 1 right-first, 2 left-first
  int32_t tie = 0;             // 0 right, 1 left: T junction / symmetric split
  int32_t takeBack = 0;        // 1 = also take branches that join from ahead (merges)
  float swapMm = 0;            // >0: mirror left/right every swapMm (loop breaker)
  float hintMm = 70, rearmMm = 12, finLen = 60;
  float vMm = 90;              // after a very sharp turn, stay on the outer leg of the V for this far
  int32_t afterDead = 1;       // straight-first: after a U-turn, take the next side branch
  float forkMm = 600;          // diamond commitment window after a split (0 = off)
  float errMax = 4.5f, gate = 3.5f, capX = 1.5f;
  float curveSlow = 0.20f, hintSpd = 900, minSpd = 600, turnSlow = 750;
  float minTurnDeg = 25, maxTurnDeg = 330, recBackMm = 40;
  int32_t recTmo = 5000;
  float sweepDeg = 330;        // first search sweep: keep turning one way this far before reversing
  int32_t recBrakeMs = 60;     // stop forward momentum before searching
};

struct NavIn  { uint16_t mask; const float* dark; float sL, sR; uint32_t ms; float speedScale; };
struct NavOut { int l, r; bool brake; };

enum NavState : uint8_t { NV_FOLLOW, NV_EVENT, NV_TURN, NV_RECOVER, NV_FINISH, NV_DONE, NV_FAIL };
static const char* const NAV_NAME[] = { "FOLLOW", "EVENT", "TURN", "RECOVER", "FINISH", "DONE", "FAIL" };

struct Cluster { int lo, hi, w; float c; };

class Nav {
public:
  NavCfg& cfg;
  float trackMm = 100, countsPerMm = 8.5f;
  NavState state = NV_FOLLOW;
  float pos = 0, nomW = 4;
  const char* why = "-";
  void (*onEvent)(NavState, const char*, float) = nullptr;
  explicit Nav(NavCfg& c) : cfg(c) {}

  void reset() {
    state = NV_FOLLOW; pos = 0; nomW = 4; prevErr = 0; integ = 0; curv = 0; why = "start";
    hintAt[0] = hintAt[1] = -1e9f; sepAt[0] = sepAt[1] = -1e9f;
    lostAt = -1; rearmAt = cfg.startIgn; blackAt = -1; prevOk = false;
    forkAt = -1e9f; forkN = 2; forkH = 0; vUntil = -1e9f; deadEnd = false;
  }
  float error() const { return prevErr; }

  NavOut step(const NavIn& in) {
    in_ = in; m = in.mask;
    odo = 0.5f * (in.sL + in.sR);
    hdg = (in.sL - in.sR) / trackMm * 57.29578f;      // degrees, + = clockwise (right)
    findClusters();
    switch (state) {
      case NV_FOLLOW:  return follow();
      case NV_EVENT:   return event();
      case NV_TURN:    return turn();
      case NV_RECOVER: return recover();
      case NV_FINISH:
        if (odo - mark >= cfg.finExtra) { go(NV_DONE, "finish"); return stop(); }
        return drive(pos, cfg.advSpd);
      default: return stop();
    }
  }

private:
  NavIn in_{}; uint16_t m = 0; float odo = 0, hdg = 0;
  Cluster cl[8]; int nc = 0;
  float prevErr = 0, integ = 0, curv = 0;
  float hintAt[2], sepAt[2];                 // [0]=left [1]=right, odometer mm
  float lostAt = -1, rearmAt = 0, blackAt = -1, blackLast = 0;
  int prevLo = 0, prevHi = 0; bool prevOk = false;
  bool deadEnd = false;
  float vUntil = -1e9f;                      // committed to one leg of an acute V until here
  float forkAt = -1e9f, forkH = 0; int forkN = 2;   // short-term diamond memory (heading only)
  // event / turn / recovery
  float mark = 0, h0 = 0, eL0 = 0, eR0 = 0;
  bool seen[2], incoming[2];
  int dir = 1, phase = 0, tries = 0; uint32_t t0 = 0; bool armed = false; float prevLead = 99;

  void go(NavState s, const char* reason) { state = s; why = reason; if (onEvent) onEvent(s, reason, odo); }
  static int bits(uint32_t v) { return __builtin_popcount(v); }
  bool legHit(int side) const { return bits(m & (uint16_t)(side ? cfg.mRight : cfg.mLeft)) >= cfg.legNeed; }
  bool wide(const Cluster& c) const { return c.w >= (int)lroundf(nomW) + 2; }

  void findClusters() {
    nc = 0;
    for (int i = 0; i < 16 && nc < 8; ) {
      if (!((m >> i) & 1)) { i++; continue; }
      Cluster c; c.lo = i; float num = 0, den = 0;
      while (i < 16 && ((m >> i) & 1)) { float d = in_.dark[i] > 0.05f ? in_.dark[i] : 0.05f; num += d * (i - 7.5f); den += d; i++; }
      c.hi = i - 1; c.w = c.hi - c.lo + 1; c.c = num / den;
      cl[nc++] = c;
    }
  }
  // Position this cluster offers. Inside a wide blob, stay on a "virtual line" nearest the old position.
  float offer(const Cluster& c) const {
    if (!wide(c)) return c.c;
    if (odo < vUntil) return dir > 0 ? c.lo - 7.5f + (nomW - 1) * 0.5f : c.hi - 7.5f - (nomW - 1) * 0.5f;
    float half = (nomW - 1) * 0.5f, a = c.lo - 7.5f + half, b = c.hi - 7.5f - half;
    if (a > b) return c.c;
    return pos < a ? a : pos > b ? b : pos;
  }
  int nearest() const {
    int best = -1; float bd = cfg.gate;
    for (int k = 0; k < nc; k++) { float d = fabsf(offer(cl[k]) - pos); if (d <= bd) { bd = d; best = k; } }
    return best;
  }
  bool frontLine() const {                   // a normal-width line at front centre
    for (int k = 0; k < nc; k++) {
      uint16_t cm = (uint16_t)(((1u << cl[k].w) - 1) << cl[k].lo);
      if ((cm & (uint16_t)cfg.mFrontC) && !wide(cl[k])) return true;
    }
    return false;
  }
  int effPolicy() const {
    int p = cfg.policy;
    if (cfg.swapMm > 0 && (((int)(odo / cfg.swapMm)) & 1) && p) p = 3 - p;
    return p;
  }
  int prefSide() const { int p = effPolicy(); return p == 1 ? 1 : p == 2 ? -1 : (cfg.tie ? -1 : 1); }

  void setFork() {
    if (forkN >= 2 || odo - forkAt > cfg.forkMm) { forkAt = odo; forkH = hdg; forkN = 0; }
  }
  // inside a diamond both corners turn back toward the heading held at the split
  int forkDir() const {
    if (forkN >= 2 || odo - forkAt > cfg.forkMm || odo - forkAt < 20) return 0;
    float d = forkH - hdg;
    return d > 20 ? 1 : d < -20 ? -1 : 0;
  }
  // one line became two: choose a branch by policy
  bool checkSplit() {
    if (!prevOk || prevHi - prevLo + 1 < (int)lroundf(nomW) + 1) return false;
    int a = -1, b = -1;
    for (int k = 0; k < nc; k++) {
      if (cl[k].w < 2 || cl[k].hi < prevLo - 1 || cl[k].lo > prevHi + 1) continue;
      if (a < 0) a = k; else b = k;
    }
    if (a < 0 || b < 0) return false;
    int p = effPolicy(), pick;
    float da = fabsf(cl[a].c - pos), db = fabsf(cl[b].c - pos);
    if (odo < vUntil) pick = dir > 0 ? a : b;   // the leg we came from is on the turn side
    else if (p == 1) pick = b; else if (p == 2) pick = a;
    else if (fabsf(da - db) > 1.0f) pick = da < db ? a : b;
    else pick = cfg.tie ? a : b;
    if (!(odo < vUntil)) setFork();
    pos = cl[pick].c; prevLo = cl[pick].lo; prevHi = cl[pick].hi;
    if (onEvent) onEvent(state, pick == a ? "split: left branch" : "split: right branch", odo);
    return true;
  }

  NavOut stop() const { return { 0, 0, true }; }
  NavOut drive(float err, float sp) {        // the original PD mixer
    if (err > cfg.errMax) err = cfg.errMax;
    if (err < -cfg.errMax) err = -cfg.errMax;
    float d = err - prevErr; prevErr = err;
    integ += err; if (integ > 50) integ = 50; if (integ < -50) integ = -50;
    float corr = cfg.kp * err + cfg.ki * integ + cfg.kd * d;
    sp *= in_.speedScale;
    return { clampW(sp + corr), clampW(sp - corr), false };
  }
  int clampW(float v) const { float lo = -(float)cfg.pidRev; return (int)(v < lo ? lo : v > 1023 ? 1023 : v); }
  NavOut hold(float sp) {                    // straight ahead on encoders
    float c = cfg.encKp * ((in_.sL - eL0) - (in_.sR - eR0)) * countsPerMm;
    sp *= in_.speedScale; prevErr = 0;
    return { clampW(sp - c), clampW(sp + c), false };
  }
  NavOut pivot(int d, float sp) const { sp *= in_.speedScale; return { (int)(d * sp), (int)(-d * sp), false }; }

  void noteHints(float ref) {
    float half = nomW * 0.5f;
    for (int s = 0; s < 2; s++) {
      float edge = s ? 6.5f : -6.5f;
      if (legHit(s) && fabsf(edge - ref) > half + 1.0f) hintAt[s] = odo;
    }
  }

  NavOut follow() {
    checkSplit();
    int t = nearest();
    noteHints(pos);
    if (t >= 0)                              // detached line beside us: possible merge or corner
      for (int k = 0; k < nc; k++) if (k != t) sepAt[cl[k].c > pos ? 1 : 0] = odo;

    bool allBlack = bits(m) >= cfg.finCnt;
    bool branch = t >= 0 && wide(cl[t]) && ((cl[t].lo <= 2 && legHit(0)) || (cl[t].hi >= 13 && legHit(1)));
    if ((allBlack || (branch && odo >= vUntil)) && odo >= rearmAt) {
      startEvent(); return event();
    }
    if (t < 0) return lost();

    lostAt = -1;
    pos = offer(cl[t]); prevLo = cl[t].lo; prevHi = cl[t].hi; prevOk = true;
    if (nc == 1 && cl[0].w >= 2 && cl[0].w <= 6 && fabsf(pos) < 1.5f) {
      nomW += 0.02f * (cl[0].w - nomW);
      nomW = nomW < 2 ? 2 : nomW > 5.5f ? 5.5f : nomW;
    }
    float a = fabsf(pos) / 4.0f; if (a > 1) a = 1;
    curv += (a > curv ? 0.3f : 0.03f) * (a - curv);
    float sp = cfg.spd * (1.0f - cfg.curveSlow * curv);
    if ((odo - hintAt[0] < cfg.hintMm || odo - hintAt[1] < cfg.hintMm) && sp > cfg.hintSpd) sp = cfg.hintSpd;
    float floor = cfg.minSpd < cfg.spd ? cfg.minSpd : cfg.spd;
    if (sp < floor) sp = floor;
    return drive(pos, sp);
  }

  NavOut lost() {
    if (lostAt < 0) { lostAt = odo; eL0 = in_.sL; eR0 = in_.sR; }
    float gone = odo - lostAt;
    if (gone >= 3.0f) {                      // confirmed: is there a direction to commit to?
      bool L = odo - hintAt[0] < cfg.hintMm, R = odo - hintAt[1] < cfg.hintMm;
      int d = 0;
      if (L && R) d = fabsf(hintAt[0] - hintAt[1]) < 5 ? prefSide() : (hintAt[1] > hintAt[0] ? 1 : -1);
      else if (L) d = -1; else if (R) d = 1;
      else if (nc) d = cl[0].c + cl[nc - 1].c > 2 * pos ? 1 : -1;
      else if (fabsf(pos) >= 2.0f) d = pos > 0 ? 1 : -1;
      int f = forkDir();
      if (f) { d = f; forkN++; }
      if (d) { startTurn(d, false, "line ended, side known"); return turn(); }
    }
    if (gone >= cfg.lostMm) { tries = 0; startRecover(cfg.uDir ? 1 : -1, "dead end / lost"); return recover(); }
    return hold(cfg.spd < cfg.advSpd ? cfg.spd : cfg.advSpd);
  }

  void startEvent() {
    mark = odo; eL0 = in_.sL; eR0 = in_.sR; blackAt = -1;
    for (int s = 0; s < 2; s++) { seen[s] = false; incoming[s] = odo - sepAt[s] < 40; }
    go(NV_EVENT, "branch/corner");
  }
  void endEvent(const char* reason, bool keepHints = false) {
    rearmAt = odo + cfg.rearmMm; lostAt = -1; prevOk = false;
    if (!keepHints) hintAt[0] = hintAt[1] = -1e9f;   // kept when going straight: it may be an acute corner
    sepAt[0] = sepAt[1] = -1e9f;
    go(NV_FOLLOW, reason);
  }

  NavOut event() {
    bool allBlack = bits(m) >= cfg.finCnt;
    if (allBlack) {
      if (blackAt < 0) blackAt = odo;
      blackLast = odo;
      if (odo - blackAt >= cfg.finLen) { mark = odo; go(NV_FINISH, "finish box"); return drive(0, cfg.advSpd); }
      return hold(cfg.advSpd);               // never decide while still on solid black
    }
    if (blackAt >= 0 && odo - blackLast > 4) blackAt = -1;

    for (int s = 0; s < 2; s++) if (legHit(s)) { seen[s] = true; hintAt[s] = odo; }

    // fork: two lines either side of centre and none in the middle
    if (nc >= 2 && !frontLine()) {
      int a = -1, b = -1;
      for (int k = 0; k < nc; k++) {
        if (cl[k].w < 2) continue;
        if (cl[k].c < -1 && cl[k].c > -4.5f) a = k;
        if (cl[k].c > 1 && cl[k].c < 4.5f) b = k;
      }
      if (a >= 0 && b >= 0) { setFork(); pos = cl[prefSide() > 0 ? b : a].c; endEvent("fork"); return drive(pos, cfg.advSpd); }
    }

    // is anything still under the tracked position? if not, the line has ENDED: a corner
    int under = -1;
    for (int k = 0; k < nc; k++) if (pos >= cl[k].lo - 8.5f && pos <= cl[k].hi - 6.5f) under = k;
    if (under < 0) {
      if (lostAt < 0) lostAt = odo;
      if (odo - lostAt >= 3.0f) {
        float since = lostAt;
        go(NV_FOLLOW, "line ended"); prevOk = false; lostAt = since; rearmAt = odo + cfg.rearmMm;
        return lost();
      }
      return hold(cfg.advSpd);
    }
    lostAt = -1;
    pos = offer(cl[under]);

    float gone = odo - mark;
    bool S = frontLine();
    if (gone >= cfg.advMm && S) return decide(S);      // junction: a normal line continues ahead
    if (cfg.advHold && gone < cfg.advMm) return hold(cfg.advSpd);
    return drive(pos, cfg.advSpd);
  }

  NavOut decide(bool S) {
    bool L = seen[0], R = seen[1];
    if (S && !cfg.takeBack) { if (incoming[0]) L = false; if (incoming[1]) R = false; }
    int p = effPolicy(), d = 0;
    if (p == 1)      d = R ? 1 : S ? 0 : L ? -1 : 0;
    else if (p == 2) d = L ? -1 : S ? 0 : R ? 1 : 0;
    else             d = S ? 0 : (L && R) ? prefSide() : L ? -1 : R ? 1 : 0;
    if (deadEnd && cfg.afterDead && p == 0 && (L || R)) d = (L && R) ? prefSide() : L ? -1 : 1;
    if (L || R) deadEnd = false;
    if (d) { startTurn(d, S, (L && R) ? "junction" : "corner/branch"); return turn(); }
    int t = nearest();
    if (t < 0 && nc) t = 0;
    if (t >= 0) { pos = offer(cl[t]); endEvent("straight", true); return drive(pos, cfg.advSpd); }
    endEvent("nothing latched");
    lostAt = odo; eL0 = in_.sL; eR0 = in_.sR;
    return hold(cfg.advSpd);
  }

  // straight = a line continues ahead, so it must be rotated off the sensors before capturing
  void startTurn(int d, bool straight, const char* reason) {
    dir = d; h0 = hdg; t0 = in_.ms; prevLead = 99; armed = !straight;
    go(NV_TURN, reason);
  }
  // true when the new line is under the centre (also catches a line that jumped across between frames)
  bool capture() {
    for (int k = 0; k < nc; k++) {
      if (cl[k].w > (int)lroundf(nomW) + 4) continue;   // oblique lines look wider mid-turn
      float lead = cl[k].c * dir;            // + = still ahead of the rotation
      bool crossed = prevLead > 0 && prevLead < 3.5f && lead <= 0 && lead > -3.0f;
      if (fabsf(cl[k].c) <= cfg.capX || crossed) { pos = cl[k].c; return true; }
    }
    prevLead = 99;
    for (int k = 0; k < nc; k++) { float lead = cl[k].c * dir; if (lead > 0 && lead < prevLead) prevLead = lead; }
    return false;
  }
  void resume(const char* reason) {
    if (state == NV_RECOVER && fabsf(hdg - h0) > 165) deadEnd = true;
    if (fabsf(hdg - h0) > 135) vUntil = odo + cfg.vMm;
    prevErr = pos; integ = 0; curv = 0.5f;
    endEvent(reason);
  }

  NavOut turn() {
    if (in_.ms - t0 < (uint32_t)cfg.settleMs) { h0 = hdg; return stop(); }   // non-blocking brake
    float ang = (hdg - h0) * dir;
    bool centreClear = bits(m & (uint16_t)cfg.mFrontC) == 0;
    if (!armed && ((centreClear && ang >= cfg.minTurnDeg) || ang >= cfg.minTurnDeg + 40)) armed = true;
    if (armed && ang >= cfg.minTurnDeg - 5 && capture()) {
      resume("turn done"); return drive(pos, cfg.hintSpd); }
    if (ang > cfg.maxTurnDeg || in_.ms - t0 > (uint32_t)cfg.turnTmo) {
      tries = 0; startRecover(-dir, "turn failed"); return recover();
    }
    bool near = false;                       // wing sees the line coming: slow to avoid overshoot
    if (armed) for (int k = 0; k < nc; k++) if (cl[k].c * dir > 0 && !wide(cl[k])) near = true;
    return pivot(dir, near ? cfg.turnSlow : cfg.turnSpd);
  }

  void startRecover(int d, const char* reason) {
    dir = d; h0 = hdg; t0 = in_.ms; phase = 0; prevLead = 99; armed = false;
    go(NV_RECOVER, reason);
  }
  NavOut recover() {
    if (in_.ms - t0 > (uint32_t)cfg.recTmo) { go(NV_FAIL, "recovery timeout"); return stop(); }
    if (phase == 0 && tries == 0 && in_.ms - t0 < (uint32_t)cfg.recBrakeMs) { h0 = hdg; return stop(); }
    float ang = (hdg - h0) * dir;
    if (phase == 2) {                        // back up, then sweep once more
      if (mark - odo >= cfg.recBackMm) { phase = 0; h0 = hdg; return stop(); }
      float sp = cfg.turnSlow * 0.7f * in_.speedScale;
      return { (int)-sp, (int)-sp, false };
    }
    if (capture()) {
      if (onEvent) onEvent(state, "line found, angle", fabsf(ang));
      resume("recovered"); return drive(pos, cfg.hintSpd); }
    if (phase == 0 && ang > cfg.sweepDeg) { phase = 1; if (onEvent) onEvent(state, "sweep reversed", ang); }
    if (phase == 1 && ang < -170) {
      if (tries++ >= 1) { go(NV_FAIL, "line not found"); return stop(); }
      phase = 2; mark = odo; return stop();
    }
    return pivot(phase == 0 ? dir : -dir, cfg.turnSlow);
  }
};

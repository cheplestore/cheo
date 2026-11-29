// =====================================================================
//  legs_walk.h - Cheo SPIDER legs for CDBos (v18)
//  4 legs x 3 servos on the PCA9685 (SDA 17, SCL 18), same as the spider test sketch:
//     FL 0,1,2   FR 3,4,5   RL 6,7,8   RR 9,10,11    (coxa, femur, tibia)
//  Uses the firmware's PCA9685 code (pcaUs, pcaFound). The arms are switched off on the spider
//  (BODY_SPIDER in cdbos.ino) because they used channels 10/11.
//  Trims + directions are shared with the spider test sketch (Preferences "spider"),
//  so the trims you already set carry over.
//  Everything here is NON-blocking: legsUpdate() moves the servos a little every 20 ms,
//  so his face, voice and web page keep running while he walks.
// =====================================================================
#pragma once

#if HAS_ARMS

// ---------- robot geometry (mm, from the CAD) ----------
static const char* SP_LEGN[4] = {"FL", "FR", "RL", "RR"};
static const char* SP_JN[3] = {"coxa", "femur", "tibia"};
static const float SP_LEGA[4] = {30, -30, 150, -150};
static const float SP_FU = 28.35f, SP_FW = 20.0f, SP_L1 = 43.0f, SP_L2 = 70.0f, SP_R0 = 96.25f;
static const float SP_STAND_FEMUR = 20, SP_STAND_TIBIA = 25;
static const float SP_LIM_LO[3] = {-70, -25, -60}, SP_LIM_HI[3] = {70, 75, 40};
static const float SP_LIFT_TROT = 14, SP_OUT = 8;
static const float SP_ORDER_C[4] = {0.25f, 0.75f, 0.0f, 0.5f};   // creep: RL -> FL -> RR -> FR
static const float SP_ORDER_T[4] = {0.0f, 0.5f, 0.5f, 0.0f};     // trot: FL+RR, then FR+RL

// joint conventions:  coxa + = foot FORWARD   femur + = leg UP   tibia + = foot tucks IN
static int8_t spDir[12] = { -1, 1, -1,   1, -1, 1,   -1, 1, -1,   1, -1, 1 };
static float  spTrim[12] = {0};

// ---------- walking settings ----------
float spStep = 40, spLift = 18, spCycle = 2.0f, spSway = 15, spSplay = 0, spTurnSize = 30;
int spGait = 0;                         // 0 = creep (one foot at a time), 1 = trot (diagonal pairs)

// ---------- state ----------
enum SpMode { SP_HOLD, SP_WALK, SP_LIMP };
static SpMode spMode = SP_LIMP;
static float spCur[12], spGoal[12], spSent[12];
static float spNU = 0, spNW = 0;
static float spMoveX = 0, spTurnDir = 0, spTurnDeg = 20, spCurX = 0, spCurTurn = 0, spPhase = 0;
static bool  spWalkReq = false, spSitReq = false, spSitting = false;
static float spSlew = 120;              // deg/s while moving to a pose
static uint32_t spMoveUntil = 0;        // timed moves from voice ("turn left" = 90 deg), 0 = until stopped
static float spHeat = 0;                // estimated servo heat (seconds of work)
static bool  spResting = false;
static uint32_t spLastCmd = 0;
static int spTestCh = -1; static uint32_t spTestStart = 0;
static bool spStoodUp = false;          // v18.1: only auto-sit after YOU stood him up (not right after boot)
static const float SP_HEAT_MAX = 180, SP_HEAT_OK = 63;
bool legsOn = true;
static Preferences spPrefs;

bool legsAvailable() { return pcaFound; }
bool legsIsWalking() { return spMode == SP_WALK || spWalkReq; }

// ---------- servo output ----------
static void spWrite(int ch, float a) {
  int j = ch % 3;
  a = constrain(a, SP_LIM_LO[j], SP_LIM_HI[j]);
  float s = constrain(90 + spDir[ch] * a + spTrim[ch], 5.0f, 175.0f);
  int us = 500 + (int)(s * 2000.0f / 180.0f);              // same pulse as the test sketch (so trims match)
  pcaUs(ch, (int)((long)us * 19840L / 20000L));            // firmware's pcaUs uses a 19840 us frame
}
static void spAllOff() { for (int i = 0; i < 12; i++) { pcaUs(i, 0); spSent[i] = -999; } }

// ---------- leg maths ----------
static void spFk(float a, float b, float& r, float& h) {
  float ar = radians(a), th = radians(a - b);
  r = SP_L1 * cosf(ar) + SP_L2 * sinf(th); h = SP_L1 * sinf(ar) - SP_L2 * cosf(th);
}
static void spIk(float u, float v, float w, float& c, float& a, float& b) {   // leg frame: u out, v CCW, w up
  c = degrees(atan2f(v, u));
  float r = sqrtf(u * u + v * v) - SP_FU, h = w - SP_FW;
  float D = constrain(sqrtf(r * r + h * h), fabsf(SP_L2 - SP_L1) + 0.1f, SP_L1 + SP_L2 - 0.1f);
  float al = acosf((SP_L1 * SP_L1 + D * D - SP_L2 * SP_L2) / (2 * SP_L1 * D));
  a = degrees(atan2f(h, r) + al);
  float g = acosf((SP_L1 * SP_L1 + SP_L2 * SP_L2 - D * D) / (2 * SP_L1 * SP_L2));
  b = 90 - degrees(g);
}
static float spSplayOf(int L) { float t = radians(SP_LEGA[L]); return radians(spSplay) * ((sinf(t) * cosf(t) > 0) ? 1 : -1); }
static void spFootHome(int L, float& x, float& y) {
  float t = radians(SP_LEGA[L]), o = spSplayOf(L), nu = spNU * cosf(o), nv = spNU * sinf(o);
  x = (SP_R0 + nu) * cosf(t) - nv * sinf(t); y = (SP_R0 + nu) * sinf(t) + nv * cosf(t);
}
static void spLegTo(int L, float dx, float dy, float dz, float* o) {   // foot = stance spot + body-frame shift (mm)
  float t = radians(SP_LEGA[L]);
  float su = dx * cosf(t) + dy * sinf(t), sv = -dx * sinf(t) + dy * cosf(t);
  float sp = spSplayOf(L), c, a, b;
  spIk(spNU * cosf(sp) + su, spNU * sinf(sp) + sv, spNW + dz, c, a, b);
  float fwd = (sinf(t) > 0) ? -1 : 1;
  o[0] = c * fwd; o[1] = a; o[2] = b;
}
static void spStandPose(float* p) { for (int L = 0; L < 4; L++) spLegTo(L, 0, 0, 0, &p[L * 3]); }
static void spSitPose(float* p) {                          // feet out 20 mm + body down 30 mm = belly on the floor
  for (int L = 0; L < 4; L++) { float t = radians(SP_LEGA[L]); spLegTo(L, 20 * cosf(t), 20 * sinf(t), 30, &p[L * 3]); }
}

// ---------- settings (shared with the spider test sketch) ----------
static void spSave() {
  spPrefs.begin("spider", false);
  spPrefs.putBytes("trim", spTrim, sizeof spTrim); spPrefs.putBytes("dir", spDir, sizeof spDir);
  spPrefs.end();
}
static void spLoad() {
  spPrefs.begin("spider", true);
  if (spPrefs.getBytesLength("trim") == sizeof spTrim) spPrefs.getBytes("trim", spTrim, sizeof spTrim);
  if (spPrefs.getBytesLength("dir") == sizeof spDir) spPrefs.getBytes("dir", spDir, sizeof spDir);
  spPrefs.end();
}

// ---------- poses ----------
static void spHoldPose(const float* p, float slew) {       // glide to a pose
  if (spMode == SP_LIMP) { for (int i = 0; i < 12; i++) spSent[i] = -999; }   // servos take over from where we left them
  memcpy(spGoal, p, sizeof spGoal);
  spSlew = slew; spMode = SP_HOLD;
}
void legsStand() {
  if (!pcaFound) return;
  spLastCmd = millis();
  if (spResting) return;
  float p[12]; spStandPose(p);
  spWalkReq = spSitReq = false; spMoveUntil = 0;
  spHoldPose(p, spSitting ? 60 : 120);
  spSitting = false; spStoodUp = true;
}
void legsSit() {
  if (!pcaFound) return;
  spLastCmd = millis();
  float p[12]; spSitPose(p);
  spWalkReq = false; spMoveUntil = 0;
  spHoldPose(p, 40);
  spSitReq = true; spStoodUp = false;                       // goes limp once he's down
}
void legsCrouch() { legsSit(); }
void legsSetOn(bool on) {
  legsOn = on;
  if (!on) { spMode = SP_LIMP; spWalkReq = spSitReq = false; spAllOff(); }
}
void legsSetJoint(int ch, float deg) {                      // one joint, for testing
  if (ch < 0 || ch > 11 || !pcaFound) return;
  spWalkReq = false;
  if (spMode == SP_LIMP) { float p[12] = {0}; memcpy(p, spCur, sizeof p); spHoldPose(p, 120); }
  spMode = SP_HOLD; spGoal[ch] = deg;
}

// x: +1 forward / -1 back / 0 in place     turn: +1 left / -1 right / 0 straight     deg: turn per step
static void spStartMove(float x, float turn, float deg, uint32_t ms) {
  if (!pcaFound) return;
  spLastCmd = millis();
  if (spResting || batCrit) return;                         // v19: not with an empty battery
  spMoveX = x; spTurnDir = turn; spTurnDeg = deg;
  spMoveUntil = ms ? millis() + ms : 0;
  spStoodUp = true;
  if (spMode != SP_WALK) {                                  // stand first, then start walking from zero
    float p[12]; spStandPose(p);
    spHoldPose(p, spSitting ? 60 : 120);
    spSitting = false; spSitReq = false;
    spWalkReq = true;
  }
}
static void spStop() {
  spWalkReq = false; spMoveUntil = 0;
  if (spMode == SP_WALK) { float p[12]; spStandPose(p); spHoldPose(p, 150); }
}
// legacy API: +1 forward, -1 back, 0 stop
void legsWalk(int dir) {
  if (dir == 0) { spStop(); return; }
  spStartMove(dir > 0 ? 1 : -1, 0, 0, 0);
}
static float spTurnRate() {                                 // deg/s the body turns in place (matches the MuJoCo results)
  return spTurnSize / ((spGait ? 0.5f : 0.75f) * spCycle);
}
static void spTurnBy(float deg) {                           // voice: turn about this many degrees, then stop
  float sec = fabsf(deg) / spTurnRate() * 1.1f + spCycle * 0.5f;
  spStartMove(0, deg > 0 ? 1 : -1, spTurnSize, (uint32_t)(sec * 1000));
}

// ---------- walking ----------
static void spWalkTargets(float dt) {
  bool trot = spGait == 1;
  const float* ord = trot ? SP_ORDER_T : SP_ORDER_C;
  float SF = trot ? 0.5f : 0.25f, lift = trot ? SP_LIFT_TROT : spLift;
  spPhase += dt / spCycle; if (spPhase >= 1) spPhase -= 1;
  float rate = dt / (spCycle * 0.5f);
  spCurX += constrain(spMoveX - spCurX, -rate, rate); spCurTurn += constrain(spTurnDir - spCurTurn, -rate, rate);
  float step = spStep;
  if (fabsf(spCurX) > 0.01f && fabsf(spCurTurn) > 0.01f) step = min(spStep, 40.0f);
  float sx = 0, sy = 0;
  if (!trot) {                                              // creep: lean away from the lifted leg
    for (int L = 0; L < 4; L++) {
      float p = fmodf(spPhase - ord[L] + 1.0f, 1.0f);
      float d = fmodf(p - 0.125f + 1.5f, 1.0f) - 0.5f;
      float w = fabsf(d) < 0.25f ? powf(cosf(PI * d / 0.5f), 2) : 0;
      sx += w * cosf(radians(SP_LEGA[L])); sy += w * sinf(radians(SP_LEGA[L]));
    }
    sx *= spSway; sy *= spSway;
  }
  for (int L = 0; L < 4; L++) {
    float p = fmodf(spPhase - ord[L] + 1.0f, 1.0f), k, dz = 0, out = 0;
    if (p < SF) { float s = p / SF; k = s - 0.5f; dz = lift * sinf(PI * s); out = SP_OUT * sinf(PI * s); }
    else        { float s = (p - SF) / (1 - SF); k = 0.5f - s; }
    float t = radians(SP_LEGA[L]);
    float P0x, P0y; spFootHome(L, P0x, P0y);
    float phi = radians(spTurnDeg) * spCurTurn * k;
    float dx = step * spCurX * k + (cosf(phi) - 1) * P0x - sinf(phi) * P0y + sx + out * cosf(t);
    float dy = sinf(phi) * P0x + (cosf(phi) - 1) * P0y + sy + out * sinf(t);
    spLegTo(L, dx, dy, dz, &spGoal[L * 3]);
  }
}

void legsBegin() {                                          // call AFTER armsBegin()
  spLoad();
  float r, h; spFk(SP_STAND_FEMUR, SP_STAND_TIBIA, r, h); spNU = SP_FU + r; spNW = SP_FW + h;
  for (int i = 0; i < 12; i++) { spCur[i] = spGoal[i] = 0; spSent[i] = -999; }
  legsOn = true;                                            // always center at boot (ignores the old biped "limp" setting)
  spLastCmd = millis();
  if (!pcaFound) { Serial.println("Spider legs: no PCA9685 found (SDA 17 / SCL 18)"); return; }
  Serial.println("Spider legs: PCA9685 found, centering channels 0-11");
  for (int i = 0; i < 12; i++) { spWrite(i, 0); spSent[i] = 0; delay(120); }   // one at a time = no power spike
  spMode = SP_HOLD;
}

void legsUpdate() {                                         // call every loop()
  if (!pcaFound) return;
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last < 20) return;
  float dt = (now - last) / 1000.0f;
  last = now;
  if (dt > 0.1f) dt = 0.1f;                                 // v18.1: a slow loop (talking, drawing) slows him a bit instead of almost stopping him

  // heat guard: work warms the servos up, resting limp cools them down
  if (spMode == SP_WALK) spHeat += dt * (spGait ? (spCycle < 0.95f ? 3.0f : 1.5f) : 1.0f);
  else if (spMode == SP_HOLD) spHeat += dt * 0.3f;
  else spHeat -= dt;
  spHeat = constrain(spHeat, 0.0f, SP_HEAT_MAX);
  if (!spResting && spHeat >= SP_HEAT_MAX) { spResting = true; Serial.println("Legs too warm: sitting down to cool"); legsSit(); }
  if (spResting && spHeat <= SP_HEAT_OK) { spResting = false; Serial.println("Legs cooled down"); }
  if (spMode == SP_HOLD && spStoodUp && !spWalkReq && !spSitReq && (int32_t)(now - spLastCmd) > 60000) legsSit();   // stood still a minute: sit and rest

  if (spMoveUntil && (int32_t)(now - spMoveUntil) >= 0) spStop();
  if (spMode == SP_LIMP || !legsOn) return;

  float maxStep;
  if (spMode == SP_WALK) { spWalkTargets(dt); maxStep = 600 * dt; spLastCmd = now; }
  else maxStep = spSlew * dt;

  float worst = 0;
  for (int i = 0; i < 12; i++) {
    float g = spGoal[i];
    if (i == spTestCh) {                                    // "test": +15 deg and back
      uint32_t t = now - spTestStart;
      if (t < 2400) g += 15 * (t < 600 ? t / 600.0f : t < 1800 ? 1 : (2400 - t) / 600.0f);
      else spTestCh = -1;
    }
    float d = constrain(g - spCur[i], -maxStep, maxStep);
    spCur[i] += d;
    worst = max(worst, fabsf(g - spCur[i]));
    if (fabsf(spCur[i] - spSent[i]) > 0.2f) { spWrite(i, spCur[i]); spSent[i] = spCur[i]; }
  }
  if (spMode == SP_HOLD && worst < 0.5f) {                  // pose reached
    if (spWalkReq) { spWalkReq = false; spMode = SP_WALK; spPhase = 0; spCurX = spCurTurn = 0; }
    else if (spSitReq) { spSitReq = false; spSitting = true; spMode = SP_LIMP; spAllOff(); }
  }
}

// ---------- one command handler for the web page and the Serial Monitor ----------
static String spState() {
  String j = "{\"trim\":[";
  for (int i = 0; i < 12; i++) j += String(spTrim[i], 1) + (i < 11 ? "," : "");
  j += "],\"dir\":[";
  for (int i = 0; i < 12; i++) j += String(spDir[i]) + (i < 11 ? "," : "");
  j += "],\"heat\":" + String((int)(spHeat * 100 / SP_HEAT_MAX)) + ",\"resting\":" + (spResting ? "true" : "false");
  j += ",\"gait\":\"" + String(spGait ? "trot" : "creep") + "\",\"stance\":\"" + String(spSplay > 0 ? "spider" : "normal") + "\"";
  j += ",\"step\":" + String((int)spStep) + ",\"cycle\":" + String(spCycle, 2);
  j += ",\"mode\":\"" + String(spMode == SP_WALK ? "walking" : spMode == SP_LIMP ? (spSitting ? "sitting" : "limp") : "standing") + "\"}";
  return j;
}
String legsCmd(String line) {
  line.trim();
  int sp = line.indexOf(' ');
  String cmd = sp < 0 ? line : line.substring(0, sp), arg = sp < 0 ? "" : line.substring(sp + 1);
  arg.trim();
  if (cmd == "state") return spState();
  spLastCmd = millis();
  if (!pcaFound) return "no legs found (needs the PCA9685 on SDA 17 / SCL 18)";
  bool moves = cmd == "stand" || cmd == "center" || cmd == "walk" || cmd == "forward" || cmd == "back" ||
               cmd == "left" || cmd == "right" || cmd == "veerleft" || cmd == "veerright";
  if (batCrit && moves) return "battery almost empty: charge me first";
  if (spResting && moves) return "resting to cool down: heat " + String((int)(spHeat * 100 / SP_HEAT_MAX)) + "%, can move again at 35%";
  if (cmd == "center") { spWalkReq = false; spMoveUntil = 0; float p[12] = {0}; spHoldPose(p, 90); spSitting = false; spLastCmd = millis(); return "center (all servos at 90 + trim)"; }
  if (cmd == "show") {
    String s;
    for (int i = 0; i < 12; i++) s += "ch " + String(i) + " " + SP_LEGN[i / 3] + " " + SP_JN[i % 3] + "  dir " + String(spDir[i]) + "  trim " + String(spTrim[i], 1) + "\n";
    return s;
  }
  if (cmd == "trim") {
    int s2 = arg.indexOf(' '); int ch = arg.substring(0, s2).toInt(); float d = arg.substring(s2 + 1).toFloat();
    if (ch < 0 || ch > 11) return "trim CH DEG";
    spTrim[ch] = constrain(d, -30.0f, 30.0f); spSent[ch] = -999; spSave();
    return "ch " + String(ch) + " trim " + String(spTrim[ch], 1) + " (saved)";
  }
  if (cmd == "dir") {
    int ch = arg.toInt(); if (ch < 0 || ch > 11) return "dir CH";
    spDir[ch] = -spDir[ch]; spSent[ch] = -999; spSave();
    return "ch " + String(ch) + " direction flipped (saved)";
  }
  if (cmd == "test") {
    int ch = arg.toInt(); if (ch < 0 || ch > 11) return "test CH";
    if (spMode == SP_LIMP) { float p[12]; memcpy(p, spCur, sizeof p); spHoldPose(p, 120); }
    spTestCh = ch; spTestStart = millis(); spLastCmd = millis();
    const char* want[3] = {"FORWARD (toward the screen)", "UP", "IN toward the body"};
    return "ch " + String(ch) + " should move " + want[ch % 3] + ". Wrong way? press Flip.";
  }
  if (cmd == "stand") { legsStand(); return "standing"; }
  if (cmd == "sit") { legsSit(); return "sitting (servos go limp once he's down)"; }
  if (cmd == "walk" || cmd == "forward") { spStartMove(1, 0, 0, 0); return spGait ? "trotting forward" : "walking forward"; }
  if (cmd == "back") { spStartMove(-1, 0, 0, 0); return "walking backward"; }
  if (cmd == "left")  { spStartMove(0, 1, spTurnSize, 0); return "turning left"; }
  if (cmd == "right") { spStartMove(0, -1, spTurnSize, 0); return "turning right"; }
  if (cmd == "veerleft")  { spStartMove(1, 1, 10, 0); return "forward + left"; }
  if (cmd == "veerright") { spStartMove(1, -1, 10, 0); return "forward + right"; }
  if (cmd == "stop") { spStop(); return "stopped"; }
  if (cmd == "off") { legsSetOn(false); legsOn = true; return "servos limp"; }
  if (cmd == "gait") {
    spStop();
    spGait = arg.equalsIgnoreCase("trot") ? 1 : 0;
    spCycle = spGait ? 1.2f : 2.0f;
    return spGait ? "gait: TROT (diagonal pairs, faster)" : "gait: CREEP (one foot at a time, steadiest)";
  }
  if (cmd == "stance") {
    bool was = spMode != SP_LIMP;
    spStop();
    spSplay = arg == "spider" ? 25 : 0;
    if (spSplay == 0) spStep = min(spStep, 55.0f);
    if (was) legsStand();
    return spSplay ? "stance: SPIDER (hips do the stepping, steps up to 80 mm)" : "stance: normal (steps up to 55 mm)";
  }
  if (cmd == "speed") {
    if (arg == "slow") spCycle = spGait ? 1.6f : 3.0f;
    else if (arg == "normal") spCycle = spGait ? 1.2f : 2.0f;
    else if (arg == "fast") spCycle = spGait ? 1.0f : 1.5f;
    else if (arg == "turbo") { if (!spGait) return "turbo is for trot: press trot first"; spCycle = 0.85f; spStep = 55; }
    else spCycle = constrain(arg.toFloat(), 0.8f, 6.0f);
    return "cycle " + String(spCycle, 2) + " s";
  }
  if (cmd == "step") { spStep = constrain(arg.toFloat(), 20.0f, spSplay > 0 ? 80.0f : 55.0f); return "step " + String((int)spStep) + " mm"; }
  if (cmd == "turnsize") {
    if (arg == "small") spTurnSize = 20; else if (arg == "medium") spTurnSize = 30; else if (arg == "big") spTurnSize = 35;
    else spTurnSize = constrain(arg.toFloat(), 10.0f, 35.0f);
    if (spMode == SP_WALK && fabsf(spMoveX) < 0.01f) spTurnDeg = spTurnSize;
    return "turn " + String((int)spTurnSize) + " deg per step";
  }
  if (cmd == "heat") return "heat " + String((int)(spHeat * 100 / SP_HEAT_MAX)) + "%" + (spResting ? " (resting)" : "");
  if (cmd == "help") return "center | show | trim CH DEG | dir CH | test CH | stand | sit | walk | back | left | right | veerleft | veerright | stop | off | gait creep/trot | stance normal/spider | speed slow/normal/fast/turbo | step MM | turnsize small/medium/big | heat";
  return "? " + line;
}
// old API names (kept so nothing else breaks)
String legsNudge(int ch, int d) { if (ch < 0 || ch > 11) return ""; return legsCmd("trim " + String(ch) + " " + String(spTrim[ch] + d, 1)); }
String legsRaw(int, float) { return "not used on the spider"; }
void legsTrimReset() { for (int i = 0; i < 12; i++) { spTrim[i] = 0; spSent[i] = -999; } spSave(); }

// ---------- voice / chat commands: returns true if handled ----------
bool legsCommand(const String& l, String& reply, Mood& m) {
  bool walk = l == "walk" || l == "walk forward" || l == "walk forwards" || l == "start walking" || l == "go forward" || l == "come here";
  bool back = l == "walk back" || l == "walk backward" || l == "walk backwards" || l == "back up" || l == "go back";
  bool run = l == "run" || l == "go fast" || l == "hurry" || l == "walk fast" || l == "hurry up";
  bool slow = l == "walk slowly" || l == "walk slow" || l == "slow down";
  bool tl = l == "turn left", tr = l == "turn right", ta = l == "turn around" || l == "spin around" || l == "spin";
  bool stopw = l == "stop walking" || l == "stand still" || l == "freeze";
  bool stand = l == "stand" || l == "stand up" || l == "get up";
  bool sit = l == "sit" || l == "sit down" || l == "lie down" || l == "rest";
  if (!(walk || back || run || slow || tl || tr || ta || stopw || stand || sit)) return false;
  if (!pcaFound) { reply = "I can't find my legs yet."; m = CONFUSED; return true; }
  if (spResting && !(stopw || sit)) { reply = "My legs are tired, let me rest a minute."; m = SLEEPY; return true; }
  if (batCrit && !(stopw || sit)) { reply = "My battery is almost empty. Please charge me first."; m = SLEEPY; return true; }
  if (walk) { spStartMove(1, 0, 0, l == "come here" ? 6000 : 0); reply = "Here I go!"; m = HAPPY; }
  else if (back) { spStartMove(-1, 0, 0, 0); reply = "Backing up!"; m = SURPRISED; }
  else if (run) { spStop(); spGait = 1; spCycle = 1.0f; spSplay = 25; spStep = 70; spStartMove(1, 0, 0, 0); reply = "Spider sprint!"; m = STARS; }
  else if (slow) { spStop(); spGait = 0; spCycle = 2.0f; spSplay = 0; spStep = min(spStep, 48.0f); spStartMove(1, 0, 0, 0); reply = "Nice and slow."; m = NORMAL; }
  else if (tl) { spTurnBy(90); reply = "Turning left!"; m = HAPPY; }
  else if (tr) { spTurnBy(-90); reply = "Turning right!"; m = HAPPY; }
  else if (ta) { spTurnBy(180); reply = "Spinning around!"; m = STARS; }
  else if (stopw) { spStop(); reply = "Okay, stopping."; m = NORMAL; }
  else if (stand) { legsStand(); reply = "Standing up!"; m = COOL; }
  else { legsSit(); reply = "Sitting down."; m = SLEEPY; }
  return true;
}
// AI tag: [walk: forward|back|left|right|around|fast|slow|stop]
void legsWalkTag(String v) {
  v.toLowerCase();
  if (v.indexOf("stop") >= 0) spStop();
  else if (v.indexOf("back") >= 0) spStartMove(-1, 0, 0, 0);
  else if (v.indexOf("around") >= 0) spTurnBy(180);
  else if (v.indexOf("left") >= 0) spTurnBy(90);
  else if (v.indexOf("right") >= 0) spTurnBy(-90);
  else if (v.indexOf("fast") >= 0 || v.indexOf("run") >= 0) { String r; Mood m; legsCommand("run", r, m); }
  else if (v.indexOf("slow") >= 0) { String r; Mood m; legsCommand("walk slowly", r, m); }
  else spStartMove(1, 0, 0, 0);
}

// Serial Monitor (Newline): any command above, e.g.  stand | walk | left | gait trot | trim 4 2.5
void legsSerial() {
  static bool tmo = false;
  if (!tmo) { Serial.setTimeout(30); tmo = true; }
  if (!Serial.available()) return;
  String c = Serial.readStringUntil('\n');
  c.trim();
  if (c.length()) Serial.println(legsCmd(c));
}

#else   // ESP32-C6: no legs, empty stubs so the rest of the code still compiles
bool legsOn = false;
bool legsAvailable() { return false; }
void legsBegin() {}
void legsUpdate() {}
void legsSerial() {}
void legsStand() {}
void legsSit() {}
void legsCrouch() {}
void legsWalk(int) {}
bool legsIsWalking() { return false; }
void legsSetOn(bool) {}
void legsSetJoint(int, float) {}
String legsRaw(int, float) { return ""; }
String legsNudge(int, int) { return ""; }
void legsTrimReset() {}
String legsCmd(String) { return "no legs on this board"; }
void legsWalkTag(String) {}
bool legsCommand(const String&, String&, Mood&) { return false; }
#endif

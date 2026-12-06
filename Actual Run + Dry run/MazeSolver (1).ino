// =============================================================================
//  MESHMERIZE - LINE MAZE SOLVER   (ESP32 + ARC-16 IR array + LSM6DSO gyro)
//
//  Dry run   : follow the white line, at every junction apply the LSRB rule
//              (Left > Straight > Right > Back), record the turns, shorten the
//              path whenever a dead end (U-turn) is recorded.
//  Actual run: replay the shortened path at higher speed.
//  Stop at the white END box, red LED on.
//
//  Onboard button (GPIO0 / BOOT) - works without WiFi:
//     short press = next step (calibrate -> dry run -> actual run)
//     long press (1.2 s) = back to calibrate,  press while running = STOP
//     a step only counts as done when it completes, so a restart repeats it
//     calibration + learned path are saved to flash (survive power cycles)
//
//  !! COMPETITION: set WIFI_DEBUG to 0 (WiFi devices must be OFF at the arena) !!
//
//  CALIBRATE FIRST (see "TUNING" below): ticksPerMm, advanceMm, YAW_SIGN,
//  LINE_IS_HIGH, SENSOR_REVERSED, INVERT_L/R.
// =============================================================================

// ------------------------------ USER SETTINGS --------------------------------
#define WIFI_DEBUG      1      // 1 = WiFi AP + dashboard telemetry, 0 = WiFi completely off
#define USE_ARC16_LIB   1      // 1 = ARC16 library, 0 = built-in MUX reader (fallback)
#define LINE_IS_HIGH    1      // 1 = white line reads HIGH, 0 = white reads LOW (inverts)
#define SENSOR_REVERSED 0      // 1 if sensor 0 is on the RIGHT side of the robot
#define YAW_SIGN        1      // +1 / -1 so that turning LEFT makes yaw INCREASE
#define INVERT_L        false  // flip if the left wheel runs backwards on forward
#define INVERT_R        false  // flip if the right wheel runs backwards on forward

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#if WIFI_DEBUG
  #include <WiFi.h>
  #include <WebSocketsServer.h>
#endif
#if USE_ARC16_LIB
  #include <ARC16.h>
#endif

// ---------------------------------- PINS -------------------------------------
#define PIN_MUX_S0 5
#define PIN_MUX_S1 18
#define PIN_MUX_S2 19
#define PIN_MUX_S3 23
#define PIN_ARC16_SIG 33
#define PIN_MUX_EN 13
#define PIN_ENC_L_A 39
#define PIN_ENC_L_B 36
#define PIN_ENC_R_A 34
#define PIN_ENC_R_B 35
#define PIN_PWMA 14
#define PIN_AIN1 26
#define PIN_AIN2 27
#define PIN_PWMB 32
#define PIN_BIN1 25
#define PIN_BIN2 17
#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 22
#define PIN_LED 4      // red END LED (check this is the red one on your board)
#define PIN_BTN 0      // onboard BOOT button = start switch

// -------------------------- TUNING (live: "set <name> <value>") --------------
float Kp = 0.025f, Ki = 0.0f, Kd = 0.18f;   // line PID (Kd acts per 10 ms, same scale as the dashboard slider)
int   drySpeed = 120;      // PWM during dry run   (dashboard slider "Base PWM")
int   runSpeed = 150;      // PWM during actual run ("set fast <n>")
float advanceMm = 140.0f;  // MEASURE: wheel axle -> OUTER (wing) sensors, + 15 mm (half the line). "set adv"
float ticksPerMm = 6.0f;   // encoder ticks per mm. ROLL ROBOT 500 mm BY HAND, read EncL/EncR, divide ("set tpm")

// --------------------------- FIXED CONSTANTS ---------------------------------
#define THRESH     500     // normalised value above which a sensor sees white
#define END_COUNT  14      // >= this many sensors white => white END box
#define LATCH_MM   30      // keep latching wing sensors this far after the first wing sees a branch (skewed entry)
#define SAMPLE_MM  40      // distance after wings see a branch at which "straight?" and "END box?" are tested
#define DEAD_MM    30      // distance driven with NO white under any sensor before it counts as a dead end
#define TURN_TOL_DEG 10.0f // a pivot turn may stop this close to the target; line PID does the rest
#define PWM_LIMIT  255     // cap motor duty. 3S (11.1 V) on a 6 V motor: use ~140
#define BLANK_MM   30      // ignore junctions / dead ends this far after a manoeuvre
#define HEAD_KP    3.0f    // gyro heading hold while crossing a junction (PWM per degree)
#define TURN_KP    2.0f    // pivot turn: PWM per degree of remaining angle
#define TURN_MIN   70      // pivot PWM limits
#define TURN_MAX   150
#define CAL_SPEED  80      // pivot PWM while calibrating

// ---------------------------------- GLOBALS ----------------------------------
int   calMin[16], calMax[16], raw[16], normValues[16];
float lineErr = 0;                       // line position error, 0 = centred (+-7500)
int   activeCnt = 0;                     // sensors currently seeing white
bool  leftWing, rightWing, centerOn;     // branch left / right, line under centre

volatile long ticksL = 0, ticksR = 0;    // encoder counts
volatile uint8_t prevL = 0, prevR = 0;
DRAM_ATTR const int8_t QEM[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};

float yaw = 0, rate = 0, gyroBias = 0;   // deg, deg/s (+ = left turn)
unsigned long lastUs = 0;
bool  imuOk = false;
uint8_t imuAddr = 0x6A;

int   pwmL = 0, pwmR = 0;                // last motor commands (telemetry)
float steerOut = 0;

char  path[256] = "";                     // learned path: L S R B
int   pathLen = 0, pathIdx = 0;

const char* stateName = "IDLE";
const char* modeName  = "-";
bool  fL = false, fS = false, fR = false;  // last junction: left / straight / right found
char  lastDec = '-';
float elapsed = 0;
volatile int  cmdReq = 0;                // 1 cal, 2 dry, 3 run, 4 gyro re-zero
volatile bool stopReq = false;
bool  running = false;
int   stage = 0;                         // button sequence: 0 calibrate, 1 dry run, 2 actual run
bool  wsUp = false;
unsigned long runStart = 0;

Preferences prefs;
#if USE_ARC16_LIB
ARC16 sensors;
#endif
#if WIFI_DEBUG
WebSocketsServer webSocket = WebSocketsServer(9000);
#endif

// ------------------------------- ENCODER ISRs --------------------------------
void IRAM_ATTR isrLeft() {
  uint8_t c = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
  ticksL += QEM[(prevL << 2) | c]; prevL = c;
}
void IRAM_ATTR isrRight() {
  uint8_t c = (digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B);
  ticksR += QEM[(prevR << 2) | c]; prevR = c;
}

// ------------------------------- LOW-LEVEL I/O -------------------------------
// Drive both motors, -255..255 (positive = forward). 0,0 = brake.
void motors(int l, int r) {
  l = constrain(l, -PWM_LIMIT, PWM_LIMIT); r = constrain(r, -PWM_LIMIT, PWM_LIMIT);
  pwmL = l; pwmR = r;
  if (INVERT_L) l = -l;
  if (INVERT_R) r = -r;
  // both inputs HIGH = brake (explicit, works on TB6612 and similar), otherwise direction by sign
  digitalWrite(PIN_AIN1, l >= 0); digitalWrite(PIN_AIN2, l <= 0); analogWrite(PIN_PWMA, abs(l));
  digitalWrite(PIN_BIN1, r >= 0); digitalWrite(PIN_BIN2, r <= 0); analogWrite(PIN_PWMB, abs(r));
}

// Raw 0..1023 reading of all 16 sensors.
void readRaw(int* r) {
#if USE_ARC16_LIB
  sensors.read(r);
#else
  const int sel[4] = {PIN_MUX_S0, PIN_MUX_S1, PIN_MUX_S2, PIN_MUX_S3};
  for (int ch = 0; ch < 16; ch++) {
    for (int b = 0; b < 4; b++) digitalWrite(sel[b], (ch >> b) & 1);
    delayMicroseconds(10);
    analogRead(PIN_ARC16_SIG);              // discard (settling)
    r[ch] = analogRead(PIN_ARC16_SIG);
  }
#endif
}

int16_t gyroRaw() {                         // gyro Z, register 0x26/0x27
  Wire.beginTransmission(imuAddr); Wire.write(0x26); Wire.endTransmission(false);
  Wire.requestFrom(imuAddr, (uint8_t)2);
  if (Wire.available() < 2) return 0;
  uint8_t lo = Wire.read(), hi = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

// Find the LSM6DS-family IMU at 0x6A / 0x6B and set gyro to 833 Hz, 2000 dps.
void initIMU() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL); Wire.setClock(100000); delay(20);
  auto wr = [](uint8_t reg, uint8_t val) {
    Wire.beginTransmission(imuAddr); Wire.write(reg); Wire.write(val); Wire.endTransmission();
  };
  for (uint8_t a = 0x6A; a <= 0x6B && !imuOk; a++) {
    imuAddr = a;
    Wire.beginTransmission(a); Wire.write(0x0F); Wire.endTransmission(false);   // WHO_AM_I
    Wire.requestFrom(a, (uint8_t)1);
    uint8_t who = Wire.available() ? Wire.read() : 0;
    imuOk = (who == 0x69 || who == 0x6A || who == 0x6B || who == 0x6C || who == 0x70);
  }
  if (!imuOk) return;
  wr(0x12, 0x01); delay(20);     // software reset
  wr(0x12, 0x44);                // BDU + auto-increment
  wr(0x11, 0x7C);                // gyro 833 Hz, 2000 dps
  delay(50); Wire.setClock(400000);
}

// Measure gyro offset (robot must be STILL) and zero the yaw.
void biasGyro() {
  long sum = 0;
  for (int i = 0; i < 500; i++) {
    sum += gyroRaw(); delay(2);
#if WIFI_DEBUG
    if (wsUp && i % 50 == 0) webSocket.loop();
#endif
  }
  gyroBias = sum / 500.0f; yaw = 0; lastUs = micros();
}

void msg(const char* s) {
  Serial.println(s);
#if WIFI_DEBUG
  webSocket.broadcastTXT(s);
#endif
}

// ---------------------- SENSE EVERYTHING (call in every loop) ----------------
// Updates: yaw, normalised IR, line error, wing/centre flags, button, telemetry.
void service() {
#if WIFI_DEBUG
  webSocket.loop();
#endif

  // --- gyro: integrate yaw (degrees, + = turning left) ---
  if (imuOk) {
    unsigned long now = micros();
    float dt = (now - lastUs) * 1e-6f; lastUs = now;
    rate = YAW_SIGN * ((gyroRaw() - gyroBias) * 0.070f);   // 70 mdps/LSB at 2000 dps
    if (fabsf(rate) < 0.15f) rate = 0;                     // noise dead-band
    yaw += rate * dt;
  }

  // --- IR array: calibrate to 0..1023, weighted line position, branch flags ---
  readRaw(raw);
  long wSum = 0, tSum = 0; int aL = 0, aR = 0, aC = 0; activeCnt = 0;
  for (int i = 0; i < 16; i++) {
    int j = SENSOR_REVERSED ? 15 - i : i;                  // j = position left(0) -> right(15)
    int v = 0;
    if (calMax[i] - calMin[i] > 50) {
      v = map(constrain(raw[i], calMin[i], calMax[i]), calMin[i], calMax[i], 0, 1023);
      if (!LINE_IS_HIGH) v = 1023 - v;
    }
    if (v < 150) v = 0;                                    // ignore noise
    normValues[j] = v;
    wSum += (long)j * 1000L * v; tSum += v;
    if (v > THRESH) {
      activeCnt++;
      if (j <= 2) aL++; else if (j >= 13) aR++; else if (j >= 6 && j <= 9) aC++;
    }
  }
  leftWing = aL >= 2; rightWing = aR >= 2; centerOn = aC >= 2;
  if (tSum > 300) lineErr = (float)wSum / tSum - 7500.0f;  // if line lost: keep last error

  if (running) elapsed = (millis() - runStart) / 1000.0f;

  // --- onboard button -------------------------------------------------------
  // short press = next step (cal -> dry -> run), long press (1.2 s) = back to calibrate,
  // press while running = STOP. 'stage' only advances when a step COMPLETES, so after a
  // stopped (restarted) run the same step is repeated.
  static bool wasDown = false, longDone = false; static unsigned long tDown = 0;
  bool down = (digitalRead(PIN_BTN) == LOW);
  if (down && !wasDown) { tDown = millis(); longDone = false; if (running) { stopReq = true; longDone = true; } }
  if (down && !longDone && !running && millis() - tDown > 1200) { longDone = true; stage = 0; cmdReq = 1; }
  if (!down && wasDown && !longDone && !running && millis() - tDown > 40) cmdReq = (stage == 0) ? 1 : (stage == 1) ? 2 : 3;
  wasDown = down;

  // --- telemetry to dashboard (10 Hz) ---
#if WIFI_DEBUG
  static unsigned long tTel = 0;
  if (millis() - tTel >= 80) {
    tTel = millis();
    long eL = ticksL, eR = ticksR;
    char j[768];
    int n = snprintf(j, sizeof(j),
      "{\"tel\":{\"err\":%.0f,\"str\":%.0f,\"pL\":%d,\"pR\":%d,\"yaw\":%.1f,\"rz\":%.1f,\"imu\":%d,\"eL\":%ld,\"eR\":%ld,"
      "\"st\":\"%s\",\"md\":\"%s\",\"fl\":\"%c%c%c\",\"dec\":\"%c\",\"pi\":%d,\"t\":%.1f,\"path\":\"%s\",\"ir\":[",
      lineErr, steerOut, pwmL, pwmR, yaw, rate, imuOk ? 1 : 0, eL, eR,
      stateName, modeName, fL ? 'L' : '.', fS ? 'S' : '.', fR ? 'R' : '.', lastDec, pathIdx, elapsed, path);
    for (int i = 0; i < 16; i++)
      n += snprintf(j + n, sizeof(j) - n, "%d%s", normValues[i], (i < 15) ? "," : "]}}");
    webSocket.broadcastTXT(j);
  }
#endif
}

// ------------------------------- GYRO PIVOT TURN -----------------------------
// deg > 0 = turn LEFT, deg < 0 = turn RIGHT. Slows down as it nears the target.
void turnDeg(float deg) {
  float target = yaw + deg;
  unsigned long t0 = millis();
  bool arrived = false;
  while (millis() - t0 < 3000 && !stopReq) {
    service();
    float err = target - yaw;
    if (fabsf(err) < TURN_TOL_DEG) { arrived = true; break; }       // close enough: line PID finishes it
    int spd = constrain((int)(fabsf(err) * TURN_KP), TURN_MIN, TURN_MAX)
              + (int)((millis() - t0) / 8);                         // +1 PWM per 8 ms: beats static friction
    if (err > 0) motors(-spd, spd); else motors(spd, -spd);         // left: left wheel back
  }
  motors(0, 0); delay(40);
  if (!arrived && !stopReq) msg("[ERR] turn timed out - check TURN_MIN / battery");
}

// ------------------------------- CALIBRATION ---------------------------------
// Robot sits on the line, pivots +-50 deg so every sensor sees white AND black.
void calibrate() {
  if (!imuOk) { msg("[ERR] IMU not found - cannot calibrate"); return; }
  running = true; stopReq = false; stateName = "CALIBRATE";
  msg("[RUN] CALIBRATING - robot pivots left/right, keep the array over the line, hold still 1 s first");
  motors(0, 0); delay(1200); biasGyro();                // let the chassis settle after the button, then zero gyro
  for (int i = 0; i < 16; i++) { calMin[i] = 1023; calMax[i] = 0; }
  const float sweep[3] = {50, -50, 0};
  float y0 = yaw;
  for (int k = 0; k < 3 && !stopReq; k++) {
    unsigned long t0 = millis();
    while (fabsf(y0 + sweep[k] - yaw) > 3 && millis() - t0 < 3000 && !stopReq) {
      service();
      for (int i = 0; i < 16; i++) { calMin[i] = min(calMin[i], raw[i]); calMax[i] = max(calMax[i], raw[i]); }
      if (y0 + sweep[k] - yaw > 0) motors(-CAL_SPEED, CAL_SPEED); else motors(CAL_SPEED, -CAL_SPEED);
    }
  }
  motors(0, 0); running = false; cmdReq = 0; stateName = "READY";
  if (!stopReq) {
    prefs.putBytes("cmin", calMin, sizeof(calMin)); prefs.putBytes("cmax", calMax, sizeof(calMax));   // survive brown-outs
    stage = 1;
    msg("[OK] Calibration done and saved");
  }
}

// ------------------------------- THE MAZE RUN --------------------------------
// actual = false : dry run (explore with LSRB and learn the path)
// actual = true  : replay the learned (shortened) path
void mazeRun(bool actual) {
  if (!imuOk) { msg("[ERR] IMU not found - cannot turn accurately"); return; }
  if (actual && pathLen == 0) { msg("[ERR] no stored path - do the dry run first"); return; }

  running = true; stopReq = false; runStart = millis(); elapsed = 0;
  digitalWrite(PIN_LED, LOW);
  modeName = actual ? "ACTUAL" : "DRY";
  stateName = "FOLLOW";
  msg(actual ? "[RUN] ACTUAL run started - replaying stored path" : "[RUN] DRY run started - exploring with LSRB");
  int  base = actual ? runSpeed : drySpeed;
  if (!actual) { pathLen = 0; path[0] = 0; prefs.remove("path"); }   // fresh dry run: forget any old path
  pathIdx = 0; fL = fS = fR = false; lastDec = '-';

  bool  finished = false;
  long  lsL = 0, lsR = 0; bool wasLost = false;       // where the white disappeared
  float prevErr = lineErr, integ = 0;
  unsigned long tPrev = micros();
  long  bL = ticksL, bR = ticksR;                       // reference for "blanking" distance

  while (!stopReq) {
    service();

    // ---------- 1. EVENT DETECTION: junction (branch seen) or dead end ----------
    if (activeCnt > 0) wasLost = false;
    else if (!wasLost) { wasLost = true; lsL = ticksL; lsR = ticksR; }
    bool blanked  = (labs(ticksL - bL) + labs(ticksR - bR)) / 2.0f < BLANK_MM * ticksPerMm;
    bool deadEnd  = wasLost && !blanked &&               // no white for DEAD_MM of travel: line ended
                    (labs(ticksL - lsL) + labs(ticksR - lsR)) / 2.0f >= DEAD_MM * ticksPerMm;
    bool junction = (leftWing || rightWing) && !blanked;

    if (junction || deadEnd) {
      bool L = leftWing, R = rightWing, S = false;

      if (junction) {
        // Roll forward (heading held by gyro) until the wheel axle is over the junction.
        // - first LATCH_MM : keep OR-ing wing sensors (both wings may not fire together)
        // - at SAMPLE_MM   : sample "line straight ahead?" and "white END box?"
        stateName = "JUNCTION";
        long sL = ticksL, sR = ticksR; float h0 = yaw;
        bool sampled = false, ended = false;
        float sampleAt = min((float)SAMPLE_MM, advanceMm) * ticksPerMm;   // never later than the end of the roll
        while (!stopReq) {
          service();
          float d = (labs(ticksL - sL) + labs(ticksR - sR)) / 2.0f;
          if (d < LATCH_MM * ticksPerMm) { L |= leftWing; R |= rightWing; }
          if (!sampled && d >= sampleAt) {
            sampled = true; S = centerOn;
            ended = (activeCnt >= END_COUNT);           // everything white = END box
            if (ended) break;
          }
          if (d >= advanceMm * ticksPerMm) break;
          float h = yaw - h0;                           // drifted left -> steer right
          motors(base + HEAD_KP * h, base - HEAD_KP * h);
        }
        if (!sampled) S = centerOn;

        if (ended) {                                    // ---- reached the END box ----
          motors(0, 0); digitalWrite(PIN_LED, HIGH);
          stateName = "END"; finished = true;
          if (!actual) { prefs.putString("path", path); stage = 2; }   // survive a reboot between runs
          { char b[340]; snprintf(b, sizeof(b), "[END] white box reached in %.1fs  final path=%s", elapsed, path); msg(b); }
          break;
        }
        if (stopReq) break;
      }

      // ---------- 2. DECISION ----------
      char turn;
      if (actual && junction) turn = (pathIdx < pathLen) ? path[pathIdx++] : 'S';   // replay
      else turn = L ? 'L' : (S ? 'S' : (R ? 'R' : 'B'));   // LSRB: left, straight, right, back
      fL = L; fS = S; fR = R; lastDec = turn;
      { char b[340]; snprintf(b, sizeof(b), "[J] L=%d S=%d R=%d -> %c   path-before=%s", L, S, R, turn, path); msg(b); }

      // ---------- 3. TURN (gyro) ----------
      if (turn != 'S') {
        stateName = "TURN"; motors(0, 0); delay(40);
        if (turn == 'L') turnDeg(90); else if (turn == 'R') turnDeg(-90); else turnDeg(180);
      }

      // ---------- 4. LEARN + SHORTEN PATH (dry run only) ----------
      if (!actual && pathLen < 250) {
        path[pathLen++] = turn;
        // Whenever the path ends in  x B y  (a dead-end U-turn), replace the three
        // moves by one equivalent move:  LBR=B  LBS=R  RBL=B  SBS=B  SBL=R  LBL=S
        if (pathLen >= 3 && path[pathLen - 2] == 'B') {
          int ang = 0;
          for (int k = 1; k <= 3; k++) {
            char c = path[pathLen - k];
            ang += (c == 'R') ? 90 : (c == 'B') ? 180 : (c == 'L') ? 270 : 0;
          }
          ang %= 360;
          path[pathLen - 3] = (ang == 0) ? 'S' : (ang == 90) ? 'R' : (ang == 180) ? 'B' : 'L';
          pathLen -= 2;
        }
        path[pathLen] = 0;
      }

      // back to line following
      lineErr = 0; prevErr = 0; integ = 0; wasLost = false; tPrev = micros();   // forget stale pre-turn error
      bL = ticksL; bR = ticksR; stateName = "FOLLOW";
      continue;
    }

    // ---------- 5. LINE FOLLOWING (PID on line position) ----------
    unsigned long now = micros();
    float dt = max((now - tPrev) * 1e-6f, 0.0005f); tPrev = now;
    integ = constrain(integ + lineErr * dt, -3000.0f, 3000.0f);
    steerOut = Kp * lineErr + Ki * integ + Kd * (lineErr - prevErr) / (dt * 100.0f);   // derivative per 10 ms
    prevErr = lineErr;
    motors(base + steerOut, base - steerOut);           // line to the right -> left wheel faster
  }

  motors(0, 0);
  if (!finished) {
    stateName = "STOPPED"; msg("[STOP] run stopped before the END box");
    if (!actual) { pathLen = 0; path[0] = 0; }   // incomplete dry run: do not keep a partial path
  }
  running = false; cmdReq = 0;
}

// ------------------------------ DASHBOARD COMMANDS ---------------------------
#if WIFI_DEBUG
void handleCmd(String c) {
  c.trim(); c.toLowerCase();
  if (c == "ping") return;
  char r[400];
  if (c == "cal")                        { cmdReq = 1; snprintf(r, sizeof(r), "[OK] calibrating - robot will pivot"); }
  else if (c == "dry" || c == "start")   { cmdReq = 2; snprintf(r, sizeof(r), "[OK] DRY RUN requested"); }
  else if (c == "run")                   { cmdReq = 3; snprintf(r, sizeof(r), "[OK] ACTUAL RUN requested"); }
  else if (c == "cim")                   { cmdReq = 4; snprintf(r, sizeof(r), "[OK] gyro re-zero - keep still"); }
  else if (c == "stop")                  { stopReq = true; snprintf(r, sizeof(r), "[HALT] stop"); }
  else if (c == "reset")                 { pathLen = 0; path[0] = 0; prefs.remove("path"); snprintf(r, sizeof(r), "[OK] path cleared"); }
  else if (c == "status")                snprintf(r, sizeof(r), "[STATUS] IMU:%s(0x%02X) path=%s Kp:%.3f Ki:%.3f Kd:%.4f dry:%d run:%d adv:%.0f tpm:%.2f EncL:%ld EncR:%ld",
                                                  imuOk ? "OK" : "FAIL", imuAddr, path, Kp, Ki, Kd, drySpeed, runSpeed, advanceMm, ticksPerMm, (long)ticksL, (long)ticksR);
  else if (c.startsWith("set ")) {       // set kp|ki|kd|dry|base|fast|adv|tpm <value>
    int sp = c.indexOf(' ', 4);
    if (sp < 0) snprintf(r, sizeof(r), "[ERR] usage: set <name> <value>");
    else {
      String k = c.substring(4, sp); float v = c.substring(sp + 1).toFloat(); bool ok = true;
      if (k == "kp") Kp = v; else if (k == "ki") Ki = v; else if (k == "kd") Kd = v;
      else if (k == "dry" || k == "base") drySpeed = constrain((int)v, 0, 255);
      else if (k == "fast") runSpeed = constrain((int)v, 0, 255);
      else if (k == "adv") advanceMm = v; else if (k == "tpm") ticksPerMm = v;
      else ok = false;
      if (ok) snprintf(r, sizeof(r), "[OK] %s=%.4f", k.c_str(), v); else snprintf(r, sizeof(r), "[ERR] unknown: %s", k.c_str());
    }
  }
  else snprintf(r, sizeof(r), "[ERR] cmds: cal dry run stop reset cim status set <name> <v>");
  webSocket.broadcastTXT(r);
}

void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
  if (type == WStype_TEXT) handleCmd(String((char*)payload));
  else if (type == WStype_CONNECTED) webSocket.sendTXT(num, "[INFO] Maze solver connected");
}
#endif

// ------------------------------------ SETUP ----------------------------------
void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT); pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(PIN_PWMA, OUTPUT); pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_PWMB, OUTPUT); pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  motors(0, 0);

  // encoders (GPIO34-39 have no internal pull-ups: use external ones)
  pinMode(PIN_ENC_L_A, INPUT); pinMode(PIN_ENC_L_B, INPUT);
  pinMode(PIN_ENC_R_A, INPUT); pinMode(PIN_ENC_R_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrRight, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrRight, CHANGE);

  // IR array (ESP32 ADC is 12-bit by default; ARC16 expects 0..1023)
  analogReadResolution(10);
  analogSetPinAttenuation(PIN_ARC16_SIG, ADC_11db);
  for (int i = 0; i < 16; i++) { calMin[i] = 100; calMax[i] = 900; }   // until calibrated
#if USE_ARC16_LIB
  int sel[4] = {PIN_MUX_S0, PIN_MUX_S1, PIN_MUX_S2, PIN_MUX_S3};
  sensors.begin(sel, PIN_MUX_EN, PIN_ARC16_SIG);
#else
  pinMode(PIN_MUX_S0, OUTPUT); pinMode(PIN_MUX_S1, OUTPUT);
  pinMode(PIN_MUX_S2, OUTPUT); pinMode(PIN_MUX_S3, OUTPUT);
  pinMode(PIN_MUX_EN, OUTPUT); digitalWrite(PIN_MUX_EN, LOW);
#endif

  initIMU();
  if (imuOk) biasGyro();                                 // keep the robot still at power-up

  prefs.begin("maze", false);                            // load path saved by the last dry run
  prefs.getString("path", "").toCharArray(path, sizeof(path));
  pathLen = strlen(path);
  if (prefs.getBytesLength("cmin") == sizeof(calMin) && prefs.getBytesLength("cmax") == sizeof(calMax)) {
    prefs.getBytes("cmin", calMin, sizeof(calMin)); prefs.getBytes("cmax", calMax, sizeof(calMax));
    stage = 1;                                           // calibration restored from flash
  }
  if (pathLen > 0) stage = 2;                            // path restored: next press = actual run

#if WIFI_DEBUG
  WiFi.mode(WIFI_AP); WiFi.softAP("LMS_PROJECTX_AP", "projectx123");
  webSocket.begin(); webSocket.onEvent(onWebSocketEvent); wsUp = true;
  Serial.printf("WiFi AP LMS_PROJECTX_AP  IP %s  ws:9000\n", WiFi.softAPIP().toString().c_str());
#endif
  Serial.printf("IMU:%s(0x%02X)  stored path:'%s'\n", imuOk ? "OK" : "NOT FOUND", imuAddr, path);
  stateName = "READY";
  for (int i = 0; i < 2; i++) { digitalWrite(PIN_LED, HIGH); delay(100); digitalWrite(PIN_LED, LOW); delay(100); }
}

// ------------------------------------- LOOP ----------------------------------
void loop() {
  service();                                  // keeps sensors / telemetry / button alive while idle
  if (cmdReq) {
    int c = cmdReq; cmdReq = 0; stopReq = false;
    if (c == 1) calibrate();
    else if (c == 2) mazeRun(false);
    else if (c == 3) mazeRun(true);
    else if (c == 4) { msg("[RUN] re-zeroing gyro - keep the robot still"); biasGyro(); msg("[OK] gyro zeroed"); }
    cmdReq = 0;
  }
}

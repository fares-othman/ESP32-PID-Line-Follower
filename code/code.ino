#include <Arduino.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <math.h>

static const int PIN_IR_L = 36;
static const int PIN_IR_C = 39;
static const int PIN_IR_R = 35;

static const int PIN_ENA = 25;
static const int PIN_IN1 = 26;
static const int PIN_IN2 = 27;

static const int PIN_ENB = 33;
static const int PIN_IN3 = 32;
static const int PIN_IN4 = 23;

static const int PIN_BOOT = 0;

static const bool LEFT_INV  = false;
static const bool RIGHT_INV = false;

float kp = 50.0f;
float ki = 10.0f;
float kd = 2.0f;
float baseSpeed = 85.0f;

static const float STEER_SIGN = +1.0f;

static const float U_MAX   = 110.0f;
static const float I_LIMIT = 35.0f;
static const float D_TAU   = 0.040f;

static const uint16_t SAMPLE_MS    = 10;
static const float    LOST_DARK    = 0.20f;
static const uint16_t LOST_STOP_MS = 600;

static const bool     AUTO_START   = true;
static const uint32_t AUTO_DELAY_MS = 3000;

static const float WIGGLE_AMP = 40.0f;
static const float WIGGLE_HZ  = 1.2f;

struct Cal { int black[3]; int white[3]; bool valid; };
static Cal cal = {{0,0,0},{0,0,0}, false};
static Preferences prefs;

enum { M_IDLE, M_RUN, M_IDENT };
static int mode = M_IDLE;

static float integral = 0, prevErr = 0, dFilt = 0, lastU = 0, lastErr = 0;
static int   raw[3]  = {0,0,0};
static float dark[3] = {0,0,0};

static uint32_t bootMs = 0, lastTick = 0, runStart = 0;
static bool     autoDone = false, autoMsg = false;
static bool     lost = false;
static uint32_t lostMs = 0;

static const char* LOG_PATH = "/log.csv";
static File     logFile;
static bool     logOn  = false;
static uint32_t logRows = 0, logT0 = 0;
static char     logBuf[2048];
static size_t   logLen = 0;

static uint32_t ticks = 0, dtSum = 0, dtMax = 0;
static double   sumE2 = 0;
static float    maxAbsE = 0;

static inline int iround(float v) { return (int)(v >= 0 ? v + 0.5f : v - 0.5f); }

static void printHelp() {
  Serial.println();
  Serial.println(F("--- PID LINE FOLLOWER ---"));
  Serial.println(F(" c calibrate | r run | i ident | s stop | m motor"));
  Serial.println(F(" d dump log  | e erase | kp=.. ki=.. kd=.. base=.."));
  Serial.print(F("kp="));     Serial.print(kp, 1);
  Serial.print(F(" ki="));    Serial.print(ki, 1);
  Serial.print(F(" kd="));    Serial.print(kd, 2);
  Serial.print(F(" base="));  Serial.println(baseSpeed, 1);
}

static void driveSide(int en, int in1, int in2, float cmd, bool inv) {
  if (inv) cmd = -cmd;
  int mag = iround(fabsf(cmd));
  if (mag > 255) mag = 255;

  if (mag == 0) {
    digitalWrite(in1, LOW); digitalWrite(in2, LOW);
    analogWrite(en, 0);
    return;
  }
  digitalWrite(in1, cmd > 0 ? HIGH : LOW);
  digitalWrite(in2, cmd > 0 ? LOW  : HIGH);
  analogWrite(en, mag);
}

static void setMotors(float u) {
  driveSide(PIN_ENA, PIN_IN1, PIN_IN2, baseSpeed + u, LEFT_INV);
  driveSide(PIN_ENB, PIN_IN3, PIN_IN4, baseSpeed - u, RIGHT_INV);
}

static void stopMotors() {
  digitalWrite(PIN_IN1, LOW); digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW); digitalWrite(PIN_IN4, LOW);
  analogWrite(PIN_ENA, 0);    analogWrite(PIN_ENB, 0);
}

static void resetController() {
  integral = 0; prevErr = 0; dFilt = 0; lastU = 0; lastErr = 0;
  lost = false; lostMs = 0;
}

static float computeError(float& den) {
  raw[0] = analogRead(PIN_IR_L);
  raw[1] = analogRead(PIN_IR_C);
  raw[2] = analogRead(PIN_IR_R);

  for (int i = 0; i < 3; i++) {
    int span = cal.white[i] - cal.black[i];
    float b = (span != 0) ? (raw[i] - cal.black[i]) / (float)span : 0.0f;
    if (b < 0) b = 0;
    if (b > 1) b = 1;
    dark[i] = 1.0f - b;
  }

  den = dark[0] + dark[1] + dark[2];
  if (den < 1e-3f) return lastErr;

  float e = (-dark[0] + dark[2]) / den;
  if (e < -1) e = -1;
  if (e >  1) e =  1;
  return e;
}

static void calibrate() {
  int mn[3] = {4095,4095,4095}, mx[3] = {0,0,0};
  double sum[3] = {0,0,0};
  uint32_t n[3] = {0,0,0};

  stopMotors();
  Serial.println(F("CAL: sweep the nose across the line for 3 s ..."));

  uint32_t t0 = millis(), dot = t0;
  while (millis() - t0 < 3000) {
    int r[3] = { analogRead(PIN_IR_L), analogRead(PIN_IR_C), analogRead(PIN_IR_R) };
    for (int i = 0; i < 3; i++) {
      if (r[i] < mn[i]) mn[i] = r[i];
      if (r[i] > mx[i]) mx[i] = r[i];
      sum[i] += r[i]; n[i]++;
    }
    if (millis() - dot > 400) { Serial.print('.'); dot = millis(); }
    delay(5);
  }
  Serial.println();

  bool ok = true;
  for (int i = 0; i < 3; i++) {
    double mean = n[i] ? sum[i] / (double)n[i] : 0.0;

    bool minIsBlack = fabs((double)mn[i] - mean) >= fabs((double)mx[i] - mean);
    cal.black[i] = minIsBlack ? mn[i] : mx[i];
    cal.white[i] = minIsBlack ? mx[i] : mn[i];

    int spread = mx[i] - mn[i];
    Serial.print(F("  s")); Serial.print(i);
    Serial.print(F(" dark="));  Serial.print(cal.black[i]);
    Serial.print(F(" light=")); Serial.print(cal.white[i]);
    Serial.print(F(" spread=")); Serial.print(spread);
    if (spread < 120) { Serial.print(F("  <-- WEAK")); ok = false; }
    Serial.println();
  }

  cal.valid = ok;
  if (ok) {
    prefs.begin("pidcal", false);
    prefs.putBytes("cal", &cal, sizeof(cal));
    prefs.end();
    Serial.println(F("CAL: stored"));
  } else {
    Serial.println(F("CAL: FAILED - check sensors, run c again"));
  }

}

static void loadCalibration() {
  prefs.begin("pidcal", true);
  size_t got = prefs.getBytes("cal", &cal, sizeof(cal));
  prefs.end();
  if (got != sizeof(cal)) cal.valid = false;
  Serial.print(F("cal: "));
  Serial.println(cal.valid ? F("loaded") : F("none - send c"));
}

static void closeLog();

static void flushLog() {
  if (logOn && logLen) { logFile.write((const uint8_t*)logBuf, logLen); logLen = 0; }
}

static void openLog() {
  if (logOn) closeLog();
  LittleFS.remove(LOG_PATH);
  logFile = LittleFS.open(LOG_PATH, "w");
  logOn = (bool)logFile;
  logLen = 0; logRows = 0; logT0 = millis();
  if (!logOn) { Serial.println(F("LOG: no file, running blind")); return; }
  const char* h = "t,e,P,I,D,u,pwmL,pwmR,rL,rC,rR\n";
  logFile.write((const uint8_t*)h, strlen(h));
}

static void closeLog() {
  flushLog();
  if (logOn) logFile.close();
  logOn = false;
}

static void logRow(float t, float e, float P, float I, float D, float u) {
  if (!logOn) return;
  char line[128];
  int n = snprintf(line, sizeof(line),
                   "%.3f,%.4f,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d\n",
                   (double)t, (double)e, (double)P, (double)I, (double)D,
                   (double)u,
                   iround(baseSpeed + u), iround(baseSpeed - u),
                   raw[0], raw[1], raw[2]);
  if (n <= 0) return;
  if (logLen + (size_t)n > sizeof(logBuf) - 1) flushLog();
  memcpy(logBuf + logLen, line, (size_t)n);
  logLen += (size_t)n;
  logRows++;
}

static void dumpLog() {
  if (!LittleFS.exists(LOG_PATH)) { Serial.println(F("DUMP: no log")); return; }
  File f = LittleFS.open(LOG_PATH, "r");
  if (!f) { Serial.println(F("DUMP: cannot open")); return; }
  Serial.print(F("DUMP_BEGIN ")); Serial.println(f.size());
  uint8_t buf[128];
  while (f.available()) {
    size_t k = f.read(buf, sizeof(buf));
    if (!k) break;
    Serial.write(buf, k);
    delay(2);
  }
  f.close();
  Serial.println();
  Serial.println(F("END_OF_LOG"));
}

static void stopAndReport(const __FlashStringHelper* why) {
  float el = (millis() - logT0) / 1000.0f;
  stopMotors();
  resetController();
  closeLog();
  mode = M_IDLE;

  float rms  = ticks ? sqrt((float)(sumE2 / (double)ticks)) : 0.0f;
  float mdt  = ticks ? (dtSum / (float)ticks) / 1000.0f : 0.0f;

  Serial.print(F("STOP: ")); Serial.println(why);
  Serial.print(F("  n="));  Serial.print(ticks);
  Serial.print(F(" t="));   Serial.print(el, 2); Serial.print(F("s"));
  Serial.print(F(" rows=")); Serial.println(logRows);
  Serial.print(F("  dt="));  Serial.print(mdt, 2);
  Serial.print(F("/"));     Serial.print(dtMax / 1000.0f, 1); Serial.print(F("ms"));
  Serial.print(F("  RMS e=")); Serial.print(rms, 3);
  Serial.print(F("  max|e|=")); Serial.println(maxAbsE, 2);
}

static void controlStep(float dt, uint32_t now) {
  float den = 0;
  float e   = STEER_SIGN * computeError(den);

  if (den < LOST_DARK) {
    if (!lost) { lost = true; lostMs = now; }
  } else {
    lost = false;
  }

  if (lost && (now - lostMs) > LOST_STOP_MS) { stopAndReport(F("line lost")); return; }

  float P = 0, I = 0, D = 0, u;

  if (lost) {

    u = lastU;
    P = kp * lastErr;
  } else if (mode == M_IDENT) {
    u = WIGGLE_AMP * sinf(2.0f * PI * WIGGLE_HZ * (now - runStart) / 1000.0f);
  } else {
    P = kp * e;

    integral += e * dt;
    I = ki * integral;
    if (I >  I_LIMIT) { I =  I_LIMIT; integral =  I_LIMIT / (ki > 0 ? ki : 1); }
    if (I < -I_LIMIT) { I = -I_LIMIT; integral = -I_LIMIT / (ki > 0 ? ki : 1); }

    float dRaw = (e - prevErr) / dt;
    dFilt += (dRaw - dFilt) * (dt / (D_TAU + dt));
    D = kd * dFilt;

    u = P + I + D;

    if (u >  U_MAX || u < -U_MAX) integral -= e * dt;
    if (u >  U_MAX) u =  U_MAX;
    if (u < -U_MAX) u = -U_MAX;
  }

  lastU = u;
  if (!lost) { lastErr = e; prevErr = e; }

  setMotors(u);

  ticks++;
  uint32_t dus = (uint32_t)(dt * 1e6f);
  dtSum += dus;
  if (dus > dtMax) dtMax = dus;
  if (!lost) {
    sumE2 += (double)e * (double)e;
    if (fabsf(e) > maxAbsE) maxAbsE = fabsf(e);
  }

  logRow((now - logT0) / 1000.0f, e, P, I, D, u);
}

static void startRun(int m) {
  if (!cal.valid) { Serial.println(F("! calibrate first (c)")); return; }
  if (mode != M_IDLE) { Serial.println(F("! already running (s)")); return; }

  autoDone = true;
  resetController();
  ticks = 0; dtSum = 0; dtMax = 0; sumE2 = 0; maxAbsE = 0;
  runStart = millis();
  lastTick = millis();
  mode = m;
  openLog();

  Serial.println(m == M_RUN ? F("RUN") : F("IDENT (open loop)"));
}

static void motorTest() {
  if (mode != M_IDLE) { Serial.println(F("! stop first (s)")); return; }
  Serial.println(F("M: left"));
  driveSide(PIN_ENA, PIN_IN1, PIN_IN2, 70, LEFT_INV);
  delay(900); stopMotors(); delay(250);
  Serial.println(F("M: right"));
  driveSide(PIN_ENB, PIN_IN3, PIN_IN4, 70, RIGHT_INV);
  delay(900); stopMotors(); delay(250);
  Serial.println(F("M: both"));
  driveSide(PIN_ENA, PIN_IN1, PIN_IN2, 90, LEFT_INV);
  driveSide(PIN_ENB, PIN_IN3, PIN_IN4, 90, RIGHT_INV);
  delay(900); stopMotors();
  Serial.println(F("M: done"));
}

static char   cmd[48];
static size_t cmdLen = 0;

static void handleCommand(char* s) {
  while (*s == ' ') s++;
  size_t L = strlen(s);
  while (L && (s[L-1] == '\r' || s[L-1] == '\n' || s[L-1] == ' ')) s[--L] = 0;
  if (!L) return;

  if (!strcmp(s, "c")) { if (mode == M_IDLE) calibrate(); else Serial.println(F("! stop first")); return; }
  if (!strcmp(s, "r")) { startRun(M_RUN);   return; }
  if (!strcmp(s, "i")) { startRun(M_IDENT); return; }
  if (!strcmp(s, "s")) {
    autoDone = true;
    if (mode == M_IDLE) { Serial.println(F("stopped")); }
    else stopAndReport(F("command"));
    return;
  }
  if (!strcmp(s, "m")) { motorTest(); return; }
  if (!strcmp(s, "d")) { if (mode == M_IDLE) dumpLog(); else Serial.println(F("! stop first")); return; }
  if (!strcmp(s, "e")) { LittleFS.remove(LOG_PATH); Serial.println(F("log erased")); return; }
  if (!strcmp(s, "?") || !strcmp(s, "h")) { printHelp(); return; }

  if (!strncmp(s, "kp=", 3))   { kp = atof(s + 3);        Serial.println(kp, 1);        return; }
  if (!strncmp(s, "ki=", 3))   { ki = atof(s + 3);        Serial.println(ki, 1);        return; }
  if (!strncmp(s, "kd=", 3))   { kd = atof(s + 3);        Serial.println(kd, 2);        return; }
  if (!strncmp(s, "base=", 5)) { baseSpeed = atof(s + 5); Serial.println(baseSpeed, 1); return; }

  Serial.println(F("? unknown"));
}

static void handleSerial() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (cmdLen) { cmd[cmdLen] = 0; handleCommand(cmd); cmdLen = 0; }
    } else if (cmdLen < sizeof(cmd) - 1) {
      cmd[cmdLen++] = ch;
    }
  }
}

static bool bootPressed() {
  static uint32_t t = 0;
  if (digitalRead(PIN_BOOT) == HIGH) { t = millis(); return false; }
  if (millis() - t < 30) return false;
  t = millis();
  return true;
}

static void autoStartService() {
  if (!AUTO_START || autoDone || mode != M_IDLE) return;

  uint32_t w = millis() - bootMs;
  if (w < AUTO_DELAY_MS) {
    return;
  }
  if (cal.valid) {
    autoDone = true;

    Serial.println(F("AUTO START"));
    startRun(M_RUN);
  } else {

    if (!autoMsg) {
      Serial.println(F("AUTO: no calibration - send c, then it starts alone"));
      autoMsg = true;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(PIN_ENA, OUTPUT); pinMode(PIN_ENB, OUTPUT);
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  stopMotors();

  pinMode(PIN_BOOT, INPUT_PULLUP);

  analogReadResolution(12);

  Serial.println(F("=== PID LINE FOLLOWER ==="));
  Serial.println(LittleFS.begin(true) ? F("fs: ok") : F("fs: FAILED"));

  loadCalibration();
  bootMs = millis();
  autoDone = false;
  if (AUTO_START) {
    Serial.print(F("AUTO in ")); Serial.print(AUTO_DELAY_MS / 1000);
    Serial.println(F(" s  (s = cancel)"));
  }
  printHelp();
}

void loop() {
  handleSerial();
  autoStartService();

  if (mode != M_IDLE && bootPressed()) { stopAndReport(F("BOOT")); return; }
  if (mode == M_IDLE) { delay(5); return; }

  uint32_t now = millis();
  if (now - lastTick >= SAMPLE_MS) {
    float dt = (now - lastTick) / 1000.0f;
    lastTick = now;
    if (dt <= 0)  dt = SAMPLE_MS / 1000.0f;
    if (dt > 0.05f) dt = 0.05f;
    controlStep(dt, now);
  }
}

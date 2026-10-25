// =============================================================================
//  IMU testpad - 3 tengelyes gimbal, ESP32 + PCA9685 (servo) + PCA9548A (mux)
//                + 3x AS5600 (enkoder)
//
//  Vezerles: USB soros konzol, 115200 baud, sorvegi '\n'
//
//  Parancsok (kis/nagybetu nem szamit):
//    AXIS Y DEG 30, AXIS Z DEG 50, SEC      -> sorban egymas utan
//    AXIS Z DEG 60, AXIS Y DEG 120, AXIS X DEG -10, PAR   -> egyszerre
//    HOME     minden tengely a 0 fokra (referencia helyzet)
//    READ     a mert (enkoder) szogek kiirasa
//    STATUS   allapot, parancsolt es cel szogek
//    STOP     mozgas megallitasa, pozicio tartasa
//    ESTOP    veszleallitas (kimenetek tiltva), feloldas: RESET
//    RESET    kilepes a FAULT allapotbol
//    ZERO     a jelenlegi enkoder allas legyen a 0 fok (elobb HOME!)
//    SPEED n  max. sebesseg [fok/s]      TOL n   celpont tures [fok]
//    HELP
// =============================================================================
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>

// ============================== BEALLITASOK ==================================
#define USE_HW_ESTOP          1   // 1: hardveres e-stop gomb a PIN_ESTOP labon
                                  //    (NC gomb a GND fele; nyitott = STOP)
                                  // 0: csak a soros ESTOP parancs (pl. asztali probahoz)
#define USE_ENCODER_FEEDBACK  1   // 1: a mozgas "kesz" voltat az enkoder is igazolja

// Labak (DevKit1). Strapping labakat (0,2,5,12,15) es a 6-11 labakat kerulni kell.
const uint8_t PIN_SDA   = 21;
const uint8_t PIN_SCL   = 22;
const uint8_t PIN_ESTOP = 27;     // INPUT_PULLUP, NC gomb a GND-re
const uint8_t PIN_OE    = 25;     // PCA9685 OE lab (HIGH = kimenetek tiltva)

// I2C cimek. A mux cimet A0/A1/A2 labakkal ALLITSD at 0x71-re, mert a PCA9685
// a 0x70 "All Call" cimre is valaszol!
const uint8_t  PCA9685_ADDR = 0x40;
const uint8_t  MUX_ADDR     = 0x71;
const uint8_t  AS5600_ADDR  = 0x36;
const uint32_t I2C_CLOCK_HZ = 400000;
const uint32_t PCA_OSC_HZ   = 25000000;   // PCA9685 oszcillator, kesobb kalibralhato
const float    SERVO_HZ     = 50.0f;

// Idozites es mozgas
const uint32_t TICK_MS            = 20;     // 50 Hz vezerlesi ciklus
const float    DEFAULT_SPEED_DPS  = 60.0f;  // max. szogsebesseg [fok/s]
const float    DEFAULT_TOL_DEG    = 2.0f;   // elfogadott pozicio hiba [fok]
const uint32_t SETTLE_MS          = 150;    // ennyi ideig kell a toleranciaban lenni
const uint32_t TIMEOUT_EXTRA_MS   = 3000;   // ráadás ido a rampa idején felül
const uint8_t  ENC_FAIL_LIMIT     = 5;      // ennyi egymas utani hibas olvasas -> FAULT

const uint8_t  NUM_AXES    = 3;
const uint8_t  MAX_STEPS   = 8;
const uint8_t  CMD_BUF_SIZE = 128;

// Tengelyek konfigurációja. Itt allitsd a sajat felepitesed szerint!
// A parancsban megadott szog a HOME (0 fok) helyzethez kepest ertendo.
//   homeServoDeg : a servo szoge (0..rangeDeg) amikor a tengely 0 fokon van
//   servoDir     : +1 / -1, a servo forgasiranya a parancsolt szoghoz kepest
//   encDir       : +1 / -1, az enkoder forgasiranya a parancsolt szoghoz kepest
//   minDeg/maxDeg: megengedett tartomany (mechanikai hatarok szerint szukitsd)
struct AxisCfg {
  char        name;
  uint8_t     muxCh;
  uint8_t     pcaCh;
  float       rangeDeg;
  uint16_t    usMin, usMax;
  float       homeServoDeg;
  int8_t      servoDir;
  int8_t      encDir;
  float       minDeg, maxDeg;
  const char* zeroKey;
};

const AxisCfg CFG[NUM_AXES] = {
  //  nev mux pca  range usMin usMax home dir enc   min    max   kulcs
  { 'X', 0,  0,  180,  500, 2500,  90,  +1, +1,  -85,   85,  "zx" },
  { 'Y', 1,  1,  180,  500, 2500,  90,  +1, +1,  -85,   85,  "zy" },
  { 'Z', 2,  2,  270,  500, 2500, 135,  +1, +1, -130,  130,  "zz" }   // a 270 fokos servo
};

// ============================== ADATSTRUKTURAK ===============================
enum class State { IDLE, MOVING, FAULT };
enum class Mode  { SEC, PAR };

struct Step { uint8_t axis; float deg; };

struct Job {
  Step        steps[MAX_STEPS];
  uint8_t     count = 0;
  uint8_t     index = 0;          // SEC modban az aktualis lepes
  Mode        mode  = Mode::PAR;
  uint32_t    deadline = 0;
  const char* doneMsg = "OK DONE";
};

struct AxisState {
  float    rawDeg = 0;            // enkoder nyers szog [0..360)
  float    meas = 0;              // mert szog a 0 fokhoz kepest [-180..180)
  bool     measValid = false;
  float    cmd = 0;               // a servonak most kiadott (rampazott) szog
  float    target = 0;            // cel szog
  uint16_t lastUs = 0;
  float    zeroDeg = 0;           // enkoder nyers szog a 0 foknal
  uint8_t  errCount = 0;
  bool     settling = false;
  uint32_t settleStart = 0;
};

Adafruit_PWMServoDriver pwm(PCA9685_ADDR, Wire);
Preferences prefs;

State     state       = State::FAULT;   // amig az INIT nem sikerult
Job       job;
AxisState AX[NUM_AXES];

float speedDps = DEFAULT_SPEED_DPS;
float tolDeg   = DEFAULT_TOL_DEG;

bool initialized = false;
bool zeroValid   = false;

volatile bool estopFlag = false;

char    cmdBuf[CMD_BUF_SIZE];
uint8_t cmdLen = 0;
bool    cmdOverflow = false;
uint32_t lastTick = 0;

// ============================== SEGEDFUGGVENYEK ==============================
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

float wrap180(float a) {
  while (a >= 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

const char* stateName(State s) {
  switch (s) {
    case State::IDLE:   return "IDLE";
    case State::MOVING: return "MOVING";
    default:            return "FAULT";
  }
}

int axisIndex(char c) {
  for (uint8_t i = 0; i < NUM_AXES; i++) if (CFG[i].name == c) return i;
  return -1;
}

bool parseFloatStrict(const char* t, float& out) {
  if (!t || !*t) return false;
  char* end = nullptr;
  float v = strtof(t, &end);
  if (end == t || *end != '\0' || v != v || v > 1e30f || v < -1e30f) return false;
  out = v;
  return true;
}

// ============================== I2C: MUX, AS5600 =============================
bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool muxSelect(uint8_t ch) {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write((uint8_t)(1u << ch));
  return Wire.endTransmission() == 0;
}

bool as5600Read(uint8_t reg, uint8_t n, uint8_t* out) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(AS5600_ADDR, n) != n) return false;
  for (uint8_t k = 0; k < n; k++) out[k] = Wire.read();
  return true;
}

bool readEncoderRaw(uint8_t i, float& deg) {
  if (!muxSelect(CFG[i].muxCh)) return false;
  uint8_t b[2];
  if (!as5600Read(0x0C, 2, b)) return false;         // RAW ANGLE regiszter
  uint16_t raw = ((uint16_t)b[0] << 8 | b[1]) & 0x0FFF;
  deg = raw * 360.0f / 4096.0f;
  return true;
}

void updateSensors() {
  for (uint8_t i = 0; i < NUM_AXES; i++) {
    float deg;
    if (readEncoderRaw(i, deg)) {
      AX[i].errCount  = 0;
      AX[i].rawDeg    = deg;
      AX[i].meas      = wrap180(deg - AX[i].zeroDeg) * CFG[i].encDir;
      AX[i].measValid = true;
    } else {
      AX[i].measValid = false;
      if (AX[i].errCount < 255) AX[i].errCount++;
    }
  }
}

bool sensorsFailed() {
  for (uint8_t i = 0; i < NUM_AXES; i++) if (AX[i].errCount >= ENC_FAIL_LIMIT) return true;
  return false;
}

// ============================== SERVO KIMENET ================================
bool estopPressed() {
  if (estopFlag) return true;
#if USE_HW_ESTOP
  if (digitalRead(PIN_ESTOP) == HIGH) return true;
#endif
  return false;
}

void IRAM_ATTR estopISR() {
  estopFlag = true;
  digitalWrite(PIN_OE, HIGH);      // azonnali kimenet-tiltas
}

void disableOutputs() { digitalWrite(PIN_OE, HIGH); }
void enableOutputs()  { if (!estopPressed()) digitalWrite(PIN_OE, LOW); }

uint16_t usFromLogical(uint8_t i, float logicalDeg) {
  const AxisCfg& c = CFG[i];
  float servoDeg = clampf(c.homeServoDeg + c.servoDir * logicalDeg, 0.0f, c.rangeDeg);
  return (uint16_t)(c.usMin + (c.usMax - c.usMin) * servoDeg / c.rangeDeg + 0.5f);
}

void writeServos(bool force) {
  for (uint8_t i = 0; i < NUM_AXES; i++) {
    uint16_t us = usFromLogical(i, AX[i].cmd);
    if (force || us != AX[i].lastUs) {
      pwm.writeMicroseconds(CFG[i].pcaCh, us);
      AX[i].lastUs = us;
    }
  }
}

// ============================== ZERO (NVS) ===================================
void loadZero() {
  prefs.begin("imu", true);
  zeroValid = prefs.getBool("zv", false);
  for (uint8_t i = 0; i < NUM_AXES; i++) AX[i].zeroDeg = prefs.getFloat(CFG[i].zeroKey, 0.0f);
  prefs.end();
}

void saveZero() {
  prefs.begin("imu", false);
  prefs.putBool("zv", zeroValid);
  for (uint8_t i = 0; i < NUM_AXES; i++) prefs.putFloat(CFG[i].zeroKey, AX[i].zeroDeg);
  prefs.end();
}

// ============================== FAULT / KIMENETEK ============================
void enterFault(const char* reason) {
  disableOutputs();
  for (uint8_t i = 0; i < NUM_AXES; i++) AX[i].target = AX[i].cmd;
  job.count = 0;
  state = State::FAULT;
  Serial.printf("FAULT %s\n", reason);
}

// A servok a mert szogre allnak (ha van ervenyes ZERO), kulonben 0 fokra,
// majd engedelyezzuk a kimeneteket - igy nincs nagy ugras bekapcsolaskor.
void syncAndEnable() {
  for (uint8_t i = 0; i < NUM_AXES; i++) {
    float c = 0.0f;
    if (zeroValid && AX[i].measValid &&
        AX[i].meas >= CFG[i].minDeg && AX[i].meas <= CFG[i].maxDeg) {
      c = AX[i].meas;
    } else if (zeroValid && AX[i].measValid) {
      Serial.printf("WARN %c a tartomanyon kivul (%.1f), 0 fokra allok\n", CFG[i].name, AX[i].meas);
    }
    AX[i].cmd = c;
    AX[i].target = c;
  }
  writeServos(true);
  enableOutputs();
}

bool initFail(const char* msg) {
  Serial.printf("ERR INIT %s\n", msg);
  return false;
}

bool initHardware() {
  Serial.println("INFO INIT: eszkozok ellenorzese");

  if (!i2cPresent(PCA9685_ADDR)) return initFail("PCA9685 nem valaszol (0x40)");
  pwm.begin();
  pwm.setOscillatorFrequency(PCA_OSC_HZ);
  pwm.setPWMFreq(SERVO_HZ);
  Wire.setClock(I2C_CLOCK_HZ);        // a pwm.begin() utan allitjuk be

  if (!i2cPresent(MUX_ADDR)) return initFail("I2C mux nem valaszol (cim: MUX_ADDR)");

  for (uint8_t i = 0; i < NUM_AXES; i++) {
    if (!muxSelect(CFG[i].muxCh) || !i2cPresent(AS5600_ADDR)) {
      Serial.printf("ERR INIT AS5600 %c nem valaszol (mux csatorna %u)\n", CFG[i].name, CFG[i].muxCh);
      return false;
    }
    uint8_t st;
    if (!as5600Read(0x0B, 1, &st)) return initFail("AS5600 statusz olvasas");
    if (!(st & 0x20)) {
      Serial.printf("ERR INIT AS5600 %c: nincs magnes az erzekelon\n", CFG[i].name);
      return false;
    }
    if (st & 0x10) Serial.printf("WARN AS5600 %c: a magnes mezeje gyenge\n", CFG[i].name);
    if (st & 0x08) Serial.printf("WARN AS5600 %c: a magnes mezeje eros\n", CFG[i].name);
  }

  for (uint8_t i = 0; i < NUM_AXES; i++) AX[i].errCount = 0;
  updateSensors();
  for (uint8_t i = 0; i < NUM_AXES; i++)
    if (!AX[i].measValid) return initFail("enkoder olvasas sikertelen");

  if (!zeroValid) Serial.println("WARN enkoder nulla nincs beallitva (HOME, majd ZERO)");

  initialized = true;
  syncAndEnable();
  return true;
}

// ============================== MOZGAS =======================================
void setTarget(uint8_t i, float deg) {
  AX[i].target = clampf(deg, CFG[i].minDeg, CFG[i].maxDeg);
  AX[i].settling = false;
}

uint32_t rampTimeMs(uint8_t i) {
  return (uint32_t)(fabsf(AX[i].target - AX[i].cmd) / speedDps * 1000.0f);
}

void stepAxes(float dt) {
  float maxStep = speedDps * dt;
  for (uint8_t i = 0; i < NUM_AXES; i++) {
    float d = AX[i].target - AX[i].cmd;
    if (fabsf(d) <= maxStep) AX[i].cmd = AX[i].target;
    else                     AX[i].cmd += (d > 0 ? maxStep : -maxStep);
  }
}

bool axisDone(uint8_t i) {
  bool rampDone = fabsf(AX[i].cmd - AX[i].target) < 0.01f;
  bool fbOk = true;
#if USE_ENCODER_FEEDBACK
  // amig nincs ZERO, az enkoder szoge ertelmezhetetlen, ezert nem ellenorizzuk
  fbOk = !zeroValid || (AX[i].measValid && fabsf(AX[i].meas - AX[i].target) <= tolDeg);
#endif
  if (rampDone && fbOk) {
    if (!AX[i].settling) { AX[i].settling = true; AX[i].settleStart = millis(); }
    return (millis() - AX[i].settleStart) >= SETTLE_MS;
  }
  AX[i].settling = false;
  return false;
}

void startJob(const Step* st, uint8_t n, Mode m, const char* doneMsg) {
  for (uint8_t k = 0; k < n; k++) job.steps[k] = st[k];
  job.count = n;
  job.mode = m;
  job.index = 0;
  job.doneMsg = doneMsg;

  uint32_t ramp = 0;
  if (m == Mode::PAR) {
    for (uint8_t k = 0; k < n; k++) {
      setTarget(st[k].axis, st[k].deg);
      uint32_t r = rampTimeMs(st[k].axis);
      if (r > ramp) ramp = r;
    }
  } else {
    setTarget(st[0].axis, st[0].deg);
    ramp = rampTimeMs(st[0].axis);
  }
  job.deadline = millis() + ramp + TIMEOUT_EXTRA_MS;
  state = State::MOVING;
}

void holdPosition() {
  for (uint8_t i = 0; i < NUM_AXES; i++) { AX[i].target = AX[i].cmd; AX[i].settling = false; }
  job.count = 0;
  state = State::IDLE;
}

void updateJob() {
  uint32_t now = millis();

  if ((int32_t)(now - job.deadline) > 0) {
    Serial.println("ERR TIMEOUT");
    for (uint8_t k = 0; k < job.count; k++) {
      uint8_t i = job.steps[k].axis;
      Serial.printf("INFO %c meas=%.2f target=%.2f\n", CFG[i].name, AX[i].meas, AX[i].target);
    }
    holdPosition();
    return;
  }

  bool allDone = true;
  if (job.mode == Mode::PAR) {
    for (uint8_t k = 0; k < job.count; k++)
      if (!axisDone(job.steps[k].axis)) allDone = false;
  } else {
    if (axisDone(job.steps[job.index].axis)) {
      job.index++;
      if (job.index < job.count) {
        const Step& s = job.steps[job.index];
        setTarget(s.axis, s.deg);
        job.deadline = now + rampTimeMs(s.axis) + TIMEOUT_EXTRA_MS;
        allDone = false;
      }
    } else {
      allDone = false;
    }
  }

  if (allDone) {
    const char* msg = job.doneMsg;
    job.count = 0;
    state = State::IDLE;
    Serial.println(msg);
  }
}

// ============================== PARANCSOK ====================================
bool busyOrFault() {
  if (state == State::FAULT)  { Serial.println("ERR FAULT (RESET kell)"); return true; }
  if (state == State::MOVING) { Serial.println("ERR BUSY (STOP kell)");   return true; }
  return false;
}

void cmdHome() {
  if (busyOrFault()) return;
  Step st[NUM_AXES];
  for (uint8_t i = 0; i < NUM_AXES; i++) st[i] = { i, 0.0f };
  startJob(st, NUM_AXES, Mode::PAR, "OK HOME DONE");
  Serial.println("OK HOME START");
}

void cmdRead() {
  for (uint8_t i = 0; i < NUM_AXES; i++)
    if (!AX[i].measValid) { Serial.println("ERR ENCODER"); return; }
  Serial.printf("ANG X=%.2f Y=%.2f Z=%.2f\n", AX[0].meas, AX[1].meas, AX[2].meas);
}

void cmdStatus() {
  Serial.printf("STATE %s SPEED=%.1f TOL=%.1f ZERO=%s\n", stateName(state), speedDps, tolDeg,
                zeroValid ? "OK" : "NINCS");
  for (uint8_t i = 0; i < NUM_AXES; i++)
    Serial.printf("AXIS %c meas=%.2f cmd=%.2f target=%.2f limit=[%.0f,%.0f]\n", CFG[i].name,
                  AX[i].meas, AX[i].cmd, AX[i].target, CFG[i].minDeg, CFG[i].maxDeg);
}

void cmdStop() {
  if (state == State::FAULT) { Serial.println("ERR FAULT"); return; }
  holdPosition();
  Serial.println("OK STOPPED");
}

void cmdReset() {
  if (state != State::FAULT) { Serial.println("ERR NEM FAULT ALLAPOTBAN"); return; }
  if (estopPressed()) {
#if USE_HW_ESTOP
    if (digitalRead(PIN_ESTOP) == HIGH) { Serial.println("ERR ESTOP GOMB MEG NYOMVA"); return; }
#endif
    estopFlag = false;      // csak a szoftveres flag volt beallitva
  }
  if (!initialized) {
    if (!initHardware()) return;
  } else {
    for (uint8_t i = 0; i < NUM_AXES; i++) AX[i].errCount = 0;
    updateSensors();
    for (uint8_t i = 0; i < NUM_AXES; i++)
      if (!AX[i].measValid) { Serial.println("ERR ENCODER NEM VALASZOL"); return; }
    syncAndEnable();
  }
  state = State::IDLE;
  Serial.println("OK RESET");
}

void cmdZero() {
  if (state != State::IDLE) { Serial.println("ERR ZERO csak IDLE allapotban"); return; }
  for (uint8_t i = 0; i < NUM_AXES; i++) {
    if (!AX[i].measValid) { Serial.println("ERR ENCODER"); return; }
    if (fabsf(AX[i].cmd) > 0.01f || fabsf(AX[i].target) > 0.01f) {
      Serial.println("ERR ZERO csak HOME helyzetben (futtasd a HOME-ot)");
      return;
    }
  }
  for (uint8_t i = 0; i < NUM_AXES; i++) { AX[i].zeroDeg = AX[i].rawDeg; AX[i].meas = 0; }
  zeroValid = true;
  saveZero();
  Serial.println("OK ZERO");
}

void cmdSpeed(const char* arg) {
  float v;
  if (!parseFloatStrict(arg, v) || v < 1.0f || v > 400.0f) { Serial.println("ERR SPEED 1..400"); return; }
  speedDps = v;
  Serial.printf("OK SPEED %.1f\n", speedDps);
}

void cmdTol(const char* arg) {
  float v;
  if (!parseFloatStrict(arg, v) || v < 0.1f || v > 20.0f) { Serial.println("ERR TOL 0.1..20"); return; }
  tolDeg = v;
  Serial.printf("OK TOL %.1f\n", tolDeg);
}

void cmdHelp() {
  Serial.println("INFO AXIS <X|Y|Z> DEG <szog>[, AXIS ...], <SEC|PAR>");
  Serial.println("INFO HOME READ STATUS STOP ESTOP RESET ZERO SPEED <n> TOL <n> HELP");
}

// AXIS Y DEG 30, AXIS Z DEG 50, SEC
void cmdMotion(char* s) {
  if (busyOrFault()) return;

  Step    steps[MAX_STEPS];
  uint8_t n = 0;
  Mode    mode = Mode::PAR;
  bool    modeSet = false;

  char* save1 = nullptr;
  for (char* seg = strtok_r(s, ",", &save1); seg; seg = strtok_r(nullptr, ",", &save1)) {
    char* save2 = nullptr;
    char* t0 = strtok_r(seg, " \t", &save2);
    if (!t0) { Serial.println("ERR URES SZEGMENS"); return; }

    if (strcmp(t0, "SEC") == 0 || strcmp(t0, "PAR") == 0) {
      if (modeSet || strtok_r(nullptr, " \t", &save2)) { Serial.println("ERR MODE"); return; }
      mode = (t0[0] == 'S') ? Mode::SEC : Mode::PAR;
      modeSet = true;
    } else if (strcmp(t0, "AXIS") == 0) {
      char* ax  = strtok_r(nullptr, " \t", &save2);
      char* kw  = strtok_r(nullptr, " \t", &save2);
      char* val = strtok_r(nullptr, " \t", &save2);
      char* ext = strtok_r(nullptr, " \t", &save2);
      if (modeSet || !ax || !kw || !val || ext || strlen(ax) != 1 || strcmp(kw, "DEG") != 0) {
        Serial.println("ERR SZINTAXIS: AXIS <X|Y|Z> DEG <szog>");
        return;
      }
      int i = axisIndex(ax[0]);
      float deg;
      if (i < 0) { Serial.println("ERR ISMERETLEN TENGELY"); return; }
      if (!parseFloatStrict(val, deg)) { Serial.println("ERR SZOG"); return; }
      if (deg < CFG[i].minDeg || deg > CFG[i].maxDeg) {
        Serial.printf("ERR RANGE %c [%.0f..%.0f]\n", CFG[i].name, CFG[i].minDeg, CFG[i].maxDeg);
        return;
      }
      if (n >= MAX_STEPS) { Serial.println("ERR TUL SOK LEPES"); return; }
      steps[n].axis = (uint8_t)i;
      steps[n].deg = deg;
      n++;
    } else {
      Serial.println("ERR ISMERETLEN PARANCS");
      return;
    }
  }

  if (n == 0) { Serial.println("ERR NINCS MOZGAS"); return; }
  if (!modeSet) {
    if (n > 1) { Serial.println("ERR HIANYZO MOD (SEC/PAR)"); return; }
    mode = Mode::PAR;
  }
  if (mode == Mode::PAR) {
    for (uint8_t a = 0; a < n; a++)
      for (uint8_t b = a + 1; b < n; b++)
        if (steps[a].axis == steps[b].axis) { Serial.println("ERR PAR: ketszer szerepel egy tengely"); return; }
  }

  startJob(steps, n, mode, "OK DONE");
  Serial.println("OK START");
}

void handleLine(char* s) {
  while (*s == ' ' || *s == '\t') s++;
  size_t n = strlen(s);
  while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == '\t')) s[--n] = '\0';
  if (n == 0) return;

  if      (strcmp(s, "HOME") == 0)         cmdHome();
  else if (strcmp(s, "READ") == 0)         cmdRead();
  else if (strcmp(s, "STATUS") == 0)       cmdStatus();
  else if (strcmp(s, "STOP") == 0)         cmdStop();
  else if (strcmp(s, "ESTOP") == 0)        { enterFault("ESTOP PARANCS"); }
  else if (strcmp(s, "RESET") == 0)        cmdReset();
  else if (strcmp(s, "ZERO") == 0)         cmdZero();
  else if (strcmp(s, "HELP") == 0)         cmdHelp();
  else if (strncmp(s, "SPEED ", 6) == 0)   cmdSpeed(s + 6);
  else if (strncmp(s, "TOL ", 4) == 0)     cmdTol(s + 4);
  else if (strncmp(s, "AXIS", 4) == 0)     cmdMotion(s);
  else Serial.println("ERR ISMERETLEN PARANCS (HELP)");
}

// Nem blokkolo soros sorolvaso
void readSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      cmdBuf[cmdLen] = '\0';
      if (cmdOverflow) Serial.println("ERR SOR TUL HOSSZU");
      else if (cmdLen > 0) handleLine(cmdBuf);
      cmdLen = 0;
      cmdOverflow = false;
    } else if (cmdLen < CMD_BUF_SIZE - 1) {
      cmdBuf[cmdLen++] = (char)toupper((unsigned char)c);
    } else {
      cmdOverflow = true;
    }
  }
}

// ============================== BIZTONSAG ====================================
void checkSafety() {
  if (state != State::FAULT && estopPressed()) enterFault("ESTOP");
}

// ============================== VEZERLESI CIKLUS =============================
void tick() {
  updateSensors();
  if (state != State::FAULT && sensorsFailed()) { enterFault("ENKODER OLVASASI HIBA"); return; }
  if (state == State::FAULT) return;

  stepAxes(TICK_MS / 1000.0f);
  if (state == State::MOVING) updateJob();
  writeServos(false);
}

// ============================== SETUP / LOOP =================================
void setup() {
  // A kimenetek tiltva indulnak, amig az INIT nem fut le
  pinMode(PIN_OE, OUTPUT);
  digitalWrite(PIN_OE, HIGH);

#if USE_HW_ESTOP
  pinMode(PIN_ESTOP, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ESTOP), estopISR, RISING);
#endif

  Serial.begin(115200);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);        // INIT alatt lassabb, a pwm.begin() utan 400 kHz
  Wire.setTimeOut(50);

  Serial.println("IMU testpad indul");
  loadZero();

  if (initHardware()) {
    state = State::IDLE;
    lastTick = millis();
    Serial.println("OK READY (HELP)");
  } else {
    enterFault("INIT SIKERTELEN (javitas utan RESET)");
  }
}

void loop() {
  checkSafety();
  readSerial();

  uint32_t now = millis();
  if (now - lastTick >= TICK_MS) {
    lastTick += TICK_MS;
    if (now - lastTick > 5 * TICK_MS) lastTick = now;   // ha lemaradtunk, ujraszinkronizalunk
    tick();
  }
}

// MG995 servo teszt PCA9685-tel - kulon teszt sketch
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// ---- Beallitasok ----
const uint8_t PCA_ADDR   = 0x40;
const int     SDA_PIN    = 21;
const int     SCL_PIN    = 22;
const float   OSC_FREQ   = 27000000;  // PCA9685 belso oszcillator (kalibralhato)
const float   SERVO_FREQ = 50;        // Hz -> 20 ms periodus

const int HARD_MIN = 500;    // ezen kivul semmikepp
const int HARD_MAX = 2500;
const int CAL_0    = 500;    // nevleges: 0 fok
const int CAL_180  = 2500;   // nevleges: 180 fok

int pulseMin = 500;         // szoftveres hatarok, ovatos kezdes
int pulseMax = 2500;

const int SWEEP_STEP_US = 5;   // sweep lepes
const int SWEEP_DT_MS   = 20;  // sweep lepesido

uint8_t channel   = 0;
int     currentUs = 1500;
bool    sweeping  = false;
int     sweepDir  = 1;
unsigned long lastSweep = 0;

Adafruit_PWMServoDriver pca(PCA_ADDR);

void writeUs(int us) {
  us = constrain(us, pulseMin, pulseMax);
  currentUs = us;
  pca.writeMicroseconds(channel, us);
  Serial.printf("CH%d -> %d us\n", channel, us);
}

void servoOff() {
  pca.setPWM(channel, 0, 4096);   // teljesen kikapcsolt kimenet
  Serial.printf("CH%d OFF\n", channel);
}

void printHelp() {
  Serial.println("Parancsok:");
  Serial.println("  P <us>      impulzus (pl. P 1500)");
  Serial.println("  A <fok>     szog 0..180 (nevleges)");
  Serial.println("  + / -       +-10 us lepes (+50, -50 is jo)");
  Serial.println("  MIN <us>    also hatar");
  Serial.println("  MAX <us>    felso hatar");
  Serial.println("  SWEEP       lassu oda-vissza MIN..MAX");
  Serial.println("  CH <n>      csatorna 0..15");
  Serial.println("  OFF         jel ki");
  Serial.printf("Hatarok: %d..%d us, csatorna: %d\n", pulseMin, pulseMax, channel);
}

void handleLine(String line) {
  line.trim();
  line.toUpperCase();
  if (line.length() == 0) return;

  sweeping = false;  // barmilyen parancs megallitja a sweepet

  // + / - lepkedes
  if (line.startsWith("+") || line.startsWith("-")) {
    int step = abs(line.substring(1).toInt());
    if (step == 0) step = 10;
    writeUs(currentUs + (line[0] == '+' ? step : -step));
    return;
  }

  int sp = line.indexOf(' ');
  String cmd = (sp < 0) ? line : line.substring(0, sp);
  int val    = (sp < 0) ? 0    : line.substring(sp + 1).toInt();

  if (cmd == "P") {
    writeUs(val);
  } else if (cmd == "A") {
    writeUs(map(val, 0, 180, CAL_0, CAL_180));
  } else if (cmd == "MIN") {
    pulseMin = constrain(val, HARD_MIN, HARD_MAX);
    Serial.printf("MIN = %d us\n", pulseMin);
  } else if (cmd == "MAX") {
    pulseMax = constrain(val, HARD_MIN, HARD_MAX);
    Serial.printf("MAX = %d us\n", pulseMax);
  } else if (cmd == "SWEEP") {
    sweeping = true;
    Serial.println("SWEEP indul (barmilyen parancs megallitja)");
  } else if (cmd == "CH") {
    channel = constrain(val, 0, 15);
    Serial.printf("Csatorna: %d\n", channel);
  } else if (cmd == "OFF") {
    servoOff();
  } else {
    printHelp();
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(SDA_PIN, SCL_PIN);

  Wire.beginTransmission(PCA_ADDR);
  if (Wire.endTransmission() == 0) Serial.println("PCA9685 OK");
  else                             Serial.println("PCA9685 NEM VALASZOL - nezd meg a bekotest!");

  pca.begin();
  pca.setOscillatorFrequency(OSC_FREQ);
  pca.setPWMFreq(SERVO_FREQ);
  delay(10);

  // indulaskor nincs jel -> a servo nem mozdul
  for (uint8_t ch = 0; ch < 16; ch++) pca.setPWM(ch, 0, 4096);

  printHelp();
}

void loop() {
  if (Serial.available()) {
    handleLine(Serial.readStringUntil('\n'));
  }

  if (sweeping && millis() - lastSweep >= SWEEP_DT_MS) {
    lastSweep = millis();
    int next = currentUs + sweepDir * SWEEP_STEP_US;
    if (next >= pulseMax || next <= pulseMin) sweepDir = -sweepDir;
    currentUs = constrain(next, pulseMin, pulseMax);
    pca.writeMicroseconds(channel, currentUs);   // sweep kozben nem irunk ki semmit
  }
}
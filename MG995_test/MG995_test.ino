// MG995 szervo teszt a PCA9685-tel - kulon teszt sketch, egyetlen szervohoz
//
// Parancsok (egy sor = egy parancs, kisbetuvel is jo):
//   P 1500    impulzusszelesseg megadasa [us] (500..2500)
//   A 90      szog megadasa [fok] (0..180, nevleges)
//   SWEEP     lassu oda-vissza mozgas 500..2500 us kozott (barmilyen parancs leallitja)
//   CH 1      PCA9685 csatorna valasztasa (0..15)
//   OFF       a jel kikapcsolasa (a szervo elenged)
//   HELP      sugo
//
// A program harom reszbol all:
//   1. ELOKESZITES      - konstansok, valtozok, setup()
//   2. SOROS PARANCSOK  - a sor beolvasasa es ertelmezese
//   3. VEGREHAJTAS      - az impulzus kiadasa, sweep
// A vegen a loop() koti ossze a reszeket.

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// =============================================================================
// 1. ELOKESZITES
// =============================================================================

const int PIN_SDA     = 21;
const int PIN_SCL     = 22;
const int CIM_PCA9685 = 0x40;

const int IMPULZUS_MIN = 500;    // [us] nevlegesen 0 fok
const int IMPULZUS_MAX = 2500;   // [us] nevlegesen 180 fok

const int SWEEP_LEPES_US = 5;    // sweep: ennyi us-ot lep...
const int SWEEP_UTEM_MS  = 20;   // ...ennyi ms-onkent

int  csatorna  = 0;              // melyik PCA9685 kimeneten van a szervo
int  impulzus  = 1500;           // az utoljara kiadott impulzus [us]
bool sweepFut  = false;          // fut-e a sweep
int  sweepIrany = 1;             // +1 = felfele, -1 = lefele
unsigned long utolsoSweep = 0;

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(CIM_PCA9685);

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  delay(500);

  Wire.begin(PIN_SDA, PIN_SCL);

  // Bekotes ellenorzese: valaszol-e a PCA9685?
  Wire.beginTransmission(CIM_PCA9685);
  if (Wire.endTransmission() == 0) Serial.println("PCA9685 OK");
  else                             Serial.println("PCA9685 NEM VALASZOL - nezd meg a bekotest!");

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);

  // Indulaskor nincs jel, igy a szervo nem mozdul meg.
  for (int ch = 0; ch < 16; ch++) pwm.setPWM(ch, 0, 4096);

  parancsHelp();
}

// =============================================================================
// 2. PARANCSOK: beolvasas es ertelmezes
// =============================================================================

// Beolvas egy sort es meghivja a hozza tartozo fuggvenyt.
void sorFeldolgoz() {
  String sor = Serial.readStringUntil('\n');
  sor.trim();
  sor.toUpperCase();
  if (sor.length() == 0) return;

  sweepFut = false;                    // barmilyen parancs leallitja a sweepet

  // A sor szetvagasa parancsra es ertekre, pl. "P 1500" -> "P" es 1500
  String parancs = sor;
  int ertek = 0;
  int szokoz = sor.indexOf(' ');
  if (szokoz != -1) {
    parancs = sor.substring(0, szokoz);
    ertek = sor.substring(szokoz + 1).toInt();
  }

  if (parancs == "P")          impulzusKiad(ertek);
  else if (parancs == "A")     impulzusKiad(map(ertek, 0, 180, IMPULZUS_MIN, IMPULZUS_MAX));
  else if (parancs == "SWEEP") parancsSweep();
  else if (parancs == "CH")    parancsCsatorna(ertek);
  else if (parancs == "OFF")   parancsOff();
  else                         parancsHelp();
}

// =============================================================================
// 3. VEGREHAJTAS: az impulzus kiadasa
// =============================================================================

// Impulzus kiadasa a szervonak, a megengedett tartomanyon belul.
void impulzusKiad(int us) {
  impulzus = constrain(us, IMPULZUS_MIN, IMPULZUS_MAX);
  pwm.writeMicroseconds(csatorna, impulzus);
  Serial.print("CH");
  Serial.print(csatorna);
  Serial.print(" -> ");
  Serial.print(impulzus);
  Serial.println(" us");
}

void parancsSweep() {
  sweepFut = true;
  Serial.println("SWEEP indul (barmilyen parancs leallitja)");
}

void parancsCsatorna(int ch) {
  csatorna = constrain(ch, 0, 15);
  Serial.print("Csatorna: ");
  Serial.println(csatorna);
}

// A jel teljes kikapcsolasa: a szervo nem tart nyomatekot.
void parancsOff() {
  pwm.setPWM(csatorna, 0, 4096);
  Serial.print("CH");
  Serial.print(csatorna);
  Serial.println(" OFF");
}

void parancsHelp() {
  Serial.println("Parancsok:  P <us>   A <fok>   SWEEP   CH <n>   OFF   HELP");
  Serial.print("Csatorna: ");
  Serial.println(csatorna);
}

// SWEEP_UTEM_MS-onkent egy lepes oda-vissza a ket hatar kozott
void sweepUtem() {
  impulzus = impulzus + sweepIrany * SWEEP_LEPES_US;
  if (impulzus >= IMPULZUS_MAX) {
    impulzus = IMPULZUS_MAX;
    sweepIrany = -1;
  }
  if (impulzus <= IMPULZUS_MIN) {
    impulzus = IMPULZUS_MIN;
    sweepIrany = 1;
  }
  pwm.writeMicroseconds(csatorna, impulzus);
}

// =============================================================================
// FOCIKLUS:
// =============================================================================

void loop() {
  if (Serial.available() > 0) sorFeldolgoz();               // 2. resz

  if (sweepFut && millis() - utolsoSweep >= SWEEP_UTEM_MS) { // 3. resz
    utolsoSweep = millis();
    sweepUtem();
  }
}
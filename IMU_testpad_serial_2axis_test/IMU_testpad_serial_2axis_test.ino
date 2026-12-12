// IMU tesztpad - 2 tengelyes vezerles a soros konzolrol (X, Y)
//
// Parancsok (egy sor = egy parancs, kisbetuvel is jo):
//   AXIS X DEG 30, AXIS Y ADEG -10, SEC   a lepesek sorban, egymas utan
//   AXIS X DEG 30, AXIS Y ADEG -10, PAR   a lepesek egyszerre (ez az alapertelmezes)
//      DEG  = elfordulas a mostani celhoz kepest
//      ADEG = szog a HOME-hoz kepest
//   HOME                 minden tengely a HOME-ra
//   STOP                 megallas ott, ahol eppen tart
//   READ                 a kiadott es a mert szogek kiirasa
//   ZERO                 az enkoderek mostani erteke lesz a 0 (HOME-ban add ki)
//   SETHOME, SETHOME X   a mostani allas lesz a HOME, flash-be mentve (allo gepnel)
//   RESET                folytatas az E-stop felengedese utan
//   HELP                 sugo
//
// A program harom reszbol all:
//   1. ELOKESZITES      - konstansok, valtozok, setup()
//   2. SOROS PARANCSOK  - a sor beolvasasa es ertelmezese
//   3. VEGREHAJTAS      - a parancsok vegrehajtasa, a szervok mozgatasa, E-stop
// A vegen a loop() koti ossze a reszeket.

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>

// =============================================================================
// 1. ELOKESZITES
// =============================================================================

// --- Labak es I2C cimek ---
const int PIN_SDA   = 21;     // I2C adat
const int PIN_SCL   = 22;     // I2C orajel
const int PIN_ESTOP = 27;     // E-stop: NC gomb a GND-re, megnyomva HIGH
const int PIN_OE    = 25;     // PCA9685 kimenet-engedelyezes: HIGH = tiltva

const int CIM_PCA9685 = 0x40; // szervovezerlo
const int CIM_MUX     = 0x71; // I2C multiplexer (A0 = 3,3 V)
const int CIM_AS5600  = 0x36; // magneses enkoder

// --- Beallitasok ---
const int   UTEM_MS      = 20;    // vezerlesi utem: 20 ms = 50 Hz
const float SEBESSEG     = 30.0;  // legnagyobb szogsebesseg [fok/s]
const float TARTALEK     = 10.0;  // a szervo vegallasaitol ennyi fokot kihagyunk
const int   IMPULZUS_MIN = 500;   // impulzus a szervo 0 fokanal [us]
const int   IMPULZUS_MAX = 2500;  // impulzus a szervo maximumanal [us]
const int   MAX_LEPES    = 8;     // egy parancssorban legfeljebb ennyi lepes

// --- A tengelyek allando adatai (0 = X, 1 = Y) ---
const int TENGELY_DB = 2;
char  tengelyNev[TENGELY_DB]      = {'X', 'Y'};
float szervoTartomany[TENGELY_DB] = {180, 180};  // [fok]
float homeAlap[TENGELY_DB]        = {90, 90};    // HOME szervoszog, ha nincs mentve [fok]
int   pcaCsatorna[TENGELY_DB]     = {0, 1};      // PCA9685 kimenet
int   muxCsatorna[TENGELY_DB]     = {0, 1};      // multiplexer csatorna

// --- A tengelyek valtozo adatai ---
float homeSzervo[TENGELY_DB];    // a HOME-hoz tartozo szervoszog [fok]
float cel[TENGELY_DB];           // celpozicio a HOME-hoz kepest [fok]
float kiadott[TENGELY_DB];       // a szervonak eppen kiadott pozicio [fok]
float enkoderNulla[TENGELY_DB];  // az enkoder szoge HOME-ban (ZERO parancs) [fok]

// --- Az eppen futo mozgasparancs lepesei ---
enum class LepesAllapot { VAR, FUT, KESZ };   // var / fut / kesz

int   lepesDb = 0;               // hany lepes van (0 = nincs futo parancs)
int   lepesTengely[MAX_LEPES];   // melyik tengely
float lepesSzog[MAX_LEPES];      // a megadott szog
bool  lepesAbszolut[MAX_LEPES];  // true = ADEG, false = DEG
LepesAllapot lepesAllapot[MAX_LEPES];
bool  parhuzamos = true;         // true = PAR, false = SEC

// --- Egyeb ---
bool estopAktiv = false;         // E-stop allapot (RESET-ig marad)
unsigned long utolsoUtem = 0;    // mikor futott utoljara a mozgas utem [ms]

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(CIM_PCA9685);
Preferences flash;

void setup() {
  // Amig minden be nincs allitva, a szervok nem kapnak jelet.
  pinMode(PIN_OE, OUTPUT);
  digitalWrite(PIN_OE, HIGH);
  pinMode(PIN_ESTOP, INPUT_PULLUP);

  Serial.begin(115200);
  Serial.setTimeout(50);

  Wire.begin(PIN_SDA, PIN_SCL);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);

  // A mentett HOME ertekek betoltese a flash-bol (ha nincs: alapertek).
  flash.begin("imutestpad", false);
  for (int i = 0; i < TENGELY_DB; i++) {
    String kulcs = String("home") + tengelyNev[i];       // "homeX", "homeY"
    homeSzervo[i] = flash.getFloat(kulcs.c_str(), homeAlap[i]);
  }
  flash.end();

  // Kezdoallapot: minden tengely a HOME-on.
  for (int i = 0; i < TENGELY_DB; i++) {
    cel[i] = 0;
    kiadott[i] = 0;
    enkoderNulla[i] = 0;
    szervoKiad(i);
  }

  // A kimenetek engedelyezese, ha az E-stop nincs megnyomva.
  if (digitalRead(PIN_ESTOP) == HIGH) {
    estopAktiv = true;
    Serial.println("E-STOP MEGNYOMVA - engedd fel, majd RESET");
  } else {
    digitalWrite(PIN_OE, LOW);
  }

  utolsoUtem = millis();
  Serial.println("KESZ. HELP a parancsokhoz.");
}

// =============================================================================
// 2. SOROS PARANCSOK: beolvasas es ertelmezes
// =============================================================================

// Beolvas egy sort, es meghivja a hozza tartozo vegrehajto fuggvenyt.
void sorFeldolgoz() {
  String sor = Serial.readStringUntil('\n');
  sor.trim();                 // szokozok es sorvege le
  sor.toUpperCase();          // igy a kisbetus parancs is jo
  if (sor.length() == 0) return;

  if (sor.startsWith("AXIS"))         mozgasErtelmez(sor);
  else if (sor == "HOME")             parancsHome();
  else if (sor == "STOP")             parancsStop();
  else if (sor == "READ")             parancsRead();
  else if (sor == "ZERO")             parancsZero();
  else if (sor.startsWith("SETHOME")) parancsSetHome(sor);
  else if (sor == "RESET")            parancsReset();
  else if (sor == "HELP")             parancsHelp();
  else Serial.println("ISMERETLEN PARANCS");
}

// "AXIS X DEG 30, AXIS Y ADEG -10, SEC" -> a lepesek listaja es a mod (SEC/PAR)
void mozgasErtelmez(String sor) {
  if (estopAktiv) {
    Serial.println("E-STOP AKTIV");
    return;
  }
  lepesDb = 0;
  parhuzamos = true;

  while (sor.length() > 0) {
    // A kovetkezo vesszoig tarto darab levagasa.
    String darab;
    int vesszo = sor.indexOf(',');
    if (vesszo == -1) {
      darab = sor;
      sor = "";
    } else {
      darab = sor.substring(0, vesszo);
      sor = sor.substring(vesszo + 1);
    }
    darab.trim();

    if (darab == "SEC") {
      parhuzamos = false;
    } else if (darab == "PAR") {
      parhuzamos = true;
    } else if (darab.startsWith("AXIS") && lepesDb < MAX_LEPES) {
      // pl. darab = "AXIS X DEG 30"
      String resz = darab.substring(4);   // " X DEG 30"
      resz.trim();                        // "X DEG 30"
      int tengely = tengelySzam(resz.charAt(0));
      resz = resz.substring(1);
      resz.trim();                        // "DEG 30"
      int szokoz = resz.indexOf(' ');

      if (tengely != -1) {
        lepesTengely[lepesDb]  = tengely;
        lepesAbszolut[lepesDb] = resz.startsWith("ADEG");
        lepesSzog[lepesDb]     = resz.substring(szokoz + 1).toFloat();
        lepesAllapot[lepesDb]  = LepesAllapot::VAR;
        lepesDb++;
      }
    }
  }

  Serial.print("INDUL: ");
  Serial.print(lepesDb);
  if (parhuzamos) Serial.println(" lepes (PAR)");
  else            Serial.println(" lepes (SEC)");
}

// A tengely betujebol a sorszama (X = 0, Y = 1). Ismeretlen betu: -1.
int tengelySzam(char betu) {
  for (int i = 0; i < TENGELY_DB; i++) {
    if (tengelyNev[i] == betu) return i;
  }
  return -1;
}

// =============================================================================
// 3. VEGREHAJTAS: a kimenet meghatarozasa es kiadasa
// =============================================================================

// --- Szervo ---
// Pozicio (HOME-hoz kepest) -> szervoszog -> impulzus -> PCA9685
void szervoKiad(int i) {
  float szog = homeSzervo[i] + kiadott[i];
  szog = constrain(szog, TARTALEK, szervoTartomany[i] - TARTALEK);  // vegallasok vedelme
  int impulzus = round(IMPULZUS_MIN + (IMPULZUS_MAX - IMPULZUS_MIN) * szog / szervoTartomany[i]);
  pwm.writeMicroseconds(pcaCsatorna[i], impulzus);
}

// --- Mozgas ---
// Indulhat-e a k. lepes?
//   SEC: ha az elozo lepes kesz
//   PAR: ha ugyanennek a tengelynek minden korabbi lepese kesz
bool lepesIndulhat(int k) {
  if (!parhuzamos) {
    if (k == 0) return true;
    return lepesAllapot[k - 1] == LepesAllapot::KESZ;
  }
  for (int j = 0; j < k; j++) {
    if (lepesTengely[j] == lepesTengely[k] && lepesAllapot[j] != LepesAllapot::KESZ) return false;
  }
  return true;
}

// A k. lepes inditasa: az uj cel kiszamitasa es korlatozasa.
void lepesIndit(int k) {
  int i = lepesTengely[k];
  if (lepesAbszolut[k]) cel[i] = lepesSzog[k];             // ADEG: ez lesz a cel
  else                  cel[i] = cel[i] + lepesSzog[k];    // DEG: hozzaadjuk

  // A cel ne vigye a szervot a tartalekon tulra.
  float minCel = TARTALEK - homeSzervo[i];
  float maxCel = szervoTartomany[i] - TARTALEK - homeSzervo[i];
  cel[i] = constrain(cel[i], minCel, maxCel);

  lepesAllapot[k] = LepesAllapot::FUT;
  Serial.print("  CEL ");
  Serial.print(tengelyNev[i]);
  Serial.print(" = ");
  Serial.println(cel[i], 1);
}

// 20 ms-onkent fut: a lepesek kezelese, majd a szervok leptetese a cel fele.
void mozgasUtem() {
  // a) A futo lepes kesz, ha a tengelye elerte a celt.
  for (int k = 0; k < lepesDb; k++) {
    int i = lepesTengely[k];
    if (lepesAllapot[k] == LepesAllapot::FUT && kiadott[i] == cel[i]) lepesAllapot[k] = LepesAllapot::KESZ;
  }

  // b) A varakozo lepesek inditasa, ha mar lehet.
  for (int k = 0; k < lepesDb; k++) {
    if (lepesAllapot[k] == LepesAllapot::VAR && lepesIndulhat(k)) lepesIndit(k);
  }

  // c) Ha minden lepes kesz, vege a parancsnak.
  if (lepesDb > 0) {
    bool mindKesz = true;
    for (int k = 0; k < lepesDb; k++) {
      if (lepesAllapot[k] != LepesAllapot::KESZ) mindKesz = false;
    }
    if (mindKesz) {
      lepesDb = 0;
      Serial.println("OK KESZ");
    }
  }

  // d) A kiadott pozicio leptetese a cel fele (legfeljebb SEBESSEG * 20 ms),
  //    es kiadas a szervokra.
  float maxLepes = SEBESSEG * UTEM_MS / 1000.0;
  for (int i = 0; i < TENGELY_DB; i++) {
    float kulonbseg = cel[i] - kiadott[i];
    if (fabs(kulonbseg) <= maxLepes) kiadott[i] = cel[i];
    else if (kulonbseg > 0)          kiadott[i] = kiadott[i] + maxLepes;
    else                             kiadott[i] = kiadott[i] - maxLepes;
    szervoKiad(i);
  }
}

// --- Parancsok ---
// HOME: minden tengely a 0 poziciora, egyszerre (mint egy "AXIS ... ADEG 0, PAR").
void parancsHome() {
  if (estopAktiv) {
    Serial.println("E-STOP AKTIV");
    return;
  }
  lepesDb = 0;
  parhuzamos = true;
  for (int i = 0; i < TENGELY_DB; i++) {
    lepesTengely[i]  = i;
    lepesSzog[i]     = 0;
    lepesAbszolut[i] = true;
    lepesAllapot[i]  = LepesAllapot::VAR;
    lepesDb++;
  }
  Serial.println("INDUL: HOME");
}

// STOP: megallas ott, ahol eppen tart.
void parancsStop() {
  lepesDb = 0;
  for (int i = 0; i < TENGELY_DB; i++) cel[i] = kiadott[i];
  Serial.println("OK STOP");
}

// READ: a kiadott pozicio, a szervoszog es az enkoderrel mert szog kiirasa.
void parancsRead() {
  for (int i = 0; i < TENGELY_DB; i++) {
    Serial.print(tengelyNev[i]);
    Serial.print("  kiadott = ");
    Serial.print(kiadott[i], 1);
    Serial.print("  szervo = ");
    Serial.print(homeSzervo[i] + kiadott[i], 1);
    Serial.print("  mert = ");
    Serial.println(mertSzog(i), 1);
  }
}

// ZERO: az enkoderek mostani szoge lesz a 0.
void parancsZero() {
  for (int i = 0; i < TENGELY_DB; i++) enkoderNulla[i] = enkoderFok(i);
  Serial.println("OK ZERO");
}

// SETHOME vagy SETHOME X: a mostani allas lesz a HOME, flash-be mentve.
// A szervo nem mozdul, csak a nullpont kerul oda, ahol eppen all.
void parancsSetHome(String sor) {
  String betu = sor.substring(7);     // a "SETHOME" utani resz
  betu.trim();

  flash.begin("imutestpad", false);
  for (int i = 0; i < TENGELY_DB; i++) {
    if (betu.length() == 0 || betu.charAt(0) == tengelyNev[i]) {
      homeSzervo[i] = homeSzervo[i] + kiadott[i];   // a mostani szervoszog
      kiadott[i] = 0;
      cel[i] = 0;
      String kulcs = String("home") + tengelyNev[i];
      flash.putFloat(kulcs.c_str(), homeSzervo[i]);

      Serial.print("OK SETHOME ");
      Serial.print(tengelyNev[i]);
      Serial.print(" = ");
      Serial.print(homeSzervo[i], 1);
      Serial.println(" fok");
    }
  }
  flash.end();
}

// RESET: folytatas az E-stop utan (csak felengedett gombnal).
void parancsReset() {
  if (digitalRead(PIN_ESTOP) == HIGH) {
    Serial.println("ELOBB ENGEDD FEL AZ E-STOPOT");
    return;
  }
  estopAktiv = false;
  digitalWrite(PIN_OE, LOW);
  Serial.println("OK RESET");
}

void parancsHelp() {
  Serial.println("Mozgas: AXIS <X|Y> DEG|ADEG <szog>, AXIS ..., SEC|PAR");
  Serial.println("Egyeb:  HOME  STOP  READ  ZERO  SETHOME [X|Y]  RESET  HELP");
}

// --- Enkoder (AS5600 a multiplexeren keresztul) ---
// Az i. tengely enkoderenek szoge (0..360 fok).
float enkoderFok(int i) {
  // A multiplexer csatornajanak kivalasztasa.
  Wire.beginTransmission(CIM_MUX);
  Wire.write(1 << muxCsatorna[i]);
  Wire.endTransmission();

  // A RAW ANGLE regiszter (0x0C es 0x0D) kiolvasasa.
  Wire.beginTransmission(CIM_AS5600);
  Wire.write(0x0C);
  Wire.endTransmission(false);
  Wire.requestFrom(CIM_AS5600, 2);
  int felso = Wire.read();
  int also  = Wire.read();
  int nyers = (felso & 0x0F) * 256 + also;    // 0..4095

  return nyers * 360.0 / 4096.0;
}

// A mert szog a HOME-hoz kepest (-180..180 fok).
float mertSzog(int i) {
  float szog = enkoderFok(i) - enkoderNulla[i];
  if (szog >= 180)  szog = szog - 360;
  if (szog < -180)  szog = szog + 360;
  return szog;
}

// --- E-stop ---
// Megnyomva (vagy ha a vezetek elszakad) a lab HIGH: azonnal leallunk.
void estopFigyel() {
  if (digitalRead(PIN_ESTOP) == HIGH && !estopAktiv) {
    digitalWrite(PIN_OE, HIGH);                          // a szervok nem kapnak jelet
    lepesDb = 0;                                         // a futo parancs torlese
    for (int i = 0; i < TENGELY_DB; i++) cel[i] = kiadott[i];
    estopAktiv = true;
    Serial.println("E-STOP!");
  }
}

// =============================================================================
// FOCIKLUS: 
// =============================================================================
void loop() {
  estopFigyel();                                 // 3. resz: E-stop figyelese

  if (Serial.available() > 0) sorFeldolgoz();    // 2. resz: parancs beolvasasa

  if (millis() - utolsoUtem >= UTEM_MS) {        // 3. resz: 20 ms-onkent mozgas
    utolsoUtem = utolsoUtem + UTEM_MS;
    mozgasUtem();
  }
}
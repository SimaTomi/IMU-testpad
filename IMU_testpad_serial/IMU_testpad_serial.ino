//  Cel: 3 tengelyes gimbal vezerlese konzolrol.
//  Tervezett parancsok:
//    AXIS Y DEG 30, AXIS Z DEG 50, SEC     (sorban)
//    AXIS Z ADEG 60, AXIS X DEG -10, PAR    (egyszerre)
//    HOME, READ, STOP, RESET, HELP, ZERO

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

const int8_t PIN_SDA   = 21;   // I2C adat
const int8_t PIN_SCL   = 22;   // I2C orajel
const int8_t PIN_ESTOP = 27;   // veszleallito gomb (E-STOP)
const int8_t PIN_OE    = 25;   // servo driver kimenet-engedelyezes (OE)

const uint8_t I2C_CIM_PCA9685 = 0x40; // servo driver
const uint8_t I2C_CIM_MUX     = 0x71; // I2C multiplexer (A0 = 3,3 V)
const uint8_t I2C_CIM_AS5600  = 0x36; // magneses enkoder

Adafruit_PWMServoDriver pwm(I2C_CIM_PCA9685, Wire);

const uint8_t TENGELY_DB = 3;
const uint8_t PARANCS_PUFFER_MERET = 128; // ennyi karakter fer ki 1 sorba
const uint8_t MAX_LEPES = 8;              // ennyi a max ami elfer egy parancssorban

const uint32_t TICK_MS = 20;                 // vezerlesi ciklus: 50 Hz
const float SEBESSEG_FOK_MP = 10.0f;         // max. szogsebesseg [fok/s]

const float    KESZ_TOLERANCIA_FOK = 2.0f;                   // buffer amikor meg "odaert"
const uint32_t KESZ_IDOTUL_MS      = 2000;                   // ennyi ideig varunk az odaerkezesre
const uint16_t KESZ_IDOTUL_TICK    = KESZ_IDOTUL_MS / TICK_MS;

// ===================== TENGELYEK =============================================
// Allando adatok tengelyenkent
struct TengelyKonfig {
  char     nev;              // X,Y,Z
  float    tartomanyFok;     // 180 vagy 270
  float    homeServoFok;     // a servo szoge, amikor a tengely a 0 fokon van
  float    minFok;           
  float    maxFok;
  int8_t   servoIrany;       // +1 vagy -1
  int8_t   enkoderIrany;     // +1 vagy -1

  int8_t   muxCsatorna;      // melyik mux csatornan van az enkoder
  int8_t   pcaCsatorna;      // melyik PCA9685 csatornan van a servo
  uint16_t impulzusMinUs;    // impulzusszelesseg a servo 0 fokanal
  uint16_t impulzusMaxUs;    // impulzusszelesseg a servo maximumanal
};

const TengelyKonfig TENGELY[TENGELY_DB] = {
  //  nev  tartomany home   min    max   servoIr encIr  mux  pca  usMin usMax
  { 'X',  180,       90,   -85,    85,   +1,     +1,    0,   0,  500, 2500 },
  { 'Y',  180,       90,   -85,    85,   +1,     +1,    1,   1,  500, 2500 },
  { 'Z',  270,      135,  -130,   130,   +1,     +1,    2,   2,  500, 2500 }
};

// Valtozo adatok tengelyenkent.
struct TengelyAllapot {
  float mert;                // enkoderrol mert szog (HOME-hoz kepest)
  bool  mertErvenyes;        
  float kiadott;             
  float cel;
  float nullaFok;            // HOME helyzet enkoder szoge                 
};

TengelyAllapot allapot[TENGELY_DB];

bool     nullazva[TENGELY_DB];   // volt-e ZERO parancs
uint16_t varTick[TENGELY_DB];    // hany tick ota nem er oda

// ===================== VALTOZOK ==============================================
char parancsPuffer[PARANCS_PUFFER_MERET];
uint8_t parancsHossz = 0;
bool parancsTulHosszu = false;

uint32_t utolsoTick = 0;

// ===================== SEGEDFUGGVENYEK =======================================
// MOZGAS PARANCS:
enum class Mod {
  SEC, 
  PAR 
}; // sorban / egyszerre

struct Lepes {
  uint8_t tengely;
  float   szog;          // DEG: elfordulas, ADEG: abszolut pozicio (HOME-hoz kepest)
  bool    abszolut;      // true: ADEG, false: DEG
};

enum class GepAllapot {
  IDLE, 
  MOVING, 
  FAULT 
};

enum class LepesAllapot {
  VAR, 
  FUT, 
  KESZ 
};     

struct Feladat {                                // az eppen futo parancs
  Lepes        lepesek[MAX_LEPES];
  LepesAllapot lepesAllapot[MAX_LEPES];
  uint8_t      db;                              // lepesek szama
  Mod          mod;
};

GepAllapot gepAllapot = GepAllapot::IDLE;
Feladat    feladat;

// Az uj celpozicio (HOME-hoz kepest) a lepes tipusa szerint.
float celSzamol(float jelenlegiCel, const Lepes& lepes) {
  if (lepes.abszolut) return lepes.szog;       // ADEG: ez lesz a pozicio
  return jelenlegiCel + lepes.szog;            // DEG: hozzaadjuk a mostanihoz
}



// Levagja a szokozoket es tabulatorokat a sor elejerol es vegerol.
char* szokozokLevag(char* s) {
  while (*s == ' ' || *s == '\t') 
    s++;
  size_t n = strlen(s);
  while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == '\t')) {
    s[n - 1] = '\0';
    n--;
  }
  return s;
}

// Igaz ha a ket szoveg teljesen egyezik.
bool egyezik(const char* sor, const char* parancs) {
  return strcmp(sor, parancs) == 0;
}

// Igaz ha a sor a megadott elotaggal kezdodik.
bool eleje(const char* sor, const char* elotag) {
  return strncmp(sor, elotag, strlen(elotag)) == 0;
}

// A tengely betujebol (X, Y, Z) az index a matrixban. Ismeretlen betu: -1.
int tengelyIndex(char betu) {
  for (uint8_t i = 0; i < TENGELY_DB; i++) {
    if (TENGELY[i].nev == betu) return i;
  }
  return -1;
}


// Matematikai atszamolos fuggvenyek:
// Pozicio (HOME-hoz kepest) -> servo szog (0..tartomanyFok)
float servoSzog(uint8_t i, float pozicioFok) {
  return TENGELY[i].homeServoFok + TENGELY[i].servoIrany * pozicioFok;
}

// Servo szog -> impulzusszelesseg mikroszekundumban
uint16_t impulzusUs(uint8_t i, float servoFok) {
  const TengelyKonfig& t = TENGELY[i];
  float us = t.impulzusMinUs + (t.impulzusMaxUs - t.impulzusMinUs) * servoFok / t.tartomanyFok;
  return (uint16_t)(us + 0.5f);                  // kerekites
}


// A tengely kiadott poziciojat servo impulzussa alakitja es kiadja a PCA9685-nek.
void servoKiad(uint8_t i) {
  float poz = constrain(allapot[i].kiadott, TENGELY[i].minFok, TENGELY[i].maxFok);
  float szog = servoSzog(i, poz);
  szog = constrain(szog, 0.0f, TENGELY[i].tartomanyFok);
  pwm.writeMicroseconds(TENGELY[i].pcaCsatorna, impulzusUs(i, szog));
}

// Teszt: kiirja, melyik I2C cimen van eszkoz.
void i2cScan() {
  Serial.println("I2C scan:");
  for (uint8_t cim = 1; cim < 127; cim++) {
    Wire.beginTransmission(cim);
    if (Wire.endTransmission() == 0) Serial.printf("  0x%02X\n", cim);
  }
}

// E-stop figyeles: HIGH = megnyomva (vagy szakadas).
void estopEllenoriz() {
  if (digitalRead(PIN_ESTOP) == HIGH && gepAllapot != GepAllapot::FAULT) {
    Serial.println("ESTOP");
    hibaAllapotba();
  }
}


// AS5600 nyers ertek (0..4095) -> fok (0..360)
float enkoderFok(uint16_t nyers) {
  return nyers * 360.0f / 4096.0f;
}

// Tetszoleges szog -> [-180, 180) tartomanyba
float szogNormalizal(float fok) {
  while (fok >= 180.0f) fok -= 360.0f;
  while (fok < -180.0f) fok += 360.0f;
  return fok;
}

// Nyers enkoder ertek -> pozicio a HOME-hoz kepest
float mertSzog(uint8_t i, uint16_t nyers, float nullaFok) {
  return szogNormalizal(enkoderFok(nyers) - nullaFok) * TENGELY[i].enkoderIrany;
}


// AS5600 fuggvenyek:
// A multiplexer adott csatornajat kapcsolja be (a tobbi kikapcsol).
void muxValaszt(uint8_t csatorna) {
  Wire.beginTransmission(I2C_CIM_MUX);
  Wire.write((uint8_t)(1 << csatorna));
  Wire.endTransmission();
}

// AS5600 nyers szog (0..4095). Igaz, ha az olvasas sikerult.
bool enkoderOlvas(uint8_t i, uint16_t& nyers) {
  muxValaszt(TENGELY[i].muxCsatorna);
  Wire.beginTransmission(I2C_CIM_AS5600);
  Wire.write((uint8_t)0x0C);                         
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)I2C_CIM_AS5600, 2) != 2) return false;
  uint8_t fel = Wire.read();
  uint8_t al  = Wire.read();
  nyers = ((uint16_t)(fel & 0x0F) << 8) | al;
  return true;
}

// Magnes allapot: 0 = rendben, 1 = nincs, 2 = tul gyenge, 3 = tul eros, -1 = olvasasi hiba
int8_t enkoderMagnes(uint8_t i) {
  muxValaszt(TENGELY[i].muxCsatorna);
  Wire.beginTransmission(I2C_CIM_AS5600);
  Wire.write((uint8_t)0x0B);                         // STATUS regiszter
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((int)I2C_CIM_AS5600, 1) != 1) return -1;
  uint8_t st = Wire.read();
  if (!(st & 0x20)) return 1;                        // MD: nincs magnes
  if (st & 0x10)    return 2;                        // ML: tul gyenge
  if (st & 0x08)    return 3;                        // MH: tul eros
  return 0;
}

const char* magnesSzoveg(int8_t m) {
  switch (m) {
    case 0:  return "OK";
    case 1:  return "NINCS";
    case 2:  return "GYENGE";
    case 3:  return "EROS";
    default: return "HIBA";
  }
}

// Mind a harom enkodert beolvassa es frissiti a mert szogeket.
void enkoderekFrissit() {
  for (uint8_t i = 0; i < TENGELY_DB; i++) {
    uint16_t nyers;
    allapot[i].mertErvenyes = enkoderOlvas(i, nyers);
    if (allapot[i].mertErvenyes)
      allapot[i].mert = mertSzog(i, nyers, allapot[i].nullaFok);
  }
}


//Fix utemu ciklus delay() nelkul:
// Minden tengely kiadott poziciojat egy lepessel kozelitjuk a celhoz.
void kiadottLeptet(float dt) {
  float maxLepes = SEBESSEG_FOK_MP * dt;
  for (uint8_t i = 0; i < TENGELY_DB; i++) {
    float kulonbseg = allapot[i].cel - allapot[i].kiadott;
    if (fabsf(kulonbseg) <= maxLepes)
      allapot[i].kiadott = allapot[i].cel;                      // elertuk a celt
    else
      allapot[i].kiadott += (kulonbseg > 0) ? maxLepes : -maxLepes;
  }
}

// Igaz, ha valamelyik tengely meg nem erte el a celt.
bool mozog() {
  for (uint8_t i = 0; i < TENGELY_DB; i++) {
    if (fabsf(allapot[i].cel - allapot[i].kiadott) > 0.001f) return true;
  }
  return false;
}




// Kesz-e a tengely? Enkoderes megerosites is.
bool tengelyKesz(uint8_t i) {
  if (fabsf(allapot[i].cel - allapot[i].kiadott) > 0.001f) return false;
  if (!nullazva[i]) return true;
  return allapot[i].mertErvenyes &&
         fabsf(allapot[i].cel - allapot[i].mert) <= KESZ_TOLERANCIA_FOK;
}

// Ha a kiadott mar elerte a celt, de az enkoder nem erositi meg, szamoljuk az idot.
void idotullEllenoriz() {
  for (uint8_t i = 0; i < TENGELY_DB; i++) {
    bool kiadottKesz = fabsf(allapot[i].cel - allapot[i].kiadott) <= 0.001f;
    bool varunk = (gepAllapot == GepAllapot::MOVING) && kiadottKesz && !tengelyKesz(i);
    if (!varunk) { varTick[i] = 0; continue; }
    if (++varTick[i] >= KESZ_IDOTUL_TICK) {
      Serial.printf("NEM ERTE EL: %c\n", TENGELY[i].nev);
      hibaAllapotba();
      return;
    }
  }
}


// Egy lepes celjanak beallitasa (DEG: hozzaad, ADEG: felulir).
void celBeallit(const Lepes& lepes) {
  uint8_t i = lepes.tengely;
  allapot[i].cel = celSzamol(allapot[i].cel, lepes);
  Serial.printf("  CEL %c = %.1f\n", TENGELY[i].nev, allapot[i].cel);
}

// Elindulhat-e a k. lepes?
//  SEC: ha az elozo lepes (barmelyik tengelye) kesz
//  PAR: ha ugyanannak a tengelynek az elozo lepesei mind kesz vannak
bool lepesIndulhat(uint8_t k) {
  if (feladat.mod == Mod::SEC) {
    return k == 0 || feladat.lepesAllapot[k - 1] == LepesAllapot::KESZ;
  }
  for (uint8_t j = 0; j < k; j++) {
    if (feladat.lepesek[j].tengely == feladat.lepesek[k].tengely &&
        feladat.lepesAllapot[j] != LepesAllapot::KESZ) return false;
  }
  return true;
}

void feladatBefejez() {
  gepAllapot = GepAllapot::IDLE;
  Serial.println("OK KESZ");
}

// Minden tickben fut, amig MOVING az allapot.
void feladatFrissit() {
  // 1. Amelyik lepes mozgott, es a tengelye odaert, az kesz.
  for (uint8_t k = 0; k < feladat.db; k++) {
    if (feladat.lepesAllapot[k] == LepesAllapot::FUT && tengelyKesz(feladat.lepesek[k].tengely))
      feladat.lepesAllapot[k] = LepesAllapot::KESZ;
  }

  // 2. Amelyik lepes mar indulhat, azt elinditjuk.
  for (uint8_t k = 0; k < feladat.db; k++) {
    if (feladat.lepesAllapot[k] == LepesAllapot::VAR && lepesIndulhat(k)) {
      celBeallit(feladat.lepesek[k]);
      feladat.lepesAllapot[k] = LepesAllapot::FUT;
    }
  }

  // 3. Ha minden lepes kesz, vege a feladatnak.
  for (uint8_t k = 0; k < feladat.db; k++) {
    if (feladat.lepesAllapot[k] != LepesAllapot::KESZ) return;
  }
  feladatBefejez();
}

void feladatIndit(const Lepes* lepesek, uint8_t db, Mod mod) {
  for (uint8_t k = 0; k < db; k++) {
    feladat.lepesek[k] = lepesek[k];
    feladat.lepesAllapot[k] = LepesAllapot::VAR;
  }
  feladat.db = db;
  feladat.mod = mod;

  Serial.printf("OK INDUL %s, %u lepes\n", mod == Mod::SEC ? "SEC" : "PAR", db);

  gepAllapot = GepAllapot::MOVING;
  feladatFrissit();                       // az elso lepesek azonnal indulnak
}

// A hardveres e-stop (PIN_ESTOP) vagy egy hiba ezt fogja hivni.
void hibaAllapotba() {
  digitalWrite(PIN_OE, HIGH);                       // kimenetek tiltasa
  for (uint8_t i = 0; i < TENGELY_DB; i++) allapot[i].cel = allapot[i].kiadott;
  gepAllapot = GepAllapot::FAULT;
  Serial.println("FAULT");
}



// Ez fut le minden tickben (20 ms).
void ciklus() {
  static uint8_t szamlalo = 0;               // IDEIGLENES kiiras
  static bool mozgottKorabban = false;       // IDEIGLENES kiiras

  kiadottLeptet(TICK_MS / 1000.0f);
  for (uint8_t i = 0; i < TENGELY_DB; i++) 
    servoKiad(i);
  
  enkoderekFrissit();
  idotullEllenoriz();

  bool mozgas = mozog();
  if (mozgas) {
    if (++szamlalo >= 5) { szamlalo = 0; kiadottKiir(); }   // 100 ms-onkent
  } else {
    szamlalo = 0;
    if (mozgottKorabban) kiadottKiir();                     // a veg erteke
  }
  mozgottKorabban = mozgas;

  if(gepAllapot == GepAllapot::MOVING)
    feladatFrissit();
}

// IDEIGLENES: a kiadott poziciok kiirasa
void kiadottKiir() {
  Serial.printf("X=%.1f Y=%.1f Z=%.1f\n",
                allapot[0].kiadott, allapot[1].kiadott, allapot[2].kiadott);
}

// ===================== PARANCSOK ============================================
void parancsHelp() {
  Serial.println("Mozgas: AXIS <X|Y|Z> (A)DEG <szog>, AXIS ..., <SEC|PAR>");
  Serial.println("Egyeb:  HOME  ZERO  READ  STOP  RESET  HELP");
}

// HOME: minden tengely a 0 poziciora (ADEG 0), egyszerre.
void parancsHome() {
  if (gepAllapot == GepAllapot::FAULT) return;

  Lepes lepesek[TENGELY_DB];
  for (uint8_t i = 0; i < TENGELY_DB; i++) {
    lepesek[i].tengely = i;
    lepesek[i].szog = 0.0f;
    lepesek[i].abszolut = true;
  }
  feladatIndit(lepesek, TENGELY_DB, Mod::PAR);
}

// STOP: ott allunk meg, ahol eppen tartunk.
void parancsStop() {
  for (uint8_t i = 0; i < TENGELY_DB; i++) allapot[i].cel = allapot[i].kiadott;
  gepAllapot = GepAllapot::IDLE;
  Serial.println("OK STOP");
}

void parancsRead() {
  enkoderekFrissit();
  for (uint8_t i = 0; i < TENGELY_DB; i++) {
    int8_t m = enkoderMagnes(i);
    if (allapot[i].mertErvenyes)
      Serial.printf("%c mert=%.1f kiadott=%.1f magnes=%s\n",
                    TENGELY[i].nev, allapot[i].mert, allapot[i].kiadott, magnesSzoveg(m));
    else
      Serial.printf("%c nincs enkoder valasz\n", TENGELY[i].nev);
  }
}

// RESET: kilepes a FAULT allapotbol.
void parancsReset() {
  if (gepAllapot != GepAllapot::FAULT) return;
  if (digitalRead(PIN_ESTOP) == HIGH) {
    Serial.println("ESTOP MEG AKTIV");
    return;
  }
  digitalWrite(PIN_OE, LOW);                        // kimenetek engedelyezese
  gepAllapot = GepAllapot::IDLE;
  Serial.println("OK RESET");
}

// ZERO: a jelenlegi fizikai allas lesz a 0 (HOME utan, megallt gimbalnal add ki).
void parancsZero() {
  if (gepAllapot == GepAllapot::FAULT) return;
  for (uint8_t i = 0; i < TENGELY_DB; i++) {
    uint16_t nyers;
    if (enkoderOlvas(i, nyers)) {
      allapot[i].nullaFok = enkoderFok(nyers);
      nullazva[i] = true;
    }
  }
  Serial.println("OK ZERO");
}


// "AXIS Y DEG 30, AXIS Z DEG 50, SEC" -> lepesek tomb + lepesek szama + mod
void mozgasErtelmez(char* sor, Lepes* lepesek, uint8_t& db, Mod& mod) {
  db = 0;
  mod = Mod::PAR;

  char* szint1 = nullptr;                                   // vesszo szintu darabolas
  for (char* szakasz = strtok_r(sor, ",", &szint1);
       szakasz != nullptr;
       szakasz = strtok_r(nullptr, ",", &szint1)) {

    char* szint2 = nullptr;                                 // szokoz szintu darabolas
    char* elso = strtok_r(szakasz, " \t", &szint2);

    if (egyezik(elso, "AXIS")) {
      char* betu = strtok_r(nullptr, " \t", &szint2);
      char* kulcsszo = strtok_r(nullptr, " \t", &szint2);
      char* ertek = strtok_r(nullptr, " \t", &szint2);

      lepesek[db].tengely = (uint8_t)tengelyIndex(betu[0]);
      lepesek[db].szog = atof(ertek);
      lepesek[db].abszolut = egyezik(kulcsszo, "ADEG");
      db++;
    }
    else if (egyezik(elso, "SEC"))
      mod = Mod::SEC;
    else
      mod = Mod::PAR;
  }
}

void parancsAxis(char* sor) {
  Lepes   lepesek[MAX_LEPES];
  uint8_t db;
  Mod     mod;

  if (gepAllapot == GepAllapot::FAULT) return;     // hibaban nem mozgunk

  mozgasErtelmez(sor, lepesek, db, mod);
  feladatIndit(lepesek, db, mod);
}

// ===================== SOROLVASO =============================================
// Ezt hivjuk, ha egy teljes sor megerkezett.
void feldolgozSor(char* sor) {
  sor = szokozokLevag(sor);
  if (*sor == '\0') return;                       // csak szokozok voltak

  if (egyezik(sor, "HELP"))    
    parancsHelp();
  else if (eleje(sor, "AXIS"))      parancsAxis(sor);
  else if (egyezik(sor, "HOME"))    parancsHome();
  else if (egyezik(sor, "STOP"))    parancsStop();
  else if (egyezik(sor, "RESET"))   parancsReset();
  else if (egyezik(sor, "FAULT"))   hibaAllapotba();
  else if (egyezik(sor, "SCAN"))    i2cScan();
  else if (egyezik(sor, "READ"))    parancsRead();
  else if (egyezik(sor, "ZERO"))    parancsZero();
}

// Nem blokkolo sorolvaso. Csak azt dolgozza fel amit epp beirtunk a konzolba. A feldolgozashoz nem varja meg hogy a teljes parancsot beirjuk, karakterenkent kezdi feltolteni a puffert.
void sorolvaso() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\r') continue;                       // Windows sorvege: eldobjuk

    if (c == '\n') {                               // a sor vege: kesz a parancs
      parancsPuffer[parancsHossz] = '\0';          // string lezaro

      if (parancsTulHosszu)      
        Serial.println("SOR TUL HOSSZU!");
      else if (parancsHossz > 0) 
        feldolgozSor(parancsPuffer);
      
      parancsHossz = 0;
      parancsTulHosszu = false;
    }

    else if (parancsHossz < PARANCS_PUFFER_MERET - 1) {
      parancsPuffer[parancsHossz++] = (char)toupper((unsigned char)c); // feltoltjuk a puffert a karakterekkel
    }

    else {
      parancsTulHosszu = true;                     // nem fer be, a sort eldobjuk
    }

  }
}


void setup() {
  // 1. Kimenetek tiltva, amig minden be nincs allitva.
  pinMode(PIN_OE, OUTPUT);
  digitalWrite(PIN_OE, HIGH);
  pinMode(PIN_ESTOP, INPUT_PULLUP);

  Serial.begin(115200);
  delay(500);

  // 2. I2C es servo driver.
  Wire.begin(PIN_SDA, PIN_SCL);
  pwm.begin();                       
  Wire.setClock(400000);
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);

  // 3. Kezdoallapot: minden tengely a HOME-on, az impulzusok mar ki vannak irva.
  for (uint8_t i = 0; i < TENGELY_DB; i++) {
    allapot[i].kiadott = 0.0f;
    allapot[i].cel = 0.0f;
    allapot[i].mert = 0.0f;
    allapot[i].mertErvenyes = false;
    servoKiad(i);
  }

  // 4. Kimenetek engedelyezese, ha az e-stop nincs aktiv.
  if (digitalRead(PIN_ESTOP) == HIGH) {
    Serial.println("ESTOP AKTIV - RESET elott oldd fel");
    gepAllapot = GepAllapot::FAULT;
  } else {
    digitalWrite(PIN_OE, LOW);
  }
  Serial.println("KESZ. HELP a parancsokhoz.");
}

void loop() {
  estopEllenoriz();
  sorolvaso();

  if (millis() - utolsoTick >= TICK_MS) {
    utolsoTick += TICK_MS;
    ciklus();
  }
}

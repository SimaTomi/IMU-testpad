//  Cel: 3 tengelyes gimbal vezerlese konzolrol.
//  Tervezett parancsok:
//    AXIS Y DEG 30, AXIS Z DEG 50, SEC     (sorban)
//    AXIS Z DEG 60, AXIS X DEG -10, PAR    (egyszerre)
//    HOME, READ, STOP, RESET, HELP

#include <Wire.h>


const int8_t PIN_SDA   = -1;   // I2C adat
const int8_t PIN_SCL   = -1;   // I2C orajel
const int8_t PIN_ESTOP = -1;   // veszleallito gomb
const int8_t PIN_OE    = -1;   // servo driver kimenet-engedelyezes

const uint8_t I2C_CIM_PCA9685 = 0x40; // servo driver
const uint8_t I2C_CIM_MUX     = 0x70; // I2C multiplexer
const uint8_t I2C_CIM_AS5600  = 0x36; // magneses enkoder


const uint8_t TENGELY_DB = 3;
const uint8_t PARANCS_PUFFER_MERET = 128; // ennyi karakter fer ki 1 sorba

// ===================== TENGELYEK =============================================
// Allando adatok tengelyenkent
struct TengelyKonfig {
  char     nev;              // X,Y,Z
  float    tartomanyFok;     // a servo teljes tartomanya (180 vagy 270)
  float    homeServoFok;     // a servo szoge, amikor a tengely a 0 fokon van
  float    minFok;           // megengedett tartomany a HOME-hoz kepest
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
  { 'X',  180,       90,   -85,    85,   +1,     +1,   -1,  -1,  500, 2500 },
  { 'Y',  180,       90,   -85,    85,   +1,     +1,   -1,  -1,  500, 2500 },
  { 'Z',  270,      135,  -130,   130,   +1,     +1,   -1,  -1,  500, 2500 }
};

// Valtozo adatok tengelyenkent.
struct TengelyAllapot {
  float mert;                // enkoderrol mert szog (HOME-hoz kepest)
  bool  mertErvenyes;        // volt-e ervenyes meres
  float kiadott;             // a servonak most kiadott szog
  float cel;                 // a cel szog
};

TengelyAllapot allapot[TENGELY_DB];


char parancsPuffer[PARANCS_PUFFER_MERET];
uint8_t parancsHossz = 0;
bool parancsTulHosszu = false;

// ===================== SEGEDFUGGVENYEK =======================================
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

// ===================== PARANCSOK =============================================
void parancsHelp() {
  Serial.println("Mozgas: AXIS <X|Y|Z> DEG <szog>, AXIS ..., <SEC|PAR>");
  Serial.println("Egyeb:  HOME  READ  STOP  RESET  HELP");
}

void parancsHome(){}

void parancsRead(){}

void parancsStop(){}

void parancsReset(){}

// ===================== SOROLVASO =============================================
// Ezt hivjuk, ha egy teljes sor megerkezett.
void feldolgozSor(char* sor) {
  sor = szokozokLevag(sor);
  if (*sor == '\0') return;                       // csak szokozok voltak

  if (egyezik(sor, "HELP"))    
    parancsHelp();
  else 
    Serial.println("ISMERETLEN PARANCS (HELP)");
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
  // put your setup code here, to run once:
  Serial.begin(115200);
  delay(500); 
}

void loop() {
  // put your main code here, to run repeatedly:
  sorolvaso();
}

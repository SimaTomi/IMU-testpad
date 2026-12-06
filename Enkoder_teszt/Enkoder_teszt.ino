// =====================================================================
//  2. TESZT: egy AS5600 enkoder olvasasa a mux egy csatornajan
//  Kiiras: nyers szog, fok, magnes allapot, AGC, magnitudo (10 Hz)
//  Parancsok (+ Enter):  p = kiiras be/ki,  n = zajteszt
// =====================================================================

#include <Wire.h>

const int8_t  PIN_SDA = 21;   // I2C adat
const int8_t  PIN_SCL = 22;   // I2C orajel

const uint8_t I2C_CIM_MUX    = 0x71; // I2C multiplexer (A0 = 3,3 V)
const uint8_t I2C_CIM_AS5600 = 0x36; // magneses enkoder

const uint8_t TESZT_CSATORNA = 0;    // melyik mux csatornan van a tesztelt enkoder

// AS5600 regiszterek
const uint8_t REG_STATUS    = 0x0B;
const uint8_t REG_RAW_ANGLE = 0x0C;  // 0x0C (felso 4 bit) + 0x0D (also 8 bit)
const uint8_t REG_AGC       = 0x1A;
const uint8_t REG_MAGNITUDE = 0x1B;  // 0x1B (felso 4 bit) + 0x1C (also 8 bit)

const uint32_t MINTA_MS    = 10;     // olvasas: 100 Hz
const uint32_t KIIRAS_MS   = 100;    // kiiras: 10 Hz
const int16_t  UGRAS_HATAR = 300;    // ennyi lepesnel nagyobb valtozas 10 ms alatt gyanus

bool     kiirasBe = true;
uint16_t elozoNyers = 0;
bool     vanElozo = false;
uint32_t utolsoMinta = 0;
uint32_t utolsoKiiras = 0;

// ===================== I2C SEGEDFUGGVENYEK ===================================
// A multiplexer adott csatornajat kapcsolja be (a tobbi kikapcsol).
void muxValaszt(uint8_t csatorna) {
  Wire.beginTransmission(I2C_CIM_MUX);
  Wire.write((uint8_t)(1 << csatorna));
  Wire.endTransmission();
}

// Egy 8 bites AS5600 regiszter olvasasa.
uint8_t reg8(uint8_t reg) {
  Wire.beginTransmission(I2C_CIM_AS5600);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((int)I2C_CIM_AS5600, 1);
  return Wire.read();
}

// Egy 12 bites AS5600 ertek olvasasa (ket egymas utani regiszter).
uint16_t reg12(uint8_t reg) {
  Wire.beginTransmission(I2C_CIM_AS5600);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((int)I2C_CIM_AS5600, 2);
  uint8_t fel = Wire.read();
  uint8_t al  = Wire.read();
  return ((uint16_t)(fel & 0x0F) << 8) | al;
}

// ===================== SZAMOLAS ==============================================
// Nyers lepes -> fok
float fok(float nyers) {
  return nyers * 360.0f / 4096.0f;
}

// Ket nyers ertek kulonbsege, a 4095 -> 0 atfordulast figyelembe veve (-2048..2047)
int16_t kulonbseg(uint16_t uj, uint16_t regi) {
  int16_t d = (int16_t)uj - (int16_t)regi;
  if (d > 2047)  d -= 4096;
  if (d < -2048) d += 4096;
  return d;
}

// Magnes allapot a STATUS regiszterbol.
const char* magnesAllapot() {
  uint8_t st = reg8(REG_STATUS);
  if (!(st & 0x20)) return "NINCS";    // MD: nincs magnes
  if (st & 0x10)    return "GYENGE";   // ML: tul gyenge
  if (st & 0x08)    return "EROS";     // MH: tul eros
  return "OK";
}

// ===================== TESZTEK ===============================================
// Egy sor kiirasa az enkoder allapotarol.
void allapotKiir(uint16_t nyers) {
  Serial.printf("nyers=%4u  szog=%6.2f  magnes=%-6s  AGC=%3u  magnitudo=%4u\n",
                nyers, fok(nyers), magnesAllapot(),
                reg8(REG_AGC), reg12(REG_MAGNITUDE));
}

// Szol, ha ket olvasas kozott gyanusan nagy a valtozas.
void ugrasFigyel(uint16_t nyers) {
  if (vanElozo) {
    int16_t d = kulonbseg(nyers, elozoNyers);
    if (abs(d) > UGRAS_HATAR)
      Serial.printf("UGRAS! %u -> %u (%d lepes)\n", elozoNyers, nyers, d);
  }
  elozoNyers = nyers;
  vanElozo = true;
}

// 500 minta allo magnessel: szoras es csucstol-csucsig ingadozas.
void zajTeszt() {
  const uint16_t N = 500;
  Serial.println("Zajteszt: ne mozditsd a magnest (1 s)...");

  uint16_t elso = reg12(REG_RAW_ANGLE);
  float osszeg = 0, negyzetOsszeg = 0;
  int16_t minD = 0, maxD = 0;

  for (uint16_t k = 0; k < N; k++) {
    int16_t d = kulonbseg(reg12(REG_RAW_ANGLE), elso);
    osszeg += d;
    negyzetOsszeg += (float)d * d;
    if (d < minD) minD = d;
    if (d > maxD) maxD = d;
    delay(2);
  }

  float atlag  = osszeg / N;
  float szoras = sqrtf(negyzetOsszeg / N - atlag * atlag);
  Serial.printf("  szoras            = %.2f lepes = %.3f fok\n", szoras, fok(szoras));
  Serial.printf("  csucstol-csucsig  = %d lepes = %.3f fok\n", maxD - minD, fok(maxD - minD));

  vanElozo = false;   // a zajteszt alatt nem figyeltuk az ugrasokat
}

// ===================== SETUP / LOOP ==========================================
void setup() {
  Serial.begin(115200);
  delay(500);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  muxValaszt(TESZT_CSATORNA);   // csak ez az egy enkoder van hasznalatban

  Serial.println();
  Serial.println("=== 2. TESZT: AS5600 szogolvasas ===");
  Serial.println("p + Enter: kiiras be/ki,  n + Enter: zajteszt");
}

void loop() {
  // Parancsok
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == 'n' || c == 'N') {
      zajTeszt();
    } else if (c == 'p' || c == 'P') {
      kiirasBe = !kiirasBe;
      Serial.println(kiirasBe ? "Kiiras BE" : "Kiiras KI");
    }
  }

  // Olvasas 100 Hz-cel, kiiras 10 Hz-cel
  if (millis() - utolsoMinta >= MINTA_MS) {
    utolsoMinta = millis();
    uint16_t nyers = reg12(REG_RAW_ANGLE);
    ugrasFigyel(nyers);

    if (kiirasBe && millis() - utolsoKiiras >= KIIRAS_MS) {
      utolsoKiiras = millis();
      allapotKiir(nyers);
    }
  }
}
// =====================================================================
//  1. TESZT: I2C busz ellenorzese
//  Fo busz pasztazasa, majd a multiplexer csatornainak egyenkenti
//  pasztazasa. Enter a konzolban: ujra lefut.
// =====================================================================

#include <Wire.h>

const int8_t  PIN_SDA = 21;   // I2C adat
const int8_t  PIN_SCL = 22;   // I2C orajel

const uint8_t I2C_CIM_PCA9685 = 0x40; // servo driver
const uint8_t I2C_CIM_MUX     = 0x71; // I2C multiplexer (A0 = 3,3 V)
const uint8_t I2C_CIM_AS5600  = 0x36; // magneses enkoder

const uint8_t MUX_CSATORNA_DB = 8;

bool foBuszon[128];   // melyik cimen valaszolt valami a fo buszon

// ===================== SEGEDFUGGVENYEK =======================================
// Igaz, ha az adott cimen valaszol egy eszkoz.
bool vanEszkoz(uint8_t cim) {
  Wire.beginTransmission(cim);
  return Wire.endTransmission() == 0;
}

// Ismert cimekhez nevet ad.
const char* eszkozNev(uint8_t cim) {
  if (cim == I2C_CIM_MUX)     return "MUX";
  if (cim == I2C_CIM_PCA9685) return "PCA9685";
  if (cim == 0x70)            return "PCA9685 All Call";
  if (cim == I2C_CIM_AS5600)  return "AS5600";
  return "?";
}

// A multiplexer adott csatornajat kapcsolja be (a tobbi kikapcsol).
void muxValaszt(uint8_t csatorna) {
  Wire.beginTransmission(I2C_CIM_MUX);
  Wire.write((uint8_t)(1 << csatorna));
  Wire.endTransmission();
}

// A multiplexer minden csatornajat kikapcsolja.
void muxKikapcs() {
  Wire.beginTransmission(I2C_CIM_MUX);
  Wire.write((uint8_t)0x00);
  Wire.endTransmission();
}

// ===================== TESZTEK ===============================================
// Fo busz pasztazasa, a mux csatornai kikapcsolva.
void foBuszScan() {
  muxKikapcs();
  Serial.println("Fo busz (mux csatornak kikapcsolva):");

  uint8_t db = 0;
  for (uint8_t cim = 1; cim < 127; cim++) {
    foBuszon[cim] = vanEszkoz(cim);
    if (foBuszon[cim]) {
      Serial.printf("  0x%02X %s\n", cim, eszkozNev(cim));
      db++;
    }
  }
  if (db == 0) Serial.println("  SEMMI - nezd meg a bekotest!");
}

// Csatornankent csak azokat a cimeket irja ki, amik a fo buszon nem voltak.
void muxScan() {
  if (!foBuszon[I2C_CIM_MUX]) {
    Serial.println("A MUX nem valaszol, a csatornakat nem lehet nezni.");
    return;
  }

  Serial.println("Mux csatornak:");
  for (uint8_t cs = 0; cs < MUX_CSATORNA_DB; cs++) {
    muxValaszt(cs);
    Serial.printf("  %u:", cs);

    uint8_t db = 0;
    for (uint8_t cim = 1; cim < 127; cim++) {
      if (foBuszon[cim]) continue;          // ez a fo buszon van, nem a csatornan
      if (vanEszkoz(cim)) {
        Serial.printf(" 0x%02X %s", cim, eszkozNev(cim));
        db++;
      }
    }
    if (db == 0) Serial.print(" -");
    Serial.println();
  }
  muxKikapcs();
}

void teszt() {
  Serial.println();
  Serial.println("=== I2C BUSZTESZT ===");
  foBuszScan();
  muxScan();
  Serial.println("Enter: ujra");
}

// ===================== SETUP / LOOP ==========================================
void setup() {
  Serial.begin(115200);
  delay(500);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);       // pasztazashoz a lassabb, biztosabb orajel

  teszt();
}

void loop() {
  if (Serial.available() > 0) {
    while (Serial.available() > 0) Serial.read();   // a beirt sort eldobjuk
    teszt();
  }
}
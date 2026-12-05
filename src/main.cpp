#include <Arduino.h>
#include <Wire.h>
#include <esp_timer.h>

#define BMI160_ADDR   0x68  // SDO a GND; si SDO a VDDIO -> 0x69
#define QMC5883L_ADDR 0x0D  // GY-270 (QMC5883L): direccion I2C fija 0x0D
#define I2C_SDA 21
#define I2C_SCL 22

// Trama CSV a 100 Hz (~100 B/muestra): 921600 baudios sobran.
#define SERIAL_BAUD 921600

#define REG_CHIP_ID  0x00
#define REG_ERR      0x02
#define REG_PMU_STAT 0x03
#define REG_DATA_GYR 0x0C
#define REG_DATA_ACC 0x12
#define REG_STATUS   0x1B
#define REG_ACC_CONF 0x40
#define REG_ACC_RANGE 0x41
#define REG_GYR_CONF 0x42
#define REG_GYR_RANGE 0x43
#define REG_CMD      0x7E

#define CMD_SOFT_RESET 0xB6
#define CMD_ACC_NORMAL 0x11
#define CMD_GYR_NORMAL 0x15

#define ACC_LSB_PER_G   16384.0f  // ±2 g
#define GYR_LSB_PER_DPS 16.4f     // ±2000 dps
#define G_MS2           9.80665f  // g -> m/s²
#define DPS_TO_RADS     0.017453292519943295f  // °/s -> rad/s

// ------------------------- GY-270 / QMC5883L ------------------------------
#define QMC_REG_DATA    0x00  // X_LSB, X_MSB, Y_LSB, Y_MSB, Z_LSB, Z_MSB
#define QMC_REG_STATUS  0x06  // bit0 DRDY, bit1 OVL, bit2 DOR
#define QMC_REG_CTRL1   0x09  // OSR[7:6] RNG[5:4] ODR[3:2] MODE[1:0]
#define QMC_REG_CTRL2   0x0A  // bit7 SOFT_RST, bit6 ROL_PTR, bit0 INT_ENB
#define QMC_REG_SETRES  0x0B  // periodo SET/RESET (recomendado 0x01)

// OSR=512, RNG=±8 G, ODR=200 Hz, MODE=continuo
#define QMC_CTRL1_CFG   0x1D
#define QMC_SOFT_RESET  0x80
#define QMC_SETRES_CFG  0x01
#define QMC_LSB_PER_GAUSS 3000.0f  // sensibilidad con fondo de escala ±8 G
#define GAUSS_TO_UT     100.0f     // 1 G = 100 µT

float accX, accY, accZ;
float gyrX, gyrY, gyrZ;
float magX, magY, magZ;   // µT
bool  magOk = false;

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(BMI160_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
  delay(2);  // datasheet 3.2.4: ~400 us tras cada escritura
}

uint8_t readReg(uint8_t reg) {
  Wire.beginTransmission(BMI160_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)BMI160_ADDR, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0xFF;
}

void readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(BMI160_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)BMI160_ADDR, len);
  for (uint8_t i = 0; i < len && Wire.available(); i++) {
    buf[i] = Wire.read();
  }
}

bool bmi160Init() {
  uint8_t id = readReg(REG_CHIP_ID);
  Serial.printf("CHIP_ID: 0x%02X\n", id);
  if (id != 0xD1) return false;

  writeReg(REG_CMD, CMD_SOFT_RESET);
  delay(50);

  id = readReg(REG_CHIP_ID);
  if (id != 0xD1) return false;

  // 1) Modos de potencia PRIMERO (foro oficial Bosch)
  writeReg(REG_CMD, CMD_ACC_NORMAL);
  delay(10);
  writeReg(REG_CMD, CMD_GYR_NORMAL);
  delay(100);  // gyro tarda hasta 80 ms en estabilizarse

  uint8_t pmu = readReg(REG_PMU_STAT);
  Serial.printf("PMU_STATUS: 0x%02X (esperado 0x14)\n", pmu);
  if (pmu != 0x14) return false;

  // 2) Configurar ODR/rangos DESPUES, con espera entre escrituras
  writeReg(REG_ACC_CONF, 0x28);   // 100 Hz, normal
  writeReg(REG_ACC_RANGE, 0x03);  // ±2 g
  writeReg(REG_GYR_CONF, 0x28);   // 100 Hz, OSR2
  writeReg(REG_GYR_RANGE, 0x00);  // ±2000 dps
  delay(50);  // primeras muestras

  return true;
}

void bmi160Read() {
  uint8_t a[6], g[6];
  readRegs(REG_DATA_ACC, a, 6);
  readRegs(REG_DATA_GYR, g, 6);

  int16_t ax = (int16_t)((a[1] << 8) | a[0]);
  int16_t ay = (int16_t)((a[3] << 8) | a[2]);
  int16_t az = (int16_t)((a[5] << 8) | a[4]);
  int16_t gx = (int16_t)((g[1] << 8) | g[0]);
  int16_t gy = (int16_t)((g[3] << 8) | g[2]);
  int16_t gz = (int16_t)((g[5] << 8) | g[4]);

  accX = ((float)ax / ACC_LSB_PER_G) * G_MS2;
  accY = ((float)ay / ACC_LSB_PER_G) * G_MS2;
  accZ = ((float)az / ACC_LSB_PER_G) * G_MS2;
  gyrX = ((float)gx / GYR_LSB_PER_DPS) * DPS_TO_RADS;
  gyrY = ((float)gy / GYR_LSB_PER_DPS) * DPS_TO_RADS;
  gyrZ = ((float)gz / GYR_LSB_PER_DPS) * DPS_TO_RADS;
}

/* ----------------------- GY-270 (QMC5883L) ------------------------------- */

void qmcWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(QMC5883L_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
  delay(2);
}

void qmcReadRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(QMC5883L_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)QMC5883L_ADDR, len);
  for (uint8_t i = 0; i < len && Wire.available(); i++) {
    buf[i] = Wire.read();
  }
}

bool qmc5883lInit() {
  // Comprobar que el modulo responde en 0x0D.
  Wire.beginTransmission(QMC5883L_ADDR);
  if (Wire.endTransmission() != 0) return false;

  qmcWriteReg(QMC_REG_CTRL2, QMC_SOFT_RESET);   // reset por software
  delay(10);
  qmcWriteReg(QMC_REG_SETRES, QMC_SETRES_CFG);  // periodo SET/RESET
  qmcWriteReg(QMC_REG_CTRL1, QMC_CTRL1_CFG);    // 512 OSR, ±8 G, 200 Hz, continuo
  delay(100);                                   // primera muestra

  // Verificar que la configuracion se aplico.
  uint8_t ctrl1 = 0xFF;
  qmcReadRegs(QMC_REG_CTRL1, &ctrl1, 1);
  Serial.printf("QMC5883L CTRL1: 0x%02X (esperado 0x%02X)\n", ctrl1, QMC_CTRL1_CFG);
  return ctrl1 == QMC_CTRL1_CFG;
}

bool qmc5883lRead() {
  uint8_t st = 0;
  qmcReadRegs(QMC_REG_STATUS, &st, 1);
  if (!(st & 0x01)) return false;  // DRDY = 0: aun no hay muestra nueva

  uint8_t d[6];
  qmcReadRegs(QMC_REG_DATA, d, 6);

  int16_t mx = (int16_t)((d[1] << 8) | d[0]);
  int16_t my = (int16_t)((d[3] << 8) | d[2]);
  int16_t mz = (int16_t)((d[5] << 8) | d[4]);

  const float utPerLsb = GAUSS_TO_UT / QMC_LSB_PER_GAUSS;  // ≈ 0.0333 µT/LSB
  magX = (float)mx * utPerLsb;
  magY = (float)my * utPerLsb;
  magZ = (float)mz * utPerLsb;
  return true;
}

// Trama CSV: t_us,ax,ay,az,gx,gy,gz,mx,my,mz,mag_ok
void sendSerialFrame(bool magValid) {
  int64_t t_us = esp_timer_get_time();
  Serial.printf("%lld,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.2f,%.2f,%.2f,%d\n",
                t_us, accX, accY, accZ, gyrX, gyrY, gyrZ,
                magX, magY, magZ, magValid ? 1 : 0);
}

void printDiag() {
  Serial.printf("  ERR=0x%02X PMU=0x%02X STATUS=0x%02X\n",
                readReg(REG_ERR), readReg(REG_PMU_STAT), readReg(REG_STATUS));
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(1000);
  Wire.begin(I2C_SDA, I2C_SCL, 400000);

  if (!bmi160Init()) {
    Serial.println("Fallo init BMI160");
    printDiag();
    while (true) delay(1000);
  }
  Serial.println("BMI160 listo");

  magOk = qmc5883lInit();
  if (magOk) {
    Serial.println("GY-270 (QMC5883L) listo");
  } else {
    Serial.println("Aviso: GY-270 no detectado en 0x0D (se continua sin magnetometro)");
  }

  // Cabecera de la trama CSV (las lineas que no empiezan con '#' o digito se ignoran).
  Serial.println("#t_us,ax,ay,az,gx,gy,gz,mx,my,mz,mag_ok");
}

void loop() {
  static int64_t next_us = esp_timer_get_time();

  bmi160Read();
  bool magValid = false;
  if (magOk) magValid = qmc5883lRead();
  sendSerialFrame(magValid);

  next_us += 10000;  // 100 Hz
  int64_t now = esp_timer_get_time();
  if (next_us > now) {
    delayMicroseconds((uint32_t)(next_us - now));
  } else if (now - next_us > 100000) {
    next_us = now;  // re-sincronizar tras una pausa larga
  }
}



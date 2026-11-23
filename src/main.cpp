#include <Arduino.h>
#include <Wire.h>

#define BMI160_ADDR 0x68  // SDO a GND; si SDO a VDDIO -> 0x69
#define I2C_SDA 21
#define I2C_SCL 22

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

float accX, accY, accZ;
float gyrX, gyrY, gyrZ;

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

// Formato Teleplot por Serial: ">nombre:valor"
void teleplotSend() {
  Serial.printf(">acc_x:%.4f\n", accX);   // m/s²
  Serial.printf(">acc_y:%.4f\n", accY);
  Serial.printf(">acc_z:%.4f\n", accZ);
  Serial.printf(">gyr_x:%.5f\n", gyrX);   // rad/s
  Serial.printf(">gyr_y:%.5f\n", gyrY);
  Serial.printf(">gyr_z:%.5f\n", gyrZ);
}

void printDiag() {
  Serial.printf("  ERR=0x%02X PMU=0x%02X STATUS=0x%02X\n",
                readReg(REG_ERR), readReg(REG_PMU_STAT), readReg(REG_STATUS));
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(I2C_SDA, I2C_SCL, 400000);

  if (!bmi160Init()) {
    Serial.println("Fallo init BMI160");
    printDiag();
    while (true) delay(1000);
  }
  Serial.println("BMI160 listo");
}

void loop() {
  bmi160Read();
  teleplotSend();
  delay(10);  // 100 Hz
}



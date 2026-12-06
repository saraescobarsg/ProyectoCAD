/*
  Captura directa del MPU-6500 por USB-Serial para ESP32 DevKit v1.
  - No usa WiFi, MQTT, OLED ni MAX30102.
  - Conserva la configuracion del proyecto: 200 Hz, acelerometro +/-8 g,
    giroscopio +/-1000 grados/s.
  - Emite filas DATA por Serial a 460800 baudios.
  Conecta SDA=21 y SCL=22 (o cambia los pines si tu placa es distinta).
*/
#include <Wire.h>

static const uint8_t MPU_ADDR = 0x68;
static const int PIN_SDA_IMU = 21;
static const int PIN_SCL_IMU = 22;
static const uint32_t FS_HZ = 200;
static const uint32_t PERIODO_US = 1000000UL / FS_HZ;
static const float ACC_LSB_POR_G = 4096.0f;     // +/-8 g
static const float GYR_LSB_POR_DPS = 32.8f;    // +/-1000 grados/s
static const uint32_t BAUDRATE = 460800;

static float sesgoGyro[3] = {0, 0, 0};
static uint32_t numeroMuestra = 0;

static void escribirMPU(uint8_t reg, uint8_t valor) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(valor);
  Wire.endTransmission();
}

static uint8_t leerRegistroMPU(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)1) != 1) return 0;
  return Wire.read();
}

// Lee acelerometro XYZ, temperatura y giroscopio XYZ desde 0x3B (14 bytes).
static bool leerMuestraCruda(int16_t salida[6]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;

  int16_t valores[7];
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    valores[i] = (int16_t)(((uint16_t)hi << 8) | lo);
  }
  salida[0] = valores[0]; // ax
  salida[1] = valores[1]; // ay
  salida[2] = valores[2]; // az
  // valores[3] es temperatura: no se usa
  salida[3] = valores[4]; // gx
  salida[4] = valores[5]; // gy
  salida[5] = valores[6]; // gz
  return true;
}

static bool configurarMPU() {
  uint8_t who = leerRegistroMPU(0x75); // WHO_AM_I
  Serial.printf("# WHO_AM_I=0x%02X\n", who);
  if (who != 0x70 && who != 0x71 && who != 0x73) return false;

  escribirMPU(0x6B, 0x80); // reset
  delay(100);
  escribirMPU(0x6B, 0x01); // reloj PLL
  delay(50);
  escribirMPU(0x1A, 0x42); // DLPF giroscopio 92 Hz
  escribirMPU(0x19, 4);    // 1000/(1+4) = 200 Hz
  escribirMPU(0x1B, 0x10); // giroscopio +/-1000 grados/s
  escribirMPU(0x1C, 0x10); // acelerometro +/-8 g
  escribirMPU(0x1D, 0x02); // DLPF acelerometro 99 Hz
  delay(50);
  return true;
}

static bool calibrarGiroscopio() {
  const int N = 400; // aproximadamente 2 segundos a 200 Hz
  double suma[3] = {0, 0, 0};
  int validas = 0;
  int16_t crudo[6];
  uint32_t siguiente = micros();

  Serial.println("# Calibrando giroscopio: deja la IMU quieta durante 2 segundos.");
  while (validas < N) {
    while ((int32_t)(siguiente - micros()) > 0) delayMicroseconds(100);
    siguiente += PERIODO_US;
    if (leerMuestraCruda(crudo)) {
      suma[0] += crudo[3] / GYR_LSB_POR_DPS;
      suma[1] += crudo[4] / GYR_LSB_POR_DPS;
      suma[2] += crudo[5] / GYR_LSB_POR_DPS;
      validas++;
    }
  }
  for (int i = 0; i < 3; i++) sesgoGyro[i] = (float)(suma[i] / validas);
  Serial.printf("# Sesgo gyro dps: %.4f,%.4f,%.4f\n", sesgoGyro[0], sesgoGyro[1], sesgoGyro[2]);
  return true;
}

void setup() {
  Serial.begin(BAUDRATE);
  delay(1200);
  Wire.begin(PIN_SDA_IMU, PIN_SCL_IMU);
  Wire.setClock(400000);

  Serial.println("# CAPTURA IMU MPU-6500 POR USB");
  Serial.println("# Formato: DATA,muestra,t_us,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps");

  if (!configurarMPU()) {
    Serial.println("# ERROR: MPU-6500 no detectado. Revisa SDA, SCL, alimentacion y GND.");
    while (true) delay(1000);
  }
  calibrarGiroscopio();
  Serial.println("# INICIO_DATOS");
}

void loop() {
  static uint32_t siguiente = micros();
  while ((int32_t)(siguiente - micros()) > 0) delayMicroseconds(100);
  siguiente += PERIODO_US;

  int16_t crudo[6];
  if (!leerMuestraCruda(crudo)) {
    Serial.println("# ERROR_LECTURA_I2C");
    return;
  }

  float ax = crudo[0] / ACC_LSB_POR_G;
  float ay = crudo[1] / ACC_LSB_POR_G;
  float az = crudo[2] / ACC_LSB_POR_G;
  float gx = crudo[3] / GYR_LSB_POR_DPS - sesgoGyro[0];
  float gy = crudo[4] / GYR_LSB_POR_DPS - sesgoGyro[1];
  float gz = crudo[5] / GYR_LSB_POR_DPS - sesgoGyro[2];

  Serial.printf("DATA,%lu,%lu,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f\n",
                (unsigned long)numeroMuestra++, (unsigned long)micros(),
                ax, ay, az, gx, gy, gz);

  // Evita acumular retraso si el puerto serie o el I2C tardan mas de un periodo.
  if ((int32_t)(micros() - siguiente) > (int32_t)PERIODO_US) {
    siguiente = micros() + PERIODO_US;
  }
}

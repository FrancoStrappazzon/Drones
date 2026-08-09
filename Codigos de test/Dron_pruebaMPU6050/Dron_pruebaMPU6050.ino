/*
 * TEST DE SENSOR MPU6050 (Giroscopio + Acelerómetro)
 *
 * Lectura directa por I2C 
 * Incluye: chequeo de conexión (WHO_AM_I), calibración de offset
 * del giroscopio en reposo, y cálculo de Pitch/Roll con filtro
 * complementario 
 *
 *   VCC  -> 3V3
 *   GND  -> GND
 *   SCL  -> GPIO 22 (definido abajo, ver nota de conflicto de pines)
 *   SDA  -> GPIO 21 (definido abajo, ver nota de conflicto de pines)
 *
 * NOTA: En "Dron_pruebaMotores.ino" los pines 21 y 22 se usan para
 * motores. Si vas a correr el MPU6050 junto con los motores, cambiá
 * SDA_PIN / SCL_PIN acá abajo a pines libres (ej: 16 y 17).
 */

#include <Wire.h>

// --- CONFIGURACIÓN I2C ---
const int SDA_PIN = 21;
const int SCL_PIN = 22;
const uint8_t MPU_ADDR = 0x68; // AD0 a GND. Si AD0 está a 3V3, es 0x69

// --- REGISTROS MPU6050 ---
const uint8_t REG_WHO_AM_I     = 0x75;
const uint8_t REG_PWR_MGMT_1   = 0x6B;
const uint8_t REG_GYRO_CONFIG  = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;

// --- ESCALAS (config por defecto: ±2g / ±250°/s) ---
const float ACCEL_SENS = 16384.0; // LSB por g
const float GYRO_SENS  = 131.0;   // LSB por °/s

// --- VARIABLES GLOBALES ---
float gyroOffsetX = 0, gyroOffsetY = 0, gyroOffsetZ = 0;
float pitch = 0, roll = 0;
unsigned long ultimoTiempo = 0;

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("--- INICIANDO TEST MPU6050 ---");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  // Verificar conexión con WHO_AM_I (debe devolver 0x68)
  uint8_t whoAmI = leerRegistro(REG_WHO_AM_I);
  Serial.print("WHO_AM_I: 0x");
  Serial.println(whoAmI, HEX);

  if (whoAmI != 0x68) {
    Serial.println("ERROR: No se detecta el MPU6050. Revisá el cableado (SDA/SCL/VCC/GND).");
    while (true) delay(1000);
  }
  Serial.println("MPU6050 conectado correctamente.");

  // Sacar el sensor del modo sleep
  escribirRegistro(REG_PWR_MGMT_1, 0x00);
  delay(100);

  // Configurar rangos: gyro ±250°/s, accel ±2g (0x00 en ambos)
  escribirRegistro(REG_GYRO_CONFIG, 0x00);
  escribirRegistro(REG_ACCEL_CONFIG, 0x00);

  calibrarGiroscopio();

  ultimoTiempo = millis();
  Serial.println("Listo. Mostrando datos...\n");
}

void loop() {
  int16_t axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw;
  leerDatosCrudos(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw);

  // Convertir a unidades físicas
  float ax = axRaw / ACCEL_SENS;
  float ay = ayRaw / ACCEL_SENS;
  float az = azRaw / ACCEL_SENS;

  float gx = (gxRaw / GYRO_SENS) - gyroOffsetX;
  float gy = (gyRaw / GYRO_SENS) - gyroOffsetY;
  float gz = (gzRaw / GYRO_SENS) - gyroOffsetZ;

  // Delta de tiempo para integrar el giroscopio
  unsigned long ahora = millis();
  float dt = (ahora - ultimoTiempo) / 1000.0;
  ultimoTiempo = ahora;

  // Ángulos a partir del acelerómetro (en reposo)
  float pitchAccel = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
  float rollAccel  = atan2(ay, az) * 180.0 / PI;

  // Filtro complementario (98% giro integrado + 2% acelerómetro)
  pitch = 0.98 * (pitch + gy * dt) + 0.02 * pitchAccel;
  roll  = 0.98 * (roll + gx * dt) + 0.02 * rollAccel;

  Serial.print("Accel(g) X:"); Serial.print(ax, 2);
  Serial.print(" Y:"); Serial.print(ay, 2);
  Serial.print(" Z:"); Serial.print(az, 2);

  Serial.print(" | Gyro(°/s) X:"); Serial.print(gx, 2);
  Serial.print(" Y:"); Serial.print(gy, 2);
  Serial.print(" Z:"); Serial.print(gz, 2);

  Serial.print(" | Pitch:"); Serial.print(pitch, 1);
  Serial.print(" Roll:"); Serial.println(roll, 1);

  delay(50); // ~20 Hz
}

// --- Calibración: promedia N muestras con el sensor quieto ---
void calibrarGiroscopio() {
  Serial.println("Calibrando giroscopio... No mover el dron.");
  const int muestras = 500;
  long sumX = 0, sumY = 0, sumZ = 0;

  for (int i = 0; i < muestras; i++) {
    int16_t axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw;
    leerDatosCrudos(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw);
    sumX += gxRaw;
    sumY += gyRaw;
    sumZ += gzRaw;
    delay(3);
  }

  gyroOffsetX = (sumX / (float)muestras) / GYRO_SENS;
  gyroOffsetY = (sumY / (float)muestras) / GYRO_SENS;
  gyroOffsetZ = (sumZ / (float)muestras) / GYRO_SENS;

  Serial.print("Offsets giro -> X:"); Serial.print(gyroOffsetX, 2);
  Serial.print(" Y:"); Serial.print(gyroOffsetY, 2);
  Serial.print(" Z:"); Serial.println(gyroOffsetZ, 2);
}

// --- Lee los 14 bytes de accel+temp+gyro 
void leerDatosCrudos(int16_t &ax, int16_t &ay, int16_t &az,
                      int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)14, (bool)true);

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // Descartar temperatura
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
}

uint8_t leerRegistro(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)1, (bool)true);
  return Wire.read();
}

void escribirRegistro(uint8_t reg, uint8_t valor) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(valor);
  Wire.endTransmission(true);
}

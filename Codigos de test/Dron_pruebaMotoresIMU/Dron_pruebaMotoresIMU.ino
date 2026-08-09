/*
 * TEST COMBINADO: MOTORES + MPU6050
 *
 * Corre los 4 motores (rampa no bloqueante) mientras lee el MPU6050
 * en paralelo, para verificar que el PWM de los motores no meta
 * ruido/glitches en las lecturas I2C del sensor.
 *
 * Pines según el esquemático de la PCB final (ESP32-WROOM-32):
 *   MOT_1 -> GPIO4    MOT_2 -> GPIO33
 *   MOT_3 -> GPIO32   MOT_4 -> GPIO25
 *   SDA   -> GPIO21 (bus I2C por defecto del ESP32)
 *   SCL   -> GPIO22 (bus I2C por defecto del ESP32)
 *
 * *** SACÁ LAS HÉLICES ANTES DE PROBAR ESTE CÓDIGO ***
 */

#include <Wire.h>

// --- CONFIGURACIÓN MOTORES ---
const int pinMotor1 = 4;
const int pinMotor2 = 33;
const int pinMotor3 = 32;
const int pinMotor4 = 25;

const int frecuenciaPWM = 5000; // 5 KHz
const int resolucionPWM = 8;    // 8 bits (0-255)
const int velocidadMax  = 120;  // Tope bajo para pruebas de banco

int motorPines[4] = {pinMotor1, pinMotor2, pinMotor3, pinMotor4};
int velocidadActual = 0;
int direccionRampa = 1; // 1 = subiendo, -1 = bajando
unsigned long ultimoPasoMotor = 0;
const unsigned long intervaloPasoMotor = 40; // ms entre pasos de rampa

// --- CONFIGURACIÓN MPU6050 (I2C por defecto: SDA=21, SCL=22) ---
const uint8_t MPU_ADDR = 0x68;

const uint8_t REG_WHO_AM_I     = 0x75;
const uint8_t REG_PWR_MGMT_1   = 0x6B;
const uint8_t REG_GYRO_CONFIG  = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;

const float ACCEL_SENS = 16384.0; // LSB por g (±2g)
const float GYRO_SENS  = 131.0;   // LSB por °/s (±250°/s)

float gyroOffsetX = 0, gyroOffsetY = 0, gyroOffsetZ = 0;
float pitch = 0, roll = 0;

unsigned long ultimaLecturaIMU = 0;
const unsigned long intervaloLecturaIMU = 50; // ms (~20 Hz)
unsigned long ultimoTiempoIMU = 0;

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("--- TEST COMBINADO MOTORES + MPU6050 ---");
  Serial.println("Verificá que sacaste las hélices.");
  delay(1500);

  // --- Init I2C / MPU6050 ---
  Wire.begin(); // usa SDA=21, SCL=22 por defecto
  Wire.setClock(400000);

  uint8_t whoAmI = leerRegistro(REG_WHO_AM_I);
  Serial.print("WHO_AM_I: 0x");
  Serial.println(whoAmI, HEX);

  if (whoAmI != 0x68) {
    Serial.println("ERROR: No se detecta el MPU6050. Revisá SDA/SCL/VCC/GND.");
    while (true) delay(1000);
  }

  escribirRegistro(REG_PWR_MGMT_1, 0x00); // sacar de sleep
  delay(100);
  escribirRegistro(REG_GYRO_CONFIG, 0x00);
  escribirRegistro(REG_ACCEL_CONFIG, 0x00);

  calibrarGiroscopio();

  // --- Init motores ---
  for (int i = 0; i < 4; i++) {
    ledcAttach(motorPines[i], frecuenciaPWM, resolucionPWM);
    ledcWrite(motorPines[i], 0);
  }

  ultimoTiempoIMU = millis();
  ultimoPasoMotor = millis();
  Serial.println("Listo. Iniciando rampa de motores + lectura IMU...\n");
}

void loop() {
  actualizarMotores();
  actualizarIMU();
}

// --- Rampa de motores no bloqueante (sube y baja en conjunto) ---
void actualizarMotores() {
  unsigned long ahora = millis();
  if (ahora - ultimoPasoMotor < intervaloPasoMotor) return;
  ultimoPasoMotor = ahora;

  velocidadActual += direccionRampa * 5;

  if (velocidadActual >= velocidadMax) {
    velocidadActual = velocidadMax;
    direccionRampa = -1;
  } else if (velocidadActual <= 0) {
    velocidadActual = 0;
    direccionRampa = 1;
  }

  for (int i = 0; i < 4; i++) {
    ledcWrite(motorPines[i], velocidadActual);
  }
}

// --- Lectura + impresión del MPU6050, no bloqueante ---
void actualizarIMU() {
  unsigned long ahora = millis();
  if (ahora - ultimaLecturaIMU < intervaloLecturaIMU) return;
  ultimaLecturaIMU = ahora;

  int16_t axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw;
  leerDatosCrudos(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw);

  float ax = axRaw / ACCEL_SENS;
  float ay = ayRaw / ACCEL_SENS;
  float az = azRaw / ACCEL_SENS;

  float gx = (gxRaw / GYRO_SENS) - gyroOffsetX;
  float gy = (gyRaw / GYRO_SENS) - gyroOffsetY;
  float gz = (gzRaw / GYRO_SENS) - gyroOffsetZ;

  float dt = (ahora - ultimoTiempoIMU) / 1000.0;
  ultimoTiempoIMU = ahora;

  float pitchAccel = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
  float rollAccel  = atan2(ay, az) * 180.0 / PI;

  pitch = 0.98 * (pitch + gy * dt) + 0.02 * pitchAccel;
  roll  = 0.98 * (roll + gx * dt) + 0.02 * rollAccel;

  Serial.print("Motores:"); Serial.print(velocidadActual);
  Serial.print(" | Accel(g) X:"); Serial.print(ax, 2);
  Serial.print(" Y:"); Serial.print(ay, 2);
  Serial.print(" Z:"); Serial.print(az, 2);
  Serial.print(" | Gyro(°/s) X:"); Serial.print(gx, 2);
  Serial.print(" Y:"); Serial.print(gy, 2);
  Serial.print(" Z:"); Serial.print(gz, 2);
  Serial.print(" | Pitch:"); Serial.print(pitch, 1);
  Serial.print(" Roll:"); Serial.println(roll, 1);
}

// --- Calibración: promedia N muestras con el sensor quieto y motores apagados ---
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

// --- Lee los 14 bytes de accel+temp+gyro de un tirón ---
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

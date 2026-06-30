#pragma once
#include <Wire.h>

// ─────────────────────────────────────────────
//  Configuración
// ─────────────────────────────────────────────
#define MPU_ADDR        0x68    // AD0 en GND → 0x68 | AD0 en 3.3V → 0x69
#define CALIBRATION_SAMPLES 2000
#define FILTER_ALPHA    0.98f   // filtro complementario (0.95-0.98 para drones)
#define LOOP_HZ         250     // frecuencia de loop en Hz
#define LOOP_US         (1000000 / LOOP_HZ)

// ─────────────────────────────────────────────
//  Rangos del sensor
//  Acelerómetro: ±2g  → sensibilidad 16384 LSB/g
//  Giroscopio:   ±500°/s → sensibilidad 65.5 LSB/°/s
// ─────────────────────────────────────────────
#define ACCEL_SCALE     16384.0f
#define GYRO_SCALE      65.5f

// ─────────────────────────────────────────────
//  Estructura de datos de la IMU
// ─────────────────────────────────────────────
struct IMUData {
    // Valores crudos calibrados (unidades del sensor)
    float ax, ay, az;   // acelerómetro en g
    float gx, gy, gz;   // giroscopio en °/s

    // Ángulos filtrados (grados)
    float roll;         // rotación sobre eje X (lado a lado)
    float pitch;        // rotación sobre eje Y (adelante/atrás)
    // yaw: NO confiable sin magnetómetro — se acumula drift
    // float yaw;

    // Temperatura del sensor (°C)
    float temp;

    // Estado
    bool calibrated;
    bool initialized;
};

// ─────────────────────────────────────────────
//  Offsets de calibración (calculados en boot)
// ─────────────────────────────────────────────
struct IMUOffsets {
    float ax, ay, az;
    float gx, gy, gz;
};

// ─────────────────────────────────────────────
//  Variables globales del módulo
// ─────────────────────────────────────────────
static IMUData   imu;
static IMUOffsets offsets;
static unsigned long lastLoopTime = 0;

// ─────────────────────────────────────────────
//  Escritura de registro I2C
// ─────────────────────────────────────────────
static void mpu_write(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

// ─────────────────────────────────────────────
//  Lectura de registro I2C (1 byte)
// ─────────────────────────────────────────────
static uint8_t mpu_read(uint8_t reg) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_ADDR, (uint8_t)1);
    return Wire.read();
}

// ─────────────────────────────────────────────
//  Lectura de 6 registros de 16 bits (burst)
// ─────────────────────────────────────────────
static void mpu_read_raw(int16_t& ax, int16_t& ay, int16_t& az,
                          int16_t& gx, int16_t& gy, int16_t& gz,
                          int16_t& temp) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);  // registro ACCEL_XOUT_H
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_ADDR, (uint8_t)14);

    ax   = (Wire.read() << 8) | Wire.read();
    ay   = (Wire.read() << 8) | Wire.read();
    az   = (Wire.read() << 8) | Wire.read();
    temp = (Wire.read() << 8) | Wire.read();
    gx   = (Wire.read() << 8) | Wire.read();
    gy   = (Wire.read() << 8) | Wire.read();
    gz   = (Wire.read() << 8) | Wire.read();
}

// ─────────────────────────────────────────────
//  Inicialización del MPU-6050
// ─────────────────────────────────────────────
bool imu_init() {
    Wire.begin(21, 22);       // SDA=GPIO21, SCL=GPIO22 (pines I2C del ESP32)
    Wire.setClock(400000);    // I2C Fast Mode 400kHz

    // Verificar que el sensor responde (WHO_AM_I = 0x75, esperamos 0x68)
    uint8_t who = mpu_read(0x75);
    if (who != 0x68) {
        Serial.printf("[IMU] Error: WHO_AM_I = 0x%02X (esperado 0x68)\n", who);
        imu.initialized = false;
        return false;
    }

    mpu_write(0x6B, 0x00);   // PWR_MGMT_1: despertar el sensor, clock interno
    delay(100);

    mpu_write(0x6B, 0x01);   // Usar PLL con giroscopio X como referencia (más estable)
    delay(10);

    mpu_write(0x1A, 0x03);   // DLPF (Digital Low Pass Filter): ~44Hz accel, ~42Hz gyro
                               // Reduce ruido de vibraciones de motores

    mpu_write(0x1B, 0x08);   // GYRO_CONFIG: rango ±500°/s
    mpu_write(0x1C, 0x00);   // ACCEL_CONFIG: rango ±2g

    mpu_write(0x19, 0x00);   // SMPLRT_DIV: sin división → 1kHz con DLPF activo

    imu.initialized = true;
    imu.calibrated  = false;
    Serial.println("[IMU] MPU-6050 inicializado OK");
    return true;
}

// ─────────────────────────────────────────────
//  Calibración
//  IMPORTANTE: el dron debe estar quieto y
//  completamente nivelado durante este proceso
// ─────────────────────────────────────────────
void imu_calibrate() {
    if (!imu.initialized) return;

    Serial.println("[IMU] Calibrando... no mover el dron");
    Serial.printf("[IMU] Tomando %d muestras...\n", CALIBRATION_SAMPLES);

    int16_t raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz, raw_temp;
    double sum_ax = 0, sum_ay = 0, sum_az = 0;
    double sum_gx = 0, sum_gy = 0, sum_gz = 0;

    // Descartar las primeras 100 muestras (el sensor necesita estabilizarse)
    for (int i = 0; i < 100; i++) {
        mpu_read_raw(raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz, raw_temp);
        delay(2);
    }

    // Tomar muestras de calibración
    for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
        mpu_read_raw(raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz, raw_temp);

        sum_ax += raw_ax;
        sum_ay += raw_ay;
        sum_az += raw_az;
        sum_gx += raw_gx;
        sum_gy += raw_gy;
        sum_gz += raw_gz;

        // Mostrar progreso cada 500 muestras
        if (i % 500 == 0) {
            Serial.printf("[IMU] Calibrando: %d/%d\n", i, CALIBRATION_SAMPLES);
        }
        delay(2);
    }

    // Calcular offsets (promedio)
    offsets.ax = sum_ax / CALIBRATION_SAMPLES;
    offsets.ay = sum_ay / CALIBRATION_SAMPLES;
    offsets.az = sum_az / CALIBRATION_SAMPLES - ACCEL_SCALE;  // Z debe leer 1g hacia arriba
    offsets.gx = sum_gx / CALIBRATION_SAMPLES;
    offsets.gy = sum_gy / CALIBRATION_SAMPLES;
    offsets.gz = sum_gz / CALIBRATION_SAMPLES;

    imu.calibrated = true;

    Serial.println("[IMU] Calibración completa:");
    Serial.printf("  Accel offsets: ax=%.1f  ay=%.1f  az=%.1f\n",
                  offsets.ax, offsets.ay, offsets.az);
    Serial.printf("  Gyro  offsets: gx=%.1f  gy=%.1f  gz=%.1f\n",
                  offsets.gx, offsets.gy, offsets.gz);
}

// ─────────────────────────────────────────────
//  Actualización (llamar cada ciclo del loop)
//  Retorna true si hubo una lectura nueva
// ─────────────────────────────────────────────
bool imu_update() {
    if (!imu.initialized || !imu.calibrated) return false;

    // Control de tiempo: asegurar frecuencia de loop constante
    unsigned long now = micros();
    float dt = (now - lastLoopTime) / 1000000.0f;

    // Protección contra dt demasiado grande o pequeña
    if (dt < 0.001f || dt > 0.1f) {
        lastLoopTime = now;
        return false;
    }
    lastLoopTime = now;

    // Leer sensor
    int16_t raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz, raw_temp;
    mpu_read_raw(raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz, raw_temp);

    // Aplicar offsets y convertir a unidades físicas
    imu.ax = (raw_ax - offsets.ax) / ACCEL_SCALE;   // en g
    imu.ay = (raw_ay - offsets.ay) / ACCEL_SCALE;
    imu.az = (raw_az - offsets.az) / ACCEL_SCALE;

    imu.gx = (raw_gx - offsets.gx) / GYRO_SCALE;   // en °/s
    imu.gy = (raw_gy - offsets.gy) / GYRO_SCALE;
    imu.gz = (raw_gz - offsets.gz) / GYRO_SCALE;

    // Temperatura: fórmula del datasheet
    imu.temp = raw_temp / 340.0f + 36.53f;

    // ─── Filtro complementario ───────────────────
    // El acelerómetro es preciso en estado estático pero ruidoso en vibración
    // El giroscopio es preciso en movimiento pero tiene drift acumulado
    // Combinamos ambos con un factor α
    //
    //   ángulo = α × (ángulo + gyro × dt) + (1-α) × ángulo_accel
    //
    float accel_roll  = atan2f(imu.ay, imu.az) * 180.0f / M_PI;
    float accel_pitch = atan2f(-imu.ax, sqrtf(imu.ay * imu.ay + imu.az * imu.az))
                        * 180.0f / M_PI;

    imu.roll  = FILTER_ALPHA * (imu.roll  + imu.gx * dt) + (1.0f - FILTER_ALPHA) * accel_roll;
    imu.pitch = FILTER_ALPHA * (imu.pitch + imu.gy * dt) + (1.0f - FILTER_ALPHA) * accel_pitch;

    return true;
}

// ─────────────────────────────────────────────
//  Debug por Serial (útil durante desarrollo)
// ─────────────────────────────────────────────
void imu_print() {
    Serial.printf("[IMU] Roll=%6.2f°  Pitch=%6.2f°  |  "
                  "ax=%5.2fg  ay=%5.2fg  az=%5.2fg  |  "
                  "gx=%6.1f  gy=%6.1f  gz=%6.1f  |  "
                  "Temp=%.1f°C\n",
                  imu.roll, imu.pitch,
                  imu.ax, imu.ay, imu.az,
                  imu.gx, imu.gy, imu.gz,
                  imu.temp);
}

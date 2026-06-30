// ─────────────────────────────────────────────
//  main.ino  —  Test de IMU para dron ESP32
//  Paso 1: verificar que la IMU lee y calibra OK
//  antes de agregar PID y motores
// ─────────────────────────────────────────────
#include "imu.h"

// Intervalo de debug por Serial (ms)
#define DEBUG_INTERVAL_MS 100

unsigned long lastDebugTime = 0;

void setup() {
    Serial.begin(115200);
    delay(1000);  // Esperar que el monitor serie se conecte
    Serial.println("\n=== Dron ESP32 — Test IMU ===\n");

    // Inicializar IMU
    if (!imu_init()) {
        Serial.println("[ERROR] No se pudo inicializar el MPU-6050");
        Serial.println("  Verificar:");
        Serial.println("  - Conexiones SDA (GPIO21) y SCL (GPIO22)");
        Serial.println("  - Alimentación 3.3V al sensor");
        Serial.println("  - Dirección I2C (0x68 con AD0 en GND)");
        while (true) { delay(1000); }  // Detener ejecución
    }

    // Calibrar (el dron debe estar quieto y nivelado)
    Serial.println("\n[SETUP] Dron debe estar quieto y nivelado.");
    Serial.println("[SETUP] Calibrando en 3 segundos...\n");
    delay(3000);

    imu_calibrate();

    Serial.println("\n[SETUP] Listo. Iniciando loop de lectura.\n");
    lastLoopTime = micros();
}

void loop() {
    // Actualizar IMU a la frecuencia definida (250 Hz)
    imu_update();

    // Debug por Serial cada 100ms (no saturar el puerto)
    unsigned long now = millis();
    if (now - lastDebugTime >= DEBUG_INTERVAL_MS) {
        lastDebugTime = now;
        imu_print();
    }
}

/*
 * TEST DE MOTORES 

 */

// --- CONFIGURACIÓN DE PINES ---
// Asegúrate de que estos sean los pines donde conectaste los GATE
const int pinMotor1 = 23; 
const int pinMotor2 = 22;
const int pinMotor3 = 21;
const int pinMotor4 = 19;

// --- CONFIGURACIÓN PWM ---
const int frecuencia = 5000; // 5 KHz
const int resolucion = 8;    // 8 bits (0-255)

void setup() {
  Serial.begin(9600);
  Serial.println("--- INICIANDO TEST DE MOTORES (v3.0) ---");
  delay(2000);

  // EN LA NUEVA VERSIÓN: Solo se usa ledcAttach directo al pin
  // Sintaxis: ledcAttach(pin, frecuencia, resolución)
  ledcAttach(pinMotor1, frecuencia, resolucion);
  ledcAttach(pinMotor2, frecuencia, resolucion);
  ledcAttach(pinMotor3, frecuencia, resolucion);
  ledcAttach(pinMotor4, frecuencia, resolucion);
}

void loop() {
  // Probar Motor 1
  pruebaMotor(1, pinMotor1);
  delay(1000);

  // Probar Motor 2
  pruebaMotor(2, pinMotor2);
  delay(1000);

  // Probar Motor 3
  //pruebaMotor(3, pinMotor3);
  //delay(1000);

  // Probar Motor 4
  //pruebaMotor(4, pinMotor4);
  //delay(2000); 
}

// Función auxiliar modificada para recibir el PIN en lugar del CANAL
void pruebaMotor(int numeroMotor, int pin) {
  Serial.print("Acelerando Motor ");
  Serial.println(numeroMotor);

  // Acelerar
  for (int velocidad = 0; velocidad <= 150; velocidad += 5) {
    ledcWrite(pin, velocidad); // Ahora se escribe directo al pin
    delay(200);
  }

  delay(500); 

  // Frenar
  for (int velocidad = 150; velocidad >= 0; velocidad -= 5) {
    ledcWrite(pin, velocidad);
    delay(200);
  }
  
  // Asegurar apagado
  ledcWrite(pin, 0);
  Serial.println("Motor Apagado.");
}
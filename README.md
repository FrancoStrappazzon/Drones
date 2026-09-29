<div align="center">
🚁 ESP32 Quadcopter — Dron desde cero

Diseño completo de un microdron: PCB propia, firmware embebido y frame impreso en 3D.


<!-- 📸 Foto principal del dron armado o render del PCB --> <img src="docs/img/hero.jpg" alt="Dron armado" width="600"> </div>
📋 Índice
Sobre el proyecto
Características
Hardware
Esquemático y PCB
Frame
Firmware
Puesta en marcha
Roadmap
Decisiones de diseño
Recursos
Licencia
Sobre el proyecto

Quadcopter construido íntegramente desde cero: sin controladora de vuelo comercial, sin firmware prefabricado. El objetivo del prototipo es simple y deliberado — lograr vuelo estable primero, optimizar después.

El proyecto cubre el stack completo:

Capa	Herramienta	Estado
Electrónica	KiCad	✅ Gerbers generados
Firmware	Arduino IDE 2.x / ESP32	🔄 En desarrollo          
Estructura	Fusion 360 → PETG	📐 En diseño            
Control	PID + filtro complementario	⏳ Pendiente

Nota: Este es un prototipo educativo. El foco está en entender cada capa del sistema, no en competir con una controladora comercial.

Características
Controladora custom basada en ESP32 (dual-core, WiFi integrado)
IMU de 6 ejes MPU-6050 con calibración automática y filtro complementario
Control por WiFi desde el celular vía interfaz web embebida — sin radio ni receptor externo
Motores brushed coreless de 8×16 mm accionados por MOSFETs en topología low-side
Alimentación 1S LiPo con regulación a 3.3 V mediante LDO


Esquemático y PCB

Diseñada en KiCad. ERC y DRC sin errores, Gerbers listos para fabricación.

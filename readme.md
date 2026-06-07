# Robot Car Prism Meter

## Resumen
Robot móvil diseñado para medir dos prismas usando un sensor ultrasónico HC-SR04 montado sobre un servomotor, junto con un segundo servomotor para el posicionamiento del sistema de medición. La plataforma está basada en ESP32, utiliza motores TT DC para el desplazamiento, LEDs azules como señalización y llantas mecanum para lograr movimientos omnidireccionales. Al finalizar la medición, el robot ejecuta un recorrido en forma de S como trayectoria final.

## Quick-Start

### 1. Instalar Arduino IDE
Descarga e instala la última versión de [Arduino IDE](https://www.arduino.cc/en/software/).

### 2. Instalar soporte para ESP32
En Arduino IDE, agrega el gestor de tarjetas de ESP32 desde el Administrador de placas e instala el paquete de la familia ESP32.

### 3. Instalar driver CH340
Si tu placa usa conversor USB a serie CH340, instala el driver correspondiente para que el sistema operativo reconozca el puerto correctamente.

### 4. Abrir el proyecto
Abre el archivo [PrismMeasurement.ino](PrismMeasurement.ino) en Arduino IDE.

### 5. Configurar la placa
Selecciona la placa ESP32 correcta, el puerto serial y verifica que la velocidad de carga sea la adecuada para tu módulo.

### 6. Cargar y probar
Sube el sketch al ESP32 y prueba primero con el robot levantado o sin carga para verificar motores, servos y sensor antes de ejecutar el recorrido completo.

## Modulos

- ESP32
- HC-SR04
- Servomotor
- Motores TT DC
- Blue LEDs
- Llantas mecanum

## Características

- Medición de dos prismas mediante sensor ultrasónico.
- Barrido del sensor con servomotor para mejorar la lectura.
- Control del movimiento con ESP32.
- Desplazamiento omnidireccional con llantas mecanum.
- Señalización visual con LEDs azules.
- Trayectoria final en forma de S.


## Recomendaciones de montaje

- Verifica la polaridad de alimentación antes de energizar el sistema.
- Separa la alimentación de lógica y motores si tu diseño lo permite.
- Asegura el HC-SR04 y los servomotores para evitar vibraciones durante la medición.
- Calibra el recorrido de los motores TT DC y las llantas mecanum antes de usar el robot en una superficie real.
- Calibra cada PWM por movimiento como indica la libreria. Esto dependiendo de los movimientos a usar.


## Nota

Este proyecto combina medición, control de movimiento y posicionamiento mecánico en una sola plataforma móvil pensada para experimentación con microcontroladores y robótica educativa.

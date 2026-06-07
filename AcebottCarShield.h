#ifndef ACEBOTT_CAR_SHIELD_H
#define ACEBOTT_CAR_SHIELD_H

#include "Arduino.h"

// ============================================================
// ACEBOTT ESP32 Car Shield V1.1
// Librería de control de motores
// 
// Mapa de bits del shift register:
// Bit: 7    6    5    4    3    2    1    0
//     M1F  M1B  M2F  M2B  M4B  M3B  M3F  M4F
//
// Motores:
//   M1 = Arriba  Izquierda
//   M2 = Abajo   Izquierda
//   M3 = Arriba  Derecha
//   M4 = Abajo   Derecha
// ============================================================

// --- Pines del shield ---
#define SHCP_PIN  18
#define EN_PIN    16
#define DATA_PIN  5
#define STCP_PIN  17
#define PWM_PIN   19
#define PWM2_PIN  23

// --- Bits de cada motor (mapa real verificado) ---
#define M1_FORWARD   0b10000000  // 128
#define M1_BACKWARD  0b01000000  // 64
#define M2_FORWARD   0b00100000  // 32
#define M2_BACKWARD  0b00010000  // 16
#define M3_FORWARD   0b00000010  // 2
#define M3_BACKWARD  0b00000100  // 4
#define M4_FORWARD   0b00000001  // 1
#define M4_BACKWARD  0b00001000  // 8

class AcebottCarShield {
  public:
    // Constructor
    AcebottCarShield();

    // Inicialización (llamar en setup())
    void begin();

    // --- Control básico ---
    void move(int dir, int speed1, int speed2);   // Control directo del shift register
    void stop();                     // Detener todos los motores

    // --- Movimientos cardinales ---
    void forward(int speedRight = 200, int speedLeft = 200);
    void backward(int speedRight = 200, int speedLeft = 200);

    // --- Giros sobre el eje ---
    void turnRight(int speedRight = 200, int speedLeft = 200);
    void turnLeft(int speedRight = 200, int speedLeft = 200);

    // --- Desplazamiento lateral (Mecanum) ---
    void strafeRight(int speedRight = 200, int speedLeft = 200);
    void strafeLeft(int speedRight = 200, int speedLeft = 200);

    // --- Diagonales (Mecanum) ---
    void diagonalForwardRight(int speedRight = 200, int speedLeft = 200);
    void diagonalForwardLeft(int speedRight = 200, int speedLeft = 200);
    void diagonalBackwardRight(int speedRight = 200, int speedLeft = 200);
    void diagonalBackwardLeft(int speedRight = 200, int speedLeft = 200);

    // --- Control individual de motores ---
    void motorForward(int motor, int speedRight = 200, int speedLeft = 200);   // motor: 1-4
    void motorBackward(int motor, int speedRight = 200, int speedLeft = 200);  // motor: 1-4

  private:
    int _getForwardBit(int motor);
    int _getBackwardBit(int motor);
};

#endif

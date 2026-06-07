#include "AcebottCarShield.h"

// ============================================================
// Constructor
// ============================================================
AcebottCarShield::AcebottCarShield() {}

// ============================================================
// begin() - Inicializa los pines
// ============================================================
void AcebottCarShield::begin() {
  pinMode(SHCP_PIN, OUTPUT);
  pinMode(EN_PIN,   OUTPUT);
  pinMode(DATA_PIN, OUTPUT);
  pinMode(STCP_PIN, OUTPUT);
  pinMode(PWM_PIN,  OUTPUT);
  pinMode(PWM2_PIN, OUTPUT);
  stop();
}

// ============================================================
//   move() - Control directo del shift register
//   dir   : byte con los bits de dirección
//   speed : 0-255
// ============================================================
void AcebottCarShield::move(int dir, int speed1, int speed2) {
  digitalWrite(EN_PIN, LOW); // habilita los driver de los motores
  analogWrite(PWM_PIN, abs(speed1)); //setear velocidad - ruedas derechas
  analogWrite(PWM2_PIN, abs(speed2)); // ruedas izquierdas   #Test with 5 
  digitalWrite(STCP_PIN, LOW); //abrir puerta de datos
  shiftOut(DATA_PIN, SHCP_PIN, MSBFIRST, dir); // enviar bits secuencialmente
  digitalWrite(STCP_PIN, HIGH); // motores reciben la orden
}

// ============================================================
// stop() - Detiene todos los motores
// ============================================================
void AcebottCarShield::stop() {
  move(0, 0, 0);
}

// ============================================================
// Movimientos cardinales
// ============================================================
void AcebottCarShield::forward(int speedRight, int speedLeft) { //10100011
  move(M1_FORWARD | M2_FORWARD | M3_FORWARD | M4_FORWARD, speedRight, speedLeft);
}

void AcebottCarShield::backward(int speedRight, int speedLeft) {
  move(M1_BACKWARD | M2_BACKWARD | M3_BACKWARD | M4_BACKWARD, speedRight, speedLeft);
}

// ============================================================
// Giros sobre el eje central
// ============================================================
void AcebottCarShield::turnRight(int speedRight, int speedLeft) {
  // Lado izquierdo adelante, lado derecho atrás
  move(M1_FORWARD | M2_FORWARD | M3_BACKWARD | M4_BACKWARD, speedRight, speedLeft);
}

void AcebottCarShield::turnLeft(int speedRight, int speedLeft) {
  // Lado derecho adelante, lado izquierdo atrás
  move(M1_BACKWARD | M2_BACKWARD | M3_FORWARD | M4_FORWARD, speedRight, speedLeft);
}

// ============================================================
// Desplazamiento lateral (Mecanum wheel)
// ============================================================
void AcebottCarShield::strafeRight(int speedRight, int speedLeft) {
  move(M1_FORWARD | M2_BACKWARD | M3_BACKWARD | M4_FORWARD, speedRight, speedLeft);
}

void AcebottCarShield::strafeLeft(int speedRight, int speedLeft) {
  move(M1_BACKWARD | M2_FORWARD | M3_FORWARD | M4_BACKWARD, speedRight, speedLeft);
}

// ============================================================
// Diagonales (Mecanum wheel)
// ============================================================
void AcebottCarShield::diagonalForwardRight(int speedRight, int speedLeft) {
  move(M1_FORWARD | M4_FORWARD, speedRight, speedLeft);
}

void AcebottCarShield::diagonalForwardLeft(int speedRight, int speedLeft) {
  move(M2_FORWARD | M3_FORWARD, speedRight, speedLeft);
}

void AcebottCarShield::diagonalBackwardRight(int speedRight, int speedLeft) {
  move(M2_BACKWARD | M3_BACKWARD, speedRight, speedLeft);
}

void AcebottCarShield::diagonalBackwardLeft(int speedRight, int speedLeft) {
  move(M1_BACKWARD | M4_BACKWARD, speedRight, speedLeft);
}

// ============================================================
// Control individual de motores
//   motor: 1=Arriba Izq, 2=Abajo Izq, 3=Arriba Der, 4=Abajo Der
// ============================================================
void AcebottCarShield::motorForward(int motor, int speedRight, int speedLeft) {
  move(_getForwardBit(motor), speedRight, speedLeft);
}

void AcebottCarShield::motorBackward(int motor, int speedRight, int speedLeft) {
  move(_getBackwardBit(motor), speedRight, speedLeft);
}

// ============================================================
// Privados - obtiene el bit de cada motor
// ============================================================
int AcebottCarShield::_getForwardBit(int motor) {
  switch (motor) {
    case 1: return M1_FORWARD;
    case 2: return M2_FORWARD;
    case 3: return M3_FORWARD;
    case 4: return M4_FORWARD;
    default: return 0;
  }
}

int AcebottCarShield::_getBackwardBit(int motor) {
  switch (motor) {
    case 1: return M1_BACKWARD;
    case 2: return M2_BACKWARD;
    case 3: return M3_BACKWARD;
    case 4: return M4_BACKWARD;
    default: return 0;
  }
}

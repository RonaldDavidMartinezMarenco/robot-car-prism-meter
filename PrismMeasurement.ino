#include <Arduino.h>
#include <ESP32Servo.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "AcebottCarShield.h"

#define TRIG_PIN   13
#define ECHO_PIN   14
#define SERVO_PIN  25
#define LED_PIN_1  2
#define LED_PIN_2  12

#define ANGULO_MIN   35
#define ANGULO_MAX  145
#define TOTAL_ANG   (ANGULO_MAX - ANGULO_MIN + 1)

#define TOL_CARA_CM      1.5f
#define SALTO_BORDE_DET  2.5f

#define COMPENSAR_CONO          true
#define ANGULO_CONO_MEDIO_GRD   5.0f

#define PAUSA_MS  600


// PWM segun movimientos. 
#define S1 185 // FORWARD RUEDAS DERECHA
#define S2 185 // FORWARD RUEDAS IZQUIERDA
#define S3 160 // BACKWARD
#define S4 160 // BACKWARD
#define S5 160 // TURN RIGHT & TURN LEFT

#define DIST_OPT_FACTOR   1.37f
#define DIST_TOL          0.35f

#define BLE_NAME     "Robot-Medidor-Prisma"
#define SVC_UUID     "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define CHAR_TX_UUID "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
#define CHAR_RX_UUID "6e400002-b5a3-f393-e0a9-e50e24dcca9e"


struct Transicion {
  int turn1Ms;
  int forward1Ms;

  int turn2Ms;
  int forward2Ms;

  int turn3Ms;

  int turn1Dir;
  int turn2Dir;
  int turn3Dir;
};

struct Caso {
  float anchos[4];
  Transicion transiciones[4];
};


// Los anchos en CASOS son referencias para el ajuste dinámico del robot, no la medida final.
const Caso CASOS[2] = {
  {
    { 30.0f, 30.0f, 30.0f, 30.0f },
    {
      { 850, 1500, 820, 1450, 795, 1,  -1, -1 },
      { 850, 1500, 795, 1450, 790, 1,  -1, -1 },
      { 850, 1500, 820, 1420, 765, 1,  -1, -1 },
      {    0,   0,  0,  0,  0,  1,  1,  1 }
    }
  },
  {
    { 28.0f, 28.0f, 28.0f, 28.0f },
    {
      { 875, 1500, 815, 1500, 850, 1,  -1, 1 },
      { 815, 1450, 875, 1600, 795, -1,  1, 1 },
      { 825, 1350, 855, 1600, 855, -1,  1, 1 },
      { 800, 1350, 855, 1450, 825, -1,  1, 1 }
    }
  }
};


Servo             miServo;
AcebottCarShield  car;
float             dist[TOTAL_ANG];
BLECharacteristic *pTX;
float             esperadoSoloMedir = -1.0f;

volatile int  casoIdx    = 0;
volatile bool flagIniciar = false;
volatile bool modoSoloMedir = false;
volatile bool esperandoEsperadoSolo = false;
volatile bool modoCadena = false;
volatile bool modoSoloMovimiento = false;
volatile bool modoCadenaConS = false;

enum Estado { IDLE, MEDIR, MOVER };
Estado estado  = IDLE;
int    caraIdx = 0;

float caraEsperada[4];


class RxCallback : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *p) override {
    String v = p->getValue().c_str();
    v.trim();
    v.toUpperCase();
    if (v.length() == 0) return;

    if (esperandoEsperadoSolo) {
      float valor = v.toFloat();
      if (valor > 0.0f) {
        esperadoSoloMedir = valor;
        esperandoEsperadoSolo = false;
        flagIniciar = true;
      }
      return;
    }

    if (v == "0") {
      modoSoloMedir = true;
      modoCadena = false;
      modoSoloMovimiento = false;
      modoCadenaConS = false;
      esperandoEsperadoSolo = true;
    } else if (v == "1") {
      modoSoloMedir = false;
      modoCadena = false;
      modoSoloMovimiento = false;
      modoCadenaConS = false;
      casoIdx     = 0;
      flagIniciar = true;
    } else if (v == "2") {
      modoSoloMedir = false;
      modoCadena = false;
      modoSoloMovimiento = false;
      modoCadenaConS = false;
      casoIdx     = 1;
      flagIniciar = true;
    } else if (v == "3") {
      modoSoloMedir = false;
      modoCadena = true;
      modoSoloMovimiento = false;
      modoCadenaConS = false;
      casoIdx = 0;
      flagIniciar = true;
    } else if (v == "4") {
      modoSoloMedir = false;
      modoCadena = false;
      modoSoloMovimiento = true;
      modoCadenaConS = false;
      flagIniciar = true;
    } else if (v == "5") {
      modoSoloMedir = false;
      modoCadena = true;
      modoSoloMovimiento = false;
      modoCadenaConS = true;
      casoIdx = 0;
      flagIniciar = true;
    }
  }
};

void bleTx(const String &msg) {
  pTX->setValue(msg.c_str());
  pTX->notify();
  delay(20);
}

void apagarLeds() {
  digitalWrite(LED_PIN_1, LOW);
  digitalWrite(LED_PIN_2, LOW);
}

void bleInit() {
  BLEDevice::init(BLE_NAME);
  BLEServer  *srv = BLEDevice::createServer();
  BLEService *svc = srv->createService(SVC_UUID);

  pTX = svc->createCharacteristic(CHAR_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pTX->addDescriptor(new BLE2902());

  BLECharacteristic *pRX = svc->createCharacteristic(
    CHAR_RX_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  pRX->setCallbacks(new RxCallback());

  svc->start();
  srv->getAdvertising()->start();
}


float medirDistanciaCruda() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long dur = pulseIn(ECHO_PIN, HIGH, 25000);
  if (dur == 0) return -1.0f;
  float d = dur * 0.01715f;
  return (d < 0.01f || d > 200.0f) ? -1.0f : d;
}

float medirDistanciaMediana() {
  float v[5];
  int n = 0;
  for (int i = 0; i < 5; i++) {
    float d = medirDistanciaCruda();
    if (d > 0) v[n++] = d;
    delay(8);
  }
  if (n == 0) return -1.0f;
  if (n == 1) return v[0];

  for (int i = 1; i < n; i++) {
    float key = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > key) {
      v[j+1] = v[j];
      j--;
    }
    v[j+1] = key;
  }

  if (n % 2 == 1) return v[n/2];
  return (v[n/2 - 1] + v[n/2]) * 0.5f;
}


void barrer() {
  for (int a = ANGULO_MIN; a <= ANGULO_MAX; a++) {
    miServo.write(a);
    delay(30);
    dist[a - ANGULO_MIN] = medirDistanciaMediana();
  }
  miServo.write(90);
  delay(300);
}

void barrerCentrado() {
  for (int a = ANGULO_MIN; a <= ANGULO_MAX; a++)
    dist[a - ANGULO_MIN] = -1.0f;

  for (int a = 60; a <= 120; a += 2) {
    miServo.write(a);
    delay(30);
    float d = medirDistanciaCruda();
    dist[a - ANGULO_MIN] = (d > 0) ? d : -1.0f;
  }
  miServo.write(90);
  delay(200);
}


void polarACartesiano(float r, float anguloServo, float &x, float &y) {
  float theta = radians(anguloServo - 90.0f);
  x = r * sinf(theta);
  y = r * cosf(theta);
}


bool estimarCentro(float &dBase, float &angCentro) {
  float menor = 9999.0f;
  int   idxMin = -1;
  int ini = max(0,           55 - ANGULO_MIN);
  int fin = min(TOTAL_ANG-1, 125 - ANGULO_MIN);

  for (int i = ini; i <= fin; i++) {
    float s = 0.0f; int n = 0;
    for (int j = i-1; j <= i+1; j++) {
      if (j >= 0 && j < TOTAL_ANG && dist[j] > 0) { s += dist[j]; n++; }
    }
    if (n == 0) continue;
    float prom = s / n;
    if (prom < menor) { menor = prom; idxMin = i; }
  }

  if (idxMin < 0) return false;
  dBase     = dist[idxMin] > 0 ? dist[idxMin] : menor;
  angCentro = (float)(idxMin + ANGULO_MIN);
  return true;
}


int detectarBordeIzq(int idxC, float dBase) {
  float limite = dBase + TOL_CARA_CM;
  int   ultimoSobreCara = idxC;
  float dPrev = dBase;

  for (int i = idxC; i >= 0; i--) {
    if (dist[i] < 0) continue;
    if (dist[i] > limite || dist[i] - dPrev > SALTO_BORDE_DET) {
      return ultimoSobreCara;
    }
    ultimoSobreCara = i;
    dPrev = dist[i];
  }
  return ultimoSobreCara;
}

int detectarBordeDer(int idxC, float dBase) {
  float limite = dBase + TOL_CARA_CM;
  int   ultimoSobreCara = idxC;
  float dPrev = dBase;

  for (int i = idxC; i < TOTAL_ANG; i++) {
    if (dist[i] < 0) continue;
    if (dist[i] > limite || dist[i] - dPrev > SALTO_BORDE_DET) {
      return ultimoSobreCara;
    }
    ultimoSobreCara = i;
    dPrev = dist[i];
  }
  return ultimoSobreCara;
}

float anchoEuclideo(float xIzq, float yIzq, float xDer, float yDer) {
  float dx = xDer - xIzq;
  float dy = yDer - yIzq;
  return sqrtf(dx*dx + dy*dy);
}


float anchoSenCos(float rIzq, float angIzqGrados, float rDer, float angDerGrados) {
  float xIzq = rIzq * sinf(radians(angIzqGrados - 90.0f));
  float xDer = rDer * sinf(radians(angDerGrados - 90.0f));
  return fabsf(xDer - xIzq);
}

float anchoTangente(float dBase, float angIzqGrados, float angDerGrados) {
  float thetaIzq = radians(90.0f - angIzqGrados);
  float thetaDer = radians(angDerGrados - 90.0f);
  return dBase * (tanf(thetaIzq) + tanf(thetaDer));
}

float anchoAjusteRecta(int idxIzq, int idxDer) {
  const int MAX_PUNTOS = TOTAL_ANG;
  float xs[MAX_PUNTOS], ys[MAX_PUNTOS];
  int n = 0;

  for (int i = idxIzq; i <= idxDer; i++) {
    if (dist[i] <= 0) continue;
    float x, y;
    polarACartesiano(dist[i], (float)(i + ANGULO_MIN), x, y);
    xs[n] = x;
    ys[n] = y;
    n++;
  }

  if (n < 3) return -1.0f;

  float sx = 0, sy = 0, sxx = 0, sxy = 0;
  for (int i = 0; i < n; i++) {
    sx  += xs[i];
    sy  += ys[i];
    sxx += xs[i] * xs[i];
    sxy += xs[i] * ys[i];
  }
  float den = n * sxx - sx * sx;
  if (fabsf(den) < 0.01f) {
    float dx = xs[n-1] - xs[0];
    float dy = ys[n-1] - ys[0];
    return sqrtf(dx*dx + dy*dy);
  }

  float m = (n * sxy - sx * sy) / den;
  float dx = xs[n-1] - xs[0];
  float dy = ys[n-1] - ys[0];
  float norm = sqrtf(1.0f + m*m);
  return fabsf(dx + m * dy) / norm;
}


enum MetodoAncho {
  METODO_EUCLIDEO,
  METODO_SEN_COS,
  METODO_TANGENTE,
  METODO_RECTA
};

MetodoAncho elegirMetodoPorAngulo(float angCentro, float angIzq, float angDer, float anchoRecta) {
  float descentrado = fabsf(angCentro - 90.0f);
  float simetria = fabsf((angCentro - angIzq) - (angDer - angCentro));
  float apertura = angDer - angIzq;

  if (descentrado <= 3.0f && simetria <= 3.0f) return METODO_TANGENTE;

  if (descentrado <= 10.0f && simetria <= 6.0f) return METODO_SEN_COS;

  if (anchoRecta > 0.0f && apertura >= 18.0f) return METODO_RECTA;

  return METODO_EUCLIDEO;
}

float medirCara(int num) {
  barrer();

  float dBase, angC;
  if (!estimarCentro(dBase, angC)) return -1.0f;

  int idxC = (int)(angC - ANGULO_MIN);
  int idxIzq = detectarBordeIzq(idxC, dBase);
  int idxDer = detectarBordeDer(idxC, dBase);

  if (idxIzq < 0 || idxDer < 0 || idxDer <= idxIzq) return -1.0f;

  float rIzq    = dist[idxIzq];
  float rDer    = dist[idxDer];
  float angIzq  = (float)(idxIzq + ANGULO_MIN);
  float angDer  = (float)(idxDer + ANGULO_MIN);

  float xIzq, yIzq, xDer, yDer;
  polarACartesiano(rIzq, angIzq, xIzq, yIzq);
  polarACartesiano(rDer, angDer, xDer, yDer);

  float w_euc = anchoEuclideo(xIzq, yIzq, xDer, yDer);
  float w_sc  = anchoSenCos(rIzq, angIzq, rDer, angDer);
  float w_tan = anchoTangente(dBase, angIzq, angDer);
  float w_lin = anchoAjusteRecta(idxIzq, idxDer);
  
  float compensacion = 0.0f;
  if (COMPENSAR_CONO) {
    compensacion = 2.0f * dBase * tanf(radians(ANGULO_CONO_MEDIO_GRD));
  }

  MetodoAncho metodo = elegirMetodoPorAngulo(angC, angIzq, angDer, w_lin);
  float ancho_final = -1.0f;

  switch (metodo) {
    case METODO_TANGENTE: ancho_final = w_tan; break;
    case METODO_SEN_COS:  ancho_final = w_sc; break;
    case METODO_RECTA:    ancho_final = w_lin; break;
    default:              ancho_final = w_euc; break;
  }

  ancho_final -= compensacion;
  if (ancho_final < 1.0f) ancho_final = 1.0f;

  if (ancho_final <= 0) return -1.0f;

  bleTx("Cara " + String(num) + ": " + String(ancho_final, 1) + " cm");
  return ancho_final;
}


bool ajustarDistancia(float dMin, float dMax, float dOpt) {
  const int   PULSO_MS    = 20;
  const int   ESTAB_MS    = 30;
  const int   MAX_PASOS   = 600;
  const float TOL_PASO_CM = 0.1f;

  bool semovio = false;
  miServo.write(90);
  delay(80);

  for (int paso = 0; paso < MAX_PASOS; paso++) {
    float d = medirDistanciaCruda();
    if (d <= 0) {
      delay(ESTAB_MS);
      continue;
    }

    if (d >= dMin && d <= dMax) {
      return semovio;
    }

    if (fabsf(d - dOpt) < TOL_PASO_CM) {
      return semovio;
    }

    if (d > dOpt) {
      car.forward(S1, S2);
    } else {
      car.backward(S3, S4);
    }
    delay(PULSO_MS);
    car.stop();
    delay(ESTAB_MS);
    semovio = true;
  }

  return semovio;
}

void centrarUnaPasada(float esperadoCm) {
  float dMin, dMax, dOpt;
  if (esperadoCm == 10.0f) {
    dMin = 12.5f; dMax = 14.1f; dOpt = 13.3f;
  } else if (esperadoCm == 17.0f) {
    dMin = 21.2f; dMax = 23.9f; dOpt = 22.5f;
  } else if (esperadoCm == 22.0f) {
    dMin = 23.9f; dMax = 24.9f; dOpt = 24.1f;
  } 
  else if (esperadoCm == 28.0f)
  {
    dMin = 24.2f; dMax = 25.4f; dOpt = 24.8f; 
  }
  else if (esperadoCm == 30.0f)
  {
    dMin = 25.0f; dMax = 25.8f; dOpt = 25.4; 
  }
  else if (esperadoCm > 0) {
    dOpt = esperadoCm * DIST_OPT_FACTOR;
    dMin = dOpt * (1.0f - DIST_TOL);
    dMax = dOpt * (1.0f + DIST_TOL);
  } else {
    dOpt = 14.0f; 
    dMin = dOpt * (1.0f - DIST_TOL); 
    dMax = dOpt * (1.0f + DIST_TOL);
  }
  ajustarDistancia(dMin, dMax, dOpt);
}


void ejecutarTransicion(const Transicion &t) {

  if (t.turn1Ms > 0) {
    if (t.turn1Dir >= 0) car.turnRight(S5, S5);
    else                 car.turnLeft(S5, S5);

    delay(t.turn1Ms);
    car.stop();
    delay(PAUSA_MS);
  }

  if (t.forward1Ms > 0) {
    car.forward(S1, S2);

    delay(t.forward1Ms);
    car.stop();
    delay(PAUSA_MS);
  }

  if (t.turn2Ms > 0) {
    if (t.turn2Dir >= 0) car.turnRight(S5, S5);
    else                 car.turnLeft(S5, S5);

    delay(t.turn2Ms);
    car.stop();
    delay(PAUSA_MS);
  }

  if (t.forward2Ms > 0) {
    car.forward(S1, S2);

    delay(t.forward2Ms);
    car.stop();
    delay(PAUSA_MS);
  }

  if (t.turn3Ms > 0) {
    if (t.turn3Dir >= 0) car.turnRight(S5, S5);
    else                 car.turnLeft(S5, S5);

    delay(t.turn3Ms);
    car.stop();
  }
}


void movimientoEnS() {

  car.turnRight(S5, S5); delay(830);car.stop(); delay(PAUSA_MS);

  car.forward(S1, S2); delay(1500);car.stop(); delay(PAUSA_MS);

  car.turnLeft(S5, S5); delay(750);car.stop(); delay(PAUSA_MS);

  car.forward(S1, S2); delay(2900);car.stop(); delay(PAUSA_MS);

  car.turnLeft(S5, S5); delay(750);car.stop(); delay(PAUSA_MS);

  car.forward(S1, S2);     delay(2700); car.stop(); delay(PAUSA_MS);
  car.turnLeft(S5, S5);    delay(800); car.stop(); delay(PAUSA_MS);

  car.forward(S1, S2);     delay(2900); car.stop(); delay(PAUSA_MS);
  car.turnRight(S5, S5);    delay(850); car.stop(); delay(PAUSA_MS);

  car.forward(S1, S2);     delay(2900); car.stop(); delay(PAUSA_MS);
  car.turnRight(S5, S5);   delay(875); car.stop(); delay(PAUSA_MS);

  car.forward(S1, S2);     delay(1450); car.stop(); delay(PAUSA_MS);
}


void setup() {
  Serial.begin(9600);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(LED_PIN_1, OUTPUT);
  pinMode(LED_PIN_2, OUTPUT);
  digitalWrite(LED_PIN_1, LOW);
  digitalWrite(LED_PIN_2, LOW);

  ESP32PWM::allocateTimer(0); ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2); ESP32PWM::allocateTimer(3);
  miServo.setPeriodHertz(50);
  miServo.attach(SERVO_PIN, 500, 2400);
  miServo.write(90);
  delay(500);

  car.begin();
  car.stop();

  bleInit();
}


void loop() {
  switch (estado) {

    case IDLE:
      if (flagIniciar) {
        flagIniciar = false;
        caraIdx     = 0;

        if (modoSoloMovimiento) {
          movimientoEnS();
          modoSoloMovimiento = false;
          digitalWrite(LED_PIN_1, HIGH);
          digitalWrite(LED_PIN_2, HIGH);
          estado = IDLE;
          break;
        }

        if (modoSoloMedir) {
          for (int i = 0; i < 4; i++) {
            caraEsperada[i] = 0.0f;
          }
          caraEsperada[0] = esperadoSoloMedir;
        } else {
          for (int i = 0; i < 4; i++) {
            caraEsperada[i] = CASOS[casoIdx].anchos[i];
          }
        }
        apagarLeds();
        bleTx("=== Medicion de Caja " + String(casoIdx + 1) + " ===");

        if (!modoSoloMedir && casoIdx != 1) {
          centrarUnaPasada(caraEsperada[0]);
        }
        estado = MEDIR;
      }
      break;

    case MEDIR:
      if (casoIdx == 1) {
        ejecutarTransicion(CASOS[casoIdx].transiciones[caraIdx]);
        delay(400);
        centrarUnaPasada(caraEsperada[caraIdx]);
      }
      medirCara(caraIdx + 1);

      if (modoSoloMedir) {
        estado = IDLE;
        break;
      }

      caraIdx++;
      if (caraIdx >= 4) {
        if (modoCadena && casoIdx == 0) {
          casoIdx = 1;
          caraIdx = 0;
          for (int i = 0; i < 4; i++) {
            caraEsperada[i] = CASOS[casoIdx].anchos[i];
          }
          apagarLeds();
          bleTx("=== Medicion de Caja 2 ===");
          estado = MEDIR;
        } else {
          if (modoCadenaConS) {
            movimientoEnS();
            digitalWrite(LED_PIN_1, HIGH);
            digitalWrite(LED_PIN_2, HIGH);
          }
          modoCadena = false;
          modoCadenaConS = false;
          estado = IDLE;
        }
      } else {
        estado = (casoIdx == 1) ? MEDIR : MOVER;
      }
      break;

    case MOVER:
      if (casoIdx == 1) {
        estado = MEDIR;
        break;
      }
      ejecutarTransicion(CASOS[casoIdx].transiciones[caraIdx - 1]);
      delay(400);
      centrarUnaPasada(caraEsperada[caraIdx]);
      estado = MEDIR;
      break;
  }
}
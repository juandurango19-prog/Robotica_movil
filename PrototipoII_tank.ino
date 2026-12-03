/*
  ROBOT ESP32 - MODO AUTONOMO + MODO CONTROL REMOTO (WiFi)
  ESP32 NodeMCU 38 pines (Arduino core 2.x)

  Sharp izquierdo: GPIO 34   Sharp derecho: GPIO 35
  HC-SR04 delante: TRIG 18 / ECHO 19
  HC-SR04 detras:  TRIG 16 / ECHO 17
  Motor izq: IN1 26, IN2 27, ENA 25
  Motor der: IN3 22, IN4 23, ENB 21
  Encoder izq: A=13  B=14
  Encoder der: A=33  B=32

  La pagina web tiene dos pestanas:
    - AUTONOMO: evita colisiones, PID de recta y giros de 90 grados
    - CONTROL REMOTO: botones de direccion (mantener pulsado para mover),
      velocidad ajustable, PID de recta al ir adelante/atras, parada de
      seguridad si se pierde la conexion y proteccion contra choques.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>

const char* ssid = "ROBOT_Garza";
const char* password = "robot1234";
WebServer server(80);
Preferences preferencias;

// ---------- PINES ----------
#define IN1 26
#define IN2 27
#define ENA 25
#define IN3 22
#define IN4 23
#define ENB 21

#define SHARP_IZQUIERDO 34
#define SHARP_DERECHO   35
#define TRIG_DELANTE 18
#define ECHO_DELANTE 19
#define TRIG_DETRAS  16
#define ECHO_DETRAS  17

#define ENC_L_A 13
#define ENC_L_B 14
#define ENC_R_A 33
#define ENC_R_B 32

// ---------- PWM (ESP32 core 2.x) ----------
#define CANAL_A 0
#define CANAL_B 1
const int frecuencia = 1000;
const int resolucion = 8;

// ---------- MODO DE OPERACION ----------
enum Modo { MODO_AUTO, MODO_REMOTO };
Modo modo = MODO_AUTO;

// ---------- PARAMETROS DE MOVIMIENTO ----------
int VELOCIDAD_AVANCE = 160;
int VELOCIDAD_GIRO   = 170;
int VELOCIDAD_GIRO_LENTA = 120;
int VELOCIDAD_RETRO  = 150;

const bool INVERTIR_GIRO = false;

// ---------- PID DE LINEA RECTA ----------
float Kp = 1.0;
float Ki = 0.08;
float Kd = 0.5;

int PWM_MIN  = 90;
int CORR_MAX = 60;
const unsigned long PERIODO_CTRL_MS = 50;

float integral = 0;
float errorAnterior = 0;
float correccion = 0;
int pwmIzquierdo = 0;
int pwmDerecho = 0;

// ---------- GIRO DE 90 GRADOS ----------
long cuentas90Izq = 500;
long cuentas90Der = 500;
const long CUENTAS_FRENO = 15;
const float KP_GIRO = 0.8;
const float CORR_GIRO_MAX = 30;

// ---------- CONTROL REMOTO ----------
int  velRemoto = 180;                       // PWM 90..255 (ajustable en la web)
const float FACTOR_CURVA = 0.4;             // rueda interior en las curvas
const unsigned long TIMEOUT_REMOTO_MS = 400; // sin ordenes -> parada
const float DISTANCIA_PARADA_ATRAS = 15.0;  // cm
bool proteccionFrontal = true;              // frena ante obstaculos
char cmdRemoto = 'S';
bool bloqueado = false;                     // parado por proteccion
unsigned long ultimoCmd = 0;

// ---------- NAVEGACION AUTONOMA ----------
int   umbralSharp = 1500;          // mV
float distanciaParada = 25.0;      // cm
const float DISTANCIA_MAXIMA = 50.0;
const float DISTANCIA_LIBRE_ATRAS = 20.0;
const unsigned long TIMEOUT_US = 10000;

const unsigned long GIRO_MAX_MS = 4000;
const unsigned long RETRO_MS    = 600;
const unsigned long ASENTAR_MS  = 250;
const unsigned long PERIODO_FRENTE_MS = 60;

// ---------- ESTADO AUTONOMO ----------
enum Estado { PARADO, AVANZANDO, EVALUANDO, GIRANDO, ASENTANDO, RETROCEDIENDO, ERROR_ENCODER };
Estado estado = PARADO;
bool autonomo = false;
bool giroPrueba = false;
bool sensoresCompletos = false;
int  sentidoGiro = 0;              // -1 izquierda, 1 derecha
int  ultimoGiro = 1;
unsigned long tEstado = 0;
unsigned long esperaEval = 150;
unsigned long ultimaLecturaFrente = 0;
float cuentasGiroReal = 0;

// ---------- ENCODERS ----------
volatile long cntL = 0;
volatile long cntR = 0;
portMUX_TYPE muxEncoders = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR isrL() {
  portENTER_CRITICAL_ISR(&muxEncoders);
  cntL++;
  portEXIT_CRITICAL_ISR(&muxEncoders);
}

void IRAM_ATTR isrR() {
  portENTER_CRITICAL_ISR(&muxEncoders);
  cntR++;
  portEXIT_CRITICAL_ISR(&muxEncoders);
}

void leerEncoders(long &izq, long &der) {
  portENTER_CRITICAL(&muxEncoders);
  izq = cntL;
  der = cntR;
  portEXIT_CRITICAL(&muxEncoders);
}

long baseL = 0, baseR = 0, lastL = 0, lastR = 0;
unsigned long ultimoCtrl = 0;

void resetControl() {
  long l, r;
  leerEncoders(l, r);
  baseL = l; baseR = r;
  lastL = l; lastR = r;
  integral = 0;
  errorAnterior = 0;
  correccion = 0;
  ultimoCtrl = millis();
}

// ---------- PARAMETROS GUARDADOS ----------
void cargarParametros() {
  preferencias.begin("robot", false);
  Kp = preferencias.getFloat("kp", 1.0);
  Ki = preferencias.getFloat("ki", 0.08);
  Kd = preferencias.getFloat("kd", 0.5);
  cuentas90Izq = preferencias.getLong("c90i", 500);
  cuentas90Der = preferencias.getLong("c90d", 500);
  velRemoto = preferencias.getInt("vrem", 180);
  proteccionFrontal = preferencias.getBool("prot", true);

  if (!isfinite(Kp) || Kp < 0 || Kp > 20 ||
      !isfinite(Ki) || Ki < 0 || Ki > 100 ||
      !isfinite(Kd) || Kd < 0 || Kd > 5) {
    Kp = 1.0; Ki = 0.08; Kd = 0.5;
  }
  if (cuentas90Izq < 50 || cuentas90Izq > 5000) cuentas90Izq = 500;
  if (cuentas90Der < 50 || cuentas90Der > 5000) cuentas90Der = 500;
  if (velRemoto < 90 || velRemoto > 255) velRemoto = 180;
}

void guardarParametros() {
  preferencias.putFloat("kp", Kp);
  preferencias.putFloat("ki", Ki);
  preferencias.putFloat("kd", Kd);
  preferencias.putLong("c90i", cuentas90Izq);
  preferencias.putLong("c90d", cuentas90Der);
  preferencias.putInt("vrem", velRemoto);
  preferencias.putBool("prot", proteccionFrontal);
}

// ---------- SENSORES ----------
int voltajeIzquierdo = 0, voltajeDerecho = 0;
bool obstaculoIzquierdo = false, obstaculoDerecho = false;
float distanciaDelante = -1, distanciaDetras = -1;

float medirDistancia(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(3);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long d = pulseIn(echoPin, HIGH, TIMEOUT_US);
  if (d == 0) return -1;
  float dist = d * 0.0343 / 2.0;
  if (dist > DISTANCIA_MAXIMA) return -1;
  return dist;
}

void leerFrente() {
  distanciaDelante = medirDistancia(TRIG_DELANTE, ECHO_DELANTE);
}

void leerTodos() {
  voltajeIzquierdo = analogReadMilliVolts(SHARP_IZQUIERDO);
  voltajeDerecho   = analogReadMilliVolts(SHARP_DERECHO);
  obstaculoIzquierdo = voltajeIzquierdo >= umbralSharp;
  obstaculoDerecho   = voltajeDerecho   >= umbralSharp;

  leerFrente();
  delay(30);
  distanciaDetras = medirDistancia(TRIG_DETRAS, ECHO_DETRAS);
  sensoresCompletos = true;
}

bool frenteObstruido() {
  return distanciaDelante >= 0 && distanciaDelante < distanciaParada;
}

bool atrasObstruido() {
  return distanciaDetras >= 0 && distanciaDetras < DISTANCIA_PARADA_ATRAS;
}

// ---------- MOTORES ----------
void pwm(int l, int r) {
  pwmIzquierdo = constrain(l, 0, 255);
  pwmDerecho   = constrain(r, 0, 255);
  ledcWrite(CANAL_A, pwmIzquierdo);
  ledcWrite(CANAL_B, pwmDerecho);
}

void detener() {
  ledcWrite(CANAL_A, 0);
  ledcWrite(CANAL_B, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  pwmIzquierdo = 0;
  pwmDerecho = 0;
}

void dirAdelante() {
  digitalWrite(IN1, HIGH);  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}

void dirAtras() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
}

void dirGiro(int sentido) {  // -1 izq, 1 der
  bool izq = (sentido < 0);
  if (INVERTIR_GIRO) izq = !izq;
  if (izq) {
    digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
    digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
  } else {
    digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  }
}

// ---------- CONTROL PID DE RECTA ----------
void controlPID(int base) {
  unsigned long ahora = millis();
  if (ahora - ultimoCtrl < PERIODO_CTRL_MS) return;

  float dt = (ahora - ultimoCtrl) / 1000.0;
  ultimoCtrl = ahora;

  long actualL, actualR;
  leerEncoders(actualL, actualR);

  long deltaL = actualL - lastL;
  long deltaR = actualR - lastR;
  lastL = actualL;
  lastR = actualR;

  float error = (float)(deltaL - deltaR);

  integral += error * dt;
  integral = constrain(integral, -1000.0, 1000.0);

  float derivada = 0;
  if (dt > 0) derivada = (error - errorAnterior) / dt;
  errorAnterior = error;

  correccion = Kp * error + Ki * integral + Kd * derivada;
  correccion = constrain(correccion, -(float)CORR_MAX, (float)CORR_MAX);

  int pwmL = constrain(base - (int)correccion, PWM_MIN, 255);
  int pwmR = constrain(base + (int)correccion, PWM_MIN, 255);
  pwm(pwmL, pwmR);
}

// =====================================================
//  MODO AUTONOMO
// =====================================================
void cambiarEstado(Estado nuevo) {
  estado = nuevo;
  tEstado = millis();
}

void iniciarAvance() {
  sensoresCompletos = false;
  resetControl();
  dirAdelante();
  pwm(VELOCIDAD_AVANCE, VELOCIDAD_AVANCE);
  cambiarEstado(AVANZANDO);
}

void iniciarGiro(int sentido) {
  sentidoGiro = sentido;
  resetControl();
  dirGiro(sentido);
  pwm(VELOCIDAD_GIRO, VELOCIDAD_GIRO);
  cambiarEstado(GIRANDO);
}

void iniciarAutonomo() {
  autonomo = true;
  giroPrueba = false;
  sentidoGiro = 0;
  iniciarAvance();
}

void detenerAutonomo() {
  autonomo = false;
  giroPrueba = false;
  detener();
  cambiarEstado(PARADO);
}

void iniciarGiroPrueba(int sentido) {
  if (estado != PARADO) return;
  autonomo = true;
  giroPrueba = true;
  iniciarGiro(sentido);
}

void evaluar() {
  detener();
  leerTodos();

  bool libreIzq = !obstaculoIzquierdo;
  bool libreDer = !obstaculoDerecho;
  int sentido;

  if (libreIzq && libreDer) {
    sentido = -ultimoGiro;
  } else if (libreIzq) {
    sentido = -1;
  } else if (libreDer) {
    sentido = 1;
  } else {
    bool atrasLibre = distanciaDetras < 0 || distanciaDetras > DISTANCIA_LIBRE_ATRAS;
    sentidoGiro = 0;
    if (atrasLibre) {
      resetControl();
      dirAtras();
      pwm(VELOCIDAD_RETRO, VELOCIDAD_RETRO);
      cambiarEstado(RETROCEDIENDO);
    } else {
      esperaEval = 500;
      cambiarEstado(EVALUANDO);
    }
    return;
  }

  ultimoGiro = sentido;
  iniciarGiro(sentido);
}

void actualizarGiro(unsigned long ahora) {
  long cl, cr;
  leerEncoders(cl, cr);
  long l = labs(cl - baseL);
  long r = labs(cr - baseR);
  float prom = (l + r) / 2.0;
  long objetivo = (sentidoGiro < 0) ? cuentas90Izq : cuentas90Der;

  if (prom >= objetivo - CUENTAS_FRENO) {
    detener();
    cambiarEstado(ASENTANDO);
    return;
  }

  if (ahora - tEstado > GIRO_MAX_MS) {
    detener();
    if (prom < 20) {
      autonomo = false;
      cambiarEstado(ERROR_ENCODER);
    } else {
      cambiarEstado(ASENTANDO);
    }
    return;
  }

  if (ahora - ultimoCtrl >= PERIODO_CTRL_MS) {
    ultimoCtrl = ahora;
    float restante = objetivo - prom;
    int base = (restante < objetivo * 0.3) ? VELOCIDAD_GIRO_LENTA : VELOCIDAD_GIRO;

    float corr = constrain(KP_GIRO * (float)(l - r), -CORR_GIRO_MAX, CORR_GIRO_MAX);
    int pl = constrain((int)(base - corr), PWM_MIN, 255);
    int pr = constrain((int)(base + corr), PWM_MIN, 255);
    pwm(pl, pr);
  }
}

void actualizarAutonomo() {
  if (!autonomo) return;
  unsigned long ahora = millis();

  switch (estado) {

    case AVANZANDO:
      controlPID(VELOCIDAD_AVANCE);
      if (ahora - ultimaLecturaFrente >= PERIODO_FRENTE_MS) {
        ultimaLecturaFrente = ahora;
        leerFrente();
        if (frenteObstruido()) {
          detener();
          esperaEval = 150;
          cambiarEstado(EVALUANDO);
        }
      }
      break;

    case EVALUANDO:
      if (ahora - tEstado >= esperaEval) evaluar();
      break;

    case GIRANDO:
      actualizarGiro(ahora);
      break;

    case ASENTANDO:
      if (ahora - tEstado >= ASENTAR_MS) {
        long cl, cr;
        leerEncoders(cl, cr);
        long l = labs(cl - baseL), r = labs(cr - baseR);
        cuentasGiroReal = (l + r) / 2.0;
        Serial.printf("Giro %d: L=%ld R=%ld\n", sentidoGiro, l, r);
        if (giroPrueba) {
          detenerAutonomo();
        } else {
          sentidoGiro = 0;
          iniciarAvance();
        }
      }
      break;

    case RETROCEDIENDO:
      controlPID(VELOCIDAD_RETRO);
      if (ahora - tEstado >= RETRO_MS) {
        detener();
        esperaEval = 150;
        cambiarEstado(EVALUANDO);
      }
      break;

    default:
      break;
  }
}

// =====================================================
//  MODO CONTROL REMOTO
// =====================================================
// Ordenes: F adelante, B atras, L giro izq, R giro der,
//          G curva adelante-izq, I curva adelante-der,
//          H curva atras-izq,    J curva atras-der, S parar
bool cmdAvanza(char c)   { return c == 'F' || c == 'I' || c == 'G'; }
bool cmdRetrocede(char c){ return c == 'B' || c == 'J' || c == 'H'; }

void comandoRemoto(char c) {
  ultimoCmd = millis();
  if (c == cmdRemoto) return;     // misma orden: solo renueva el "latido"

  cmdRemoto = c;
  bloqueado = false;
  resetControl();

  int v = velRemoto;
  int vi = (int)(velRemoto * FACTOR_CURVA);   // rueda interior en curva

  // Comprobacion previa de obstaculo al empezar a moverse
  if (proteccionFrontal && cmdAvanza(c)) {
    leerFrente();
    if (frenteObstruido()) { detener(); bloqueado = true; return; }
  }
  if (proteccionFrontal && cmdRetrocede(c)) {
    distanciaDetras = medirDistancia(TRIG_DETRAS, ECHO_DETRAS);
    if (atrasObstruido()) { detener(); bloqueado = true; return; }
  }

  switch (c) {
    case 'F': dirAdelante(); pwm(v, v);  break;
    case 'B': dirAtras();    pwm(v, v);  break;
    case 'L': dirGiro(-1);   pwm(v, v);  break;
    case 'R': dirGiro(1);    pwm(v, v);  break;
    case 'I': dirAdelante(); pwm(vi, v); break;   // adelante-derecha
    case 'G': dirAdelante(); pwm(v, vi); break;   // adelante-izquierda
    case 'J': dirAtras();    pwm(vi, v); break;   // atras-derecha
    case 'H': dirAtras();    pwm(v, vi); break;   // atras-izquierda
    default:
      cmdRemoto = 'S';
      detener();
      break;
  }
}

void actualizarRemoto() {
  unsigned long ahora = millis();

  // Seguridad: si dejan de llegar ordenes, el robot se detiene
  if (cmdRemoto != 'S' && ahora - ultimoCmd > TIMEOUT_REMOTO_MS) {
    cmdRemoto = 'S';
    bloqueado = false;
    detener();
  }

  static unsigned long tFrente = 0, tTodos = 0;

  if (proteccionFrontal && cmdAvanza(cmdRemoto) && !bloqueado) {
    // Avanzando: vigila el frente con frecuencia
    if (ahora - tFrente >= PERIODO_FRENTE_MS) {
      tFrente = ahora;
      leerFrente();
      if (frenteObstruido()) { detener(); bloqueado = true; }
    }
  } else if (ahora - tTodos >= 150) {
    tTodos = ahora;
    leerTodos();
    if (proteccionFrontal && cmdRetrocede(cmdRemoto) && !bloqueado && atrasObstruido()) {
      detener();
      bloqueado = true;
    }
  }

  // PID de recta al ir adelante o atras
  if (!bloqueado && (cmdRemoto == 'F' || cmdRemoto == 'B')) {
    controlPID(velRemoto);
  }
}

// =====================================================
//  CAMBIO DE MODO
// =====================================================
void cambiarModo(Modo m) {
  detenerAutonomo();
  cmdRemoto = 'S';
  bloqueado = false;
  modo = m;
  sensoresCompletos = (m == MODO_REMOTO);
  if (m == MODO_REMOTO) leerTodos();
}

const char* nombreEstado() {
  if (modo == MODO_REMOTO) {
    if (bloqueado) return "BLOQUEADO";
    switch (cmdRemoto) {
      case 'F': return "ADELANTE";
      case 'B': return "ATRAS";
      case 'L': return "GIRO IZQ";
      case 'R': return "GIRO DER";
      case 'I': case 'G': return "CURVA ADELANTE";
      case 'J': case 'H': return "CURVA ATRAS";
      default:  return "DETENIDO";
    }
  }
  switch (estado) {
    case AVANZANDO:     return "AVANZANDO";
    case EVALUANDO:     return "EVALUANDO";
    case GIRANDO:       return "GIRANDO 90";
    case ASENTANDO:     return "GIRANDO 90";
    case RETROCEDIENDO: return "RETROCEDIENDO";
    case ERROR_ENCODER: return "ERROR ENCODER";
    default:            return "PARADO";
  }
}

// ---------- PAGINA WEB ----------
const char paginaHTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
<title>Robot ESP32</title>
<style>
*{box-sizing:border-box}
body{margin:0;padding:15px;background:#f1f3f5;color:#222;font-family:Arial,sans-serif;text-align:center}
h2{margin:5px 0 12px}
.container{max-width:650px;margin:auto;background:#fff;padding:15px;border-radius:15px;box-shadow:0 2px 10px #0001}
.tabs{display:flex;gap:6px;margin-bottom:10px}
.tab{flex:1;padding:12px;border-radius:10px 10px 0 0;background:#e2e5e9;color:#555;font-weight:bold;cursor:pointer;border:none;font-size:15px;margin:0}
.tab.activa{background:#222;color:#fff}
canvas{width:100%;max-width:550px;display:block;margin:auto}
.status-grid{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-top:15px}
.sensor{background:#f1f3f5;border-radius:10px;padding:12px}
.sensor h3{font-size:14px;margin:0 0 8px}
.value{font-size:21px;font-weight:bold}
.ok{color:#16834a}.danger{color:#dc3030}.off{color:#999}
.config{margin-top:18px;padding:15px;background:#f1f3f5;border-radius:10px}
input[type=range]{width:100%;margin:12px 0}
input[type=number]{width:90px;padding:6px;font-size:16px;text-align:center}
button{background:#222;color:#fff;border:none;padding:10px 20px;border-radius:7px;cursor:pointer;margin:3px}
button.go{background:#16834a}button.stop{background:#dc3030}
.small{font-size:12px;color:#777}
.estado{font-size:18px;font-weight:bold;margin:12px 0}
.badge{display:inline-block;padding:6px 14px;border-radius:20px;background:#222;color:#fff}
.badge.err{background:#dc3030}
.badge.warn{background:#e08a00}
.panel{padding:10px 0}
.pad{display:grid;grid-template-columns:repeat(3,84px);gap:8px;justify-content:center;margin:12px auto}
.pad button{width:84px;height:70px;font-size:26px;padding:0;margin:0;background:#245caa;
  touch-action:none;user-select:none;-webkit-user-select:none;-webkit-touch-callout:none}
.pad button.act{background:#16834a}
.pad button.parar{background:#dc3030;font-size:18px}
.pad button.giro{background:#5a4bb0}
.chk{margin-top:8px;font-size:14px}
</style>
</head>
<body>
<div class="container">
<h2>Robot ESP32</h2>

<div class="tabs">
 <button class="tab activa" id="tabAuto" onclick="cambiarModo('auto')">Autonomo</button>
 <button class="tab" id="tabRemoto" onclick="cambiarModo('remote')">Control remoto</button>
</div>

<div class="estado">Estado: <span id="estado" class="badge">--</span>
 <span id="giro" class="small"></span></div>

<!-- ============ PANEL AUTONOMO ============ -->
<div id="panelAuto" class="panel">
 <button class="go" onclick="auto(1)">Iniciar</button>
 <button class="stop" onclick="auto(0)">Detener</button>
</div>

<!-- ============ PANEL CONTROL REMOTO ============ -->
<div id="panelRemoto" class="panel" style="display:none">
 <div class="pad" oncontextmenu="return false">
  <button data-c="G">&#8598;</button>
  <button data-c="F">&#8593;</button>
  <button data-c="I">&#8599;</button>
  <button data-c="L" class="giro">&#8634;</button>
  <button class="parar" onclick="parar()">STOP</button>
  <button data-c="R" class="giro">&#8635;</button>
  <button data-c="H">&#8601;</button>
  <button data-c="B">&#8595;</button>
  <button data-c="J">&#8600;</button>
 </div>
 <p class="small">Mantén pulsado para mover. Al soltar, el robot se detiene.<br>
 Teclado: flechas o W A S D. Los botones &#8634; &#8635; giran sobre su eje.</p>
 <h3>Velocidad: <strong id="velValue">180</strong> PWM</h3>
 <input type="range" id="vel" min="90" max="255" step="5" value="180">
 <label class="chk"><input type="checkbox" id="prot" checked onchange="guardarProt()">
  Proteccion contra choques (frena ante obstaculos delante/detras)</label>
</div>

<canvas id="radar"></canvas>

<div class="status-grid">
 <div class="sensor"><h3>DELANTE - HC-SR04</h3><div id="front" class="value">--</div></div>
 <div class="sensor"><h3>DETRAS - HC-SR04</h3><div id="rear" class="value">--</div></div>
 <div class="sensor"><h3>IZQUIERDA - SHARP</h3><div id="left" class="value">--</div><div id="leftVoltage" class="small">-- mV</div></div>
 <div class="sensor"><h3>DERECHA - SHARP</h3><div id="right" class="value">--</div><div id="rightVoltage" class="small">-- mV</div></div>
 <div class="sensor"><h3>ENCODER IZQ</h3><div id="cl" class="value">--</div><div class="small">PWM <span id="pl">0</span></div></div>
 <div class="sensor"><h3>ENCODER DER</h3><div id="cr" class="value">--</div><div class="small">PWM <span id="pr">0</span></div></div>
</div>

<div class="config">
 <h3>Distancia de parada frontal: <strong id="stopValue">25</strong> cm</h3>
 <input type="range" id="stopSlider" min="10" max="45" step="1" value="25">
 <h3>Umbral Sharp: <strong id="thresholdValue">1500</strong> mV</h3>
 <input type="range" id="threshold" min="500" max="3000" step="25" value="1500">
 <button onclick="guardarConfig()">Aplicar</button>
</div>

<div id="cfgAuto">
 <div class="config">
  <h3>PID de linea recta</h3>
  <p>Kp <input type="number" id="kp" step="0.05" min="0" max="20">
     Ki <input type="number" id="ki" step="0.01" min="0" max="100">
     Kd <input type="number" id="kd" step="0.05" min="0" max="5"></p>
  <button onclick="guardarPID()">Guardar PID</button>
  <p class="small">Error: <strong id="err">0</strong> &nbsp; Correccion: <strong id="corr">0</strong></p>
 </div>

 <div class="config">
  <h3>Calibracion giro 90&deg;</h3>
  <p>Cuentas giro IZQ: <input type="number" id="c90i" value="500">
     &nbsp; DER: <input type="number" id="c90d" value="500"></p>
  <button onclick="guardarGiro()">Guardar cuentas</button>
  <p>
   <button onclick="probar(-1)">Probar giro IZQ</button>
   <button onclick="probar(1)">Probar giro DER</button>
  </p>
  <p class="small">Ultimo giro medido: <strong id="real">--</strong> cuentas<br>
  Nueva cuenta = cuenta actual &times; 90 / angulo real medido</p>
 </div>
</div>

<p class="small" id="connection">Conectando con el ESP32...</p>
</div>

<script>
const canvas=document.getElementById("radar");
const ctx=canvas.getContext("2d");
const MAX_DIST=50;
let datos={front:-1,rear:-1,left:false,right:false,full:false,stop:25,turn:0,state:"PARADO"};
let cfgCargada=false;
let modo="auto";

/* ---------- PESTANAS ---------- */
function setTab(m){
  modo=m;
  document.getElementById("tabAuto").className="tab"+(m==="auto"?" activa":"");
  document.getElementById("tabRemoto").className="tab"+(m==="remote"?" activa":"");
  document.getElementById("panelAuto").style.display=m==="auto"?"block":"none";
  document.getElementById("cfgAuto").style.display=m==="auto"?"block":"none";
  document.getElementById("panelRemoto").style.display=m==="remote"?"block":"none";
  setTimeout(resizeCanvas,50);
}
async function cambiarModo(m){
  if(m===modo)return;
  pararLocal();
  try{
    const r=await fetch("/mode?m="+m);
    if(!r.ok)throw new Error();
    setTab(m);
  }catch(e){
    document.getElementById("connection").textContent="No se pudo cambiar de modo";
  }
}

/* ---------- RADAR ---------- */
function resizeCanvas(){
  const size=Math.min(canvas.parentElement.clientWidth-10,550);
  const dpr=window.devicePixelRatio||1;
  canvas.width=size*dpr;canvas.height=size*dpr;
  canvas.style.width=size+"px";canvas.style.height=size+"px";
  ctx.setTransform(dpr,0,0,dpr,0,0);
  dibujarRadar();
}
window.addEventListener("resize",resizeCanvas);

function sector(cx,cy,r,a,w,color){
  ctx.beginPath();ctx.moveTo(cx,cy);
  ctx.arc(cx,cy,r,a-w/2,a+w/2);ctx.closePath();
  ctx.fillStyle=color;ctx.fill();
  ctx.strokeStyle="#555";ctx.lineWidth=0.8;ctx.stroke();
}

function flecha(cx,cy,R,sentido){
  if(!sentido)return;
  const a=sentido<0?Math.PI:0;
  const x=cx+Math.cos(a)*R*0.75, y=cy+Math.sin(a)*R*0.75;
  ctx.fillStyle="#16834a";
  ctx.beginPath();
  ctx.arc(x,y,9,0,Math.PI*2);ctx.fill();
  ctx.fillStyle="#fff";ctx.font="bold 12px Arial";ctx.textAlign="center";
  ctx.fillText(sentido<0?"<":">",x,y+4);
}

function dibujarRadar(){
  const size=canvas.clientWidth;if(!size)return;
  const cx=size/2,cy=size/2,R=size*0.40;
  ctx.clearRect(0,0,size,size);
  ctx.fillStyle="#fff";ctx.fillRect(0,0,size,size);

  const fA=-Math.PI/2,rA=Math.PI/2,rgA=0,lA=Math.PI;
  const GRIS="#dddddd",APAGADO="#f4f4f4",ROJO="#e76b6b";

  const fR=datos.front>=0?R*Math.min(datos.front,MAX_DIST)/MAX_DIST:R;
  sector(cx,cy,fR,fA,0.48,datos.front>=0?ROJO:GRIS);

  if(datos.full){
    const rR=datos.rear>=0?R*Math.min(datos.rear,MAX_DIST)/MAX_DIST:R;
    sector(cx,cy,rR,rA,0.48,datos.rear>=0?ROJO:GRIS);
    sector(cx,cy,R,lA,0.48,datos.left?ROJO:GRIS);
    sector(cx,cy,R,rgA,0.48,datos.right?ROJO:GRIS);
  }else{
    sector(cx,cy,R,rA,0.48,APAGADO);
    sector(cx,cy,R,lA,0.48,APAGADO);
    sector(cx,cy,R,rgA,0.48,APAGADO);
  }

  ctx.strokeStyle="#bdbdbd";ctx.lineWidth=0.8;
  for(let i=1;i<=5;i++){ctx.beginPath();ctx.arc(cx,cy,R*i/5,0,Math.PI*2);ctx.stroke();}
  ctx.beginPath();
  ctx.moveTo(cx-R,cy);ctx.lineTo(cx+R,cy);
  ctx.moveTo(cx,cy-R);ctx.lineTo(cx,cy+R);ctx.stroke();

  ctx.save();
  ctx.setLineDash([6,4]);ctx.strokeStyle="#dc3030";ctx.lineWidth=1.5;
  ctx.beginPath();ctx.arc(cx,cy,R*datos.stop/MAX_DIST,0,Math.PI*2);ctx.stroke();
  ctx.restore();

  ctx.fillStyle="#555";ctx.font="12px Arial";ctx.textAlign="left";
  for(let i=1;i<=5;i++)ctx.fillText((i*10)+" cm",cx+R*i/5+3,cy-4);

  ctx.fillStyle="#222";ctx.font="13px Arial";ctx.textAlign="center";
  ctx.fillText("DELANTE",cx,cy-R-12);
  ctx.fillText("DETRAS",cx,cy+R+19);
  ctx.textAlign="right";ctx.fillText("Izq",cx-R-8,cy+5);
  ctx.textAlign="left";ctx.fillText("Der",cx+R+8,cy+5);

  flecha(cx,cy,R,datos.turn);

  ctx.fillStyle="#111";ctx.fillRect(cx-10,cy-10,20,20);
  ctx.fillStyle="#fff";
  ctx.beginPath();ctx.moveTo(cx,cy-8);ctx.lineTo(cx-5,cy);ctx.lineTo(cx+5,cy);ctx.fill();
}

/* ---------- ACTUALIZACION ---------- */
function actualizarInterfaz(d){
  datos=d;
  document.getElementById("front").textContent=d.front<0?"> 50 cm":d.front.toFixed(1)+" cm";

  const rear=document.getElementById("rear");
  const left=document.getElementById("left");
  const right=document.getElementById("right");

  if(d.full){
    rear.textContent=d.rear<0?"> 50 cm":d.rear.toFixed(1)+" cm";
    left.textContent=d.left?"OBSTACULO":"LIBRE";
    right.textContent=d.right?"OBSTACULO":"LIBRE";
    left.className="value "+(d.left?"danger":"ok");
    right.className="value "+(d.right?"danger":"ok");
    document.getElementById("leftVoltage").textContent=d.leftV+" mV";
    document.getElementById("rightVoltage").textContent=d.rightV+" mV";
  }else{
    rear.textContent="apagado";
    left.textContent="apagado";right.textContent="apagado";
    left.className="value off";right.className="value off";
    document.getElementById("leftVoltage").textContent="-- mV";
    document.getElementById("rightVoltage").textContent="-- mV";
  }

  document.getElementById("cl").textContent=d.cl;
  document.getElementById("cr").textContent=d.cr;
  document.getElementById("pl").textContent=d.pl;
  document.getElementById("pr").textContent=d.pr;
  document.getElementById("err").textContent=d.error.toFixed(1);
  document.getElementById("corr").textContent=d.corr.toFixed(1);
  document.getElementById("real").textContent=d.real.toFixed(0);

  const e=document.getElementById("estado");
  e.textContent=d.state;
  e.className="badge"+(d.state==="ERROR ENCODER"?" err":d.state==="BLOQUEADO"?" warn":"");
  document.getElementById("giro").textContent=
    d.turn<0?" -> girando 90 a la IZQUIERDA":d.turn>0?" -> girando 90 a la DERECHA":"";

  if(!cfgCargada){
    cfgCargada=true;
    document.getElementById("c90i").value=d.c90i;
    document.getElementById("c90d").value=d.c90d;
    document.getElementById("kp").value=d.kp;
    document.getElementById("ki").value=d.ki;
    document.getElementById("kd").value=d.kd;
    document.getElementById("vel").value=d.vrem;
    document.getElementById("velValue").textContent=d.vrem;
    document.getElementById("prot").checked=d.prot;
    setTab(d.mode);
  }
  dibujarRadar();
}

async function consultarDatos(){
  try{
    const r=await fetch("/data");
    if(!r.ok)throw new Error();
    actualizarInterfaz(await r.json());
    document.getElementById("connection").textContent="ESP32 conectado";
  }catch(e){
    document.getElementById("connection").textContent="Sin conexion con el ESP32";
  }
}

/* ---------- CONFIGURACION ---------- */
const th=document.getElementById("threshold");
const st=document.getElementById("stopSlider");
th.addEventListener("input",()=>document.getElementById("thresholdValue").textContent=th.value);
st.addEventListener("input",()=>{document.getElementById("stopValue").textContent=st.value;datos.stop=+st.value;dibujarRadar();});

async function enviar(q,msgOk){
  try{
    const r=await fetch("/config?"+q);
    if(!r.ok)throw new Error();
    document.getElementById("connection").textContent=msgOk;
  }catch(e){
    document.getElementById("connection").textContent="Valor no valido";
  }
}

function guardarConfig(){ enviar("threshold="+th.value+"&stop="+st.value,"Configuracion actualizada"); }
function guardarGiro(){
  enviar("c90i="+document.getElementById("c90i").value+"&c90d="+document.getElementById("c90d").value,"Cuentas de giro guardadas");
}
function guardarPID(){
  enviar("kp="+document.getElementById("kp").value+"&ki="+document.getElementById("ki").value+"&kd="+document.getElementById("kd").value,"PID guardado");
}
function guardarProt(){
  enviar("prot="+(document.getElementById("prot").checked?1:0),"Proteccion actualizada");
}

async function auto(on){ try{await fetch("/auto?on="+on);}catch(e){} }
async function probar(dir){ try{await fetch("/turn?dir="+dir);}catch(e){} }

/* ---------- CONTROL REMOTO ---------- */
const velSlider=document.getElementById("vel");
velSlider.addEventListener("input",()=>document.getElementById("velValue").textContent=velSlider.value);

let cmdActual="S", timerCmd=null;

function enviarCmd(c){
  fetch("/cmd?c="+c+"&v="+velSlider.value).catch(()=>{});
}

function empezar(c){
  if(modo!=="remote"||cmdActual===c)return;
  cmdActual=c;
  marcarBoton(c);
  enviarCmd(c);
  clearInterval(timerCmd);
  timerCmd=setInterval(()=>enviarCmd(cmdActual),120);   // latido
}

function pararLocal(){
  clearInterval(timerCmd);timerCmd=null;
  cmdActual="S";
  marcarBoton("S");
}

function parar(){
  const habiaOrden=(cmdActual!=="S");
  pararLocal();
  enviarCmd("S");
  setTimeout(()=>enviarCmd("S"),150);   // refuerzo por si se pierde un paquete
}

function marcarBoton(c){
  document.querySelectorAll(".pad button[data-c]").forEach(b=>{
    b.classList.toggle("act",b.dataset.c===c);
  });
}

document.querySelectorAll(".pad button[data-c]").forEach(b=>{
  b.addEventListener("pointerdown",e=>{
    e.preventDefault();
    b.setPointerCapture(e.pointerId);
    empezar(b.dataset.c);
  });
  ["pointerup","pointercancel","lostpointercapture"].forEach(ev=>{
    b.addEventListener(ev,()=>{ if(cmdActual===b.dataset.c) parar(); });
  });
});

const teclas={ArrowUp:"F",ArrowDown:"B",ArrowLeft:"L",ArrowRight:"R",
              w:"F",s:"B",a:"L",d:"R",W:"F",S:"B",A:"L",D:"R"};
document.addEventListener("keydown",e=>{
  if(modo!=="remote"||e.repeat||!teclas[e.key])return;
  if(e.target.tagName==="INPUT")return;
  e.preventDefault();
  empezar(teclas[e.key]);
});
document.addEventListener("keyup",e=>{
  if(modo!=="remote"||!teclas[e.key])return;
  if(cmdActual===teclas[e.key]) parar();
});

// Si la pagina pierde el foco, parar
window.addEventListener("blur",()=>{ if(modo==="remote"&&cmdActual!=="S") parar(); });
document.addEventListener("visibilitychange",()=>{ if(document.hidden&&modo==="remote"&&cmdActual!=="S") parar(); });

resizeCanvas();
setInterval(consultarDatos,200);
</script>
</body>
</html>
)rawliteral";

// ---------- RUTAS WEB ----------
void handleRoot() {
  server.send_P(200, "text/html", paginaHTML);
}

void handleData() {
  long l, r;
  leerEncoders(l, r);

  String json = "{";
  json += "\"mode\":\"" + String(modo == MODO_REMOTO ? "remote" : "auto") + "\",";
  json += "\"front\":" + String(distanciaDelante, 1) + ",";
  json += "\"rear\":" + String(distanciaDetras, 1) + ",";
  json += "\"left\":" + String(obstaculoIzquierdo ? "true" : "false") + ",";
  json += "\"right\":" + String(obstaculoDerecho ? "true" : "false") + ",";
  json += "\"leftV\":" + String(voltajeIzquierdo) + ",";
  json += "\"rightV\":" + String(voltajeDerecho) + ",";
  json += "\"threshold\":" + String(umbralSharp) + ",";
  json += "\"stop\":" + String(distanciaParada, 0) + ",";
  json += "\"full\":" + String(sensoresCompletos ? "true" : "false") + ",";
  json += "\"turn\":" + String((modo == MODO_AUTO && (estado == GIRANDO || estado == ASENTANDO)) ? sentidoGiro : 0) + ",";
  json += "\"cl\":" + String(l) + ",";
  json += "\"cr\":" + String(r) + ",";
  json += "\"pl\":" + String(pwmIzquierdo) + ",";
  json += "\"pr\":" + String(pwmDerecho) + ",";
  json += "\"error\":" + String(errorAnterior, 2) + ",";
  json += "\"corr\":" + String(correccion, 2) + ",";
  json += "\"kp\":" + String(Kp, 3) + ",";
  json += "\"ki\":" + String(Ki, 3) + ",";
  json += "\"kd\":" + String(Kd, 3) + ",";
  json += "\"c90i\":" + String(cuentas90Izq) + ",";
  json += "\"c90d\":" + String(cuentas90Der) + ",";
  json += "\"real\":" + String(cuentasGiroReal, 0) + ",";
  json += "\"vrem\":" + String(velRemoto) + ",";
  json += "\"prot\":" + String(proteccionFrontal ? "true" : "false") + ",";
  json += "\"blocked\":" + String(bloqueado ? "true" : "false") + ",";
  json += "\"state\":\"" + String(nombreEstado()) + "\"";
  json += "}";
  server.send(200, "application/json", json);
}

void handleConfig() {
  bool ok = false;
  bool guardar = false;

  if (server.hasArg("threshold")) {
    int v = server.arg("threshold").toInt();
    if (v >= 500 && v <= 3000) { umbralSharp = v; ok = true; }
  }
  if (server.hasArg("stop")) {
    float s = server.arg("stop").toFloat();
    if (s >= 10 && s <= 45) { distanciaParada = s; ok = true; }
  }
  if (server.hasArg("c90i")) {
    long v = server.arg("c90i").toInt();
    if (v >= 50 && v <= 5000) { cuentas90Izq = v; ok = true; guardar = true; }
  }
  if (server.hasArg("c90d")) {
    long v = server.arg("c90d").toInt();
    if (v >= 50 && v <= 5000) { cuentas90Der = v; ok = true; guardar = true; }
  }
  if (server.hasArg("kp") && server.hasArg("ki") && server.hasArg("kd")) {
    float p = server.arg("kp").toFloat();
    float i = server.arg("ki").toFloat();
    float d = server.arg("kd").toFloat();
    if (isfinite(p) && isfinite(i) && isfinite(d) &&
        p >= 0 && p <= 20 && i >= 0 && i <= 100 && d >= 0 && d <= 5) {
      Kp = p; Ki = i; Kd = d;
      integral = 0;
      errorAnterior = 0;
      ok = true; guardar = true;
    }
  }
  if (server.hasArg("prot")) {
    proteccionFrontal = (server.arg("prot") == "1");
    ok = true; guardar = true;
  }

  if (guardar) guardarParametros();
  server.send(ok ? 200 : 400, "text/plain", ok ? "OK" : "Valor no valido");
}

void handleMode() {
  String m = server.hasArg("m") ? server.arg("m") : "";
  if (m == "remote")    cambiarModo(MODO_REMOTO);
  else if (m == "auto") cambiarModo(MODO_AUTO);
  else { server.send(400, "text/plain", "Modo no valido"); return; }
  server.send(200, "text/plain", "OK");
}

void handleAuto() {
  if (modo != MODO_AUTO) { server.send(409, "text/plain", "Modo remoto activo"); return; }
  if (server.hasArg("on") && server.arg("on") == "1") iniciarAutonomo();
  else detenerAutonomo();
  server.send(200, "text/plain", "OK");
}

void handleTurn() {
  if (modo != MODO_AUTO) { server.send(409, "text/plain", "Modo remoto activo"); return; }
  int dir = server.hasArg("dir") ? server.arg("dir").toInt() : 0;
  if (dir == -1 || dir == 1) iniciarGiroPrueba(dir);
  server.send(200, "text/plain", "OK");
}

void handleCmd() {
  if (modo != MODO_REMOTO) {
    detener();
    server.send(409, "text/plain", "Modo autonomo activo");
    return;
  }

  if (server.hasArg("v")) {
    int v = server.arg("v").toInt();
    if (v >= 90 && v <= 255 && v != velRemoto) {
      velRemoto = v;
      // Se guarda solo al cambiar; la escritura en flash es poco frecuente
      preferencias.putInt("vrem", velRemoto);
    }
  }

  char c = 'S';
  if (server.hasArg("c") && server.arg("c").length() > 0) c = server.arg("c")[0];

  if (strchr("FBLRIGHJ", c) != NULL) comandoRemoto(c);
  else comandoRemoto('S');

  server.send(200, "text/plain", "OK");
}

// ---------- SETUP / LOOP ----------
void setup() {
  Serial.begin(115200);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  ledcSetup(CANAL_A, frecuencia, resolucion);
  ledcSetup(CANAL_B, frecuencia, resolucion);
  ledcAttachPin(ENA, CANAL_A);
  ledcAttachPin(ENB, CANAL_B);
  detener();

  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrR, CHANGE);

  cargarParametros();

  analogReadResolution(12);
  analogSetPinAttenuation(SHARP_IZQUIERDO, ADC_11db);
  analogSetPinAttenuation(SHARP_DERECHO, ADC_11db);

  pinMode(TRIG_DELANTE, OUTPUT); pinMode(ECHO_DELANTE, INPUT);
  pinMode(TRIG_DETRAS, OUTPUT);  pinMode(ECHO_DETRAS, INPUT);
  digitalWrite(TRIG_DELANTE, LOW);
  digitalWrite(TRIG_DETRAS, LOW);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password);
  Serial.print("IP: ");
  Serial.println(WiFi.softAPIP());
  Serial.printf("PID: Kp=%.2f Ki=%.3f Kd=%.2f\n", Kp, Ki, Kd);

  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/config", handleConfig);
  server.on("/mode", handleMode);
  server.on("/auto", handleAuto);
  server.on("/turn", handleTurn);
  server.on("/cmd", handleCmd);
  server.begin();

  resetControl();
}

void loop() {
  server.handleClient();

  if (modo == MODO_REMOTO) {
    actualizarRemoto();
  } else if (autonomo) {
    actualizarAutonomo();
  } else {
    static unsigned long ultima = 0;
    if (millis() - ultima >= 100) {
      ultima = millis();
      leerTodos();
    }
  }
}
/*
 * ==================================================================
 * SUMO DONNA FORTI - Premio Lidera 2027
 * ==================================================================
 *  Hardware:
 *    - Arduino Mega 2560
 *    - Driver L298N + 4 motores DC
 *    - 1 sensor laser VL53L0X
 *    - 2 barras de 5 sensores TCRT5000: una adelante y una atras
 *
 *  Secuencia del combate (maquina de estados):
 *    ESPERA     -> 3 s quieto al encender
 *    RETROCEDER -> marcha atras hasta que la barra trasera ve blanco
 *    REGRESAR   -> avanza el mismo tiempo que retrocedio (vuelve al
 *                  punto de partida). Desde aqui el laser ya esta activo
 *    BUSCAR     -> gira de derecha a izquierda buscando al rival
 *                  a menos de 50 cm
 *    ATACAR     -> un poco atras para tomar impulso y despues adelante
 *                  a maxima potencia mientras lo vea
 *    ESCAPAR    -> si la barra delantera ve blanco: FRENA en seco,
 *                  retrocede y gira hacia el centro
 *    FIN        -> a los 2 minutos se detiene por completo
 *
 *  Proteccion del borde:
 *    - Barra delantera ve blanco -> freno activo, retrocede y gira.
 *      Esto evita que se salga de la pista empujando al rival.
 *    - Barra trasera ve blanco   -> sale hacia adelante.
 *
 * ==================================================================
 */

#include <Wire.h>
#include <VL53L0X.h>

// ==================================================================
// 1. CONFIGURACION (todo lo que se ajusta en pruebas esta aqui)
// ==================================================================

#define DEBUG 1   // 1 = mensajes en el Monitor Serie, 0 = sin mensajes (mas rapido)

// ---- Pines del driver L298N ----
const int PIN_ENA = 10;   // velocidad lado izquierdo (PWM)
const int PIN_IN1 = 30;
const int PIN_IN2 = 31;
const int PIN_ENB = 11;   // velocidad lado derecho (PWM)
const int PIN_IN3 = 32;
const int PIN_IN4 = 33;

// ---- Barras de linea (OUT1 a OUT5). Delantera: OUT1 = lado izquierdo ----
const int SENSORES_POR_BARRA = 5;
const int PINES_BARRA_DELANTERA[SENSORES_POR_BARRA] = { A0, A1, A2, A3, A4 };
const int PINES_BARRA_TRASERA[SENSORES_POR_BARRA]   = { A8, A9, A10, A11, A12 };
const int MUESTRAS_CALIBRACION = 20;

// ---- Laser (SDA = 20, SCL = 21) ----
const int PIN_XSHUT = 7;
const int DIST_ATAQUE_MM     = 500;   // rango de deteccion: 50 cm
const int DIST_MIN_VALIDA_MM = 20;    // lecturas menores son errores del sensor
const int DIST_MAX_VALIDA_MM = 2000;  // lecturas mayores = "no hay nada"
const int DIST_SIN_RIVAL     = 9999;  // valor interno para "no ve nada"
const int FALLAS_PARA_REINICIAR = 3;  // lecturas fallidas seguidas antes de reiniciarlo
const unsigned long T_REINTENTO_LASER = 2000;

// ---- Velocidades (0 a 255) ----
const int VEL_MAXIMA    = 255;   // ataque y escape
const int VEL_RETROCESO = 180;   // retroceso inicial y regreso (misma velocidad)
const int VEL_GIRO      = 150;   // giros de busqueda (lento para no "saltarse" al rival)

// ---- Tiempos (ms) ----
const unsigned long T_ESPERA_INICIO   = 3000;    // espera al encender
const unsigned long T_DURACION_TOTAL  = 120000;  // 2 minutos desde que se enciende
const unsigned long T_MAX_REGRESO     = 3000;    // limite del avance de regreso
const unsigned long T_SALIDA_BORDE    = 400;     // avance al ver blanco atras
const unsigned long T_GIRO_BUSQUEDA   = 500;     // primer giro; los siguientes duran el doble
const int           GIROS_ANTES_DE_REPOSICIONAR = 6;  // sin ver al rival -> repetir la secuencia
const unsigned long T_ATAQUE_ATRAS    = 200;     // retroceso corto para tomar impulso
const unsigned long T_GRACIA_RIVAL    = 300;     // sigue empujando este tiempo aunque lo pierda
const unsigned long T_FRENO           = 80;      // freno activo al ver blanco adelante
const unsigned long T_ESCAPE_ATRAS    = 300;     // escape del borde delantero: retroceso
const unsigned long T_ESCAPE_GIRO     = 300;     // escape del borde delantero: giro

// ==================================================================
// 2. TIPOS DE DATOS
// ==================================================================

enum Estado     { ESPERA, RETROCEDER, REGRESAR, BUSCAR, ATACAR, ESCAPAR, FIN };
enum FaseAtaque { ATAQUE_ATRAS, ATAQUE_EMPUJE };
enum FaseEscape { ESCAPE_FRENO, ESCAPE_ATRAS, ESCAPE_GIRO };
enum Lado       { IZQUIERDA, DERECHA };

// Una barra de 5 sensores de linea
struct BarraLinea {
  const char* nombre;
  int pines[SENSORES_POR_BARRA];
  int valorBlanco[SENSORES_POR_BARRA];   // HIGH o LOW, sale de la calibracion
  bool veBlanco[SENSORES_POR_BARRA];
};

// ==================================================================
// 3. VARIABLES GLOBALES
// ==================================================================

BarraLinea barraDelantera;
BarraLinea barraTrasera;

VL53L0X laser;
bool laserFunciona = false;          // el sensor responde
bool laserHabilitado = false;        // se ignora hasta encontrar la linea
int distanciaRival = DIST_SIN_RIVAL;
int fallasLaser = 0;
unsigned long ultimoReintentoLaser = 0;
unsigned long ultimaVezVisto = 0;    // ultimo momento en que el laser vio al rival

Estado estado = ESPERA;
unsigned long inicioEstado = 0;

unsigned long duracionRegreso = 0;   // cuanto tiempo avanza en REGRESAR

FaseAtaque faseAtaque = ATAQUE_ATRAS;
FaseEscape faseEscape = ESCAPE_ATRAS;
Lado ladoEscape = IZQUIERDA;
unsigned long inicioFase = 0;

Lado ladoGiro = DERECHA;             // hacia donde gira la busqueda ahora
unsigned long inicioGiro = 0;
unsigned long duracionGiro = 0;
int girosHechos = 0;

// ==================================================================
// 4. MENSAJES DE DEPURACION
// ==================================================================

void logMsg(const char* texto, const char* detalle) {
#if DEBUG
  Serial.print(texto);
  Serial.println(detalle);
#endif
}

// ==================================================================
// 5. MOTORES
// ==================================================================

// Controla un lado del robot. vel > 0 adelante, vel < 0 atras.
void controlarLado(int pinEn, int pinA, int pinB, int vel) {
  vel = constrain(vel, -255, 255);
  digitalWrite(pinA, vel >= 0 ? HIGH : LOW);
  digitalWrite(pinB, vel >= 0 ? LOW : HIGH);
  analogWrite(pinEn, abs(vel));
}

void mover(int velIzq, int velDer) {
  controlarLado(PIN_ENA, PIN_IN1, PIN_IN2, velIzq);
  controlarLado(PIN_ENB, PIN_IN3, PIN_IN4, velDer);
}

void detener() {
  mover(0, 0);
}

// Freno activo: las dos entradas de cada motor en HIGH ponen el motor
// en corto a traves del L298N y lo detienen mucho mas rapido que
// solo cortar la corriente (que lo deja seguir rodando).
void frenar() {
  digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, HIGH);
  digitalWrite(PIN_IN3, HIGH); digitalWrite(PIN_IN4, HIGH);
  analogWrite(PIN_ENA, 255);
  analogWrite(PIN_ENB, 255);
}

// Giro sobre su propio eje hacia el lado indicado
void girarHacia(Lado lado, int vel) {
  if (lado == DERECHA) mover(vel, -vel);
  else                 mover(-vel, vel);
}

// ==================================================================
// 6. BARRAS DE LINEA (borde del dohyo)
// ==================================================================

void configurarBarra(BarraLinea &b, const char* nombre, const int pines[]) {
  b.nombre = nombre;
  for (int i = 0; i < SENSORES_POR_BARRA; i++) {
    b.pines[i] = pines[i];
    b.veBlanco[i] = false;
    pinMode(pines[i], INPUT);
  }
}

// Calibracion: el robot esta sobre negro, asi que el valor que mas se
// repite en cada sensor es "negro" y el contrario es "blanco".
void calibrarBarra(BarraLinea &b) {
  logMsg("Calibrando ", b.nombre);
  for (int i = 0; i < SENSORES_POR_BARRA; i++) {
    int lecturasAltas = 0;
    for (int m = 0; m < MUESTRAS_CALIBRACION; m++) {
      if (digitalRead(b.pines[i]) == HIGH) lecturasAltas++;
      delay(5);
    }
    int valorNegro = (lecturasAltas > MUESTRAS_CALIBRACION / 2) ? HIGH : LOW;
    b.valorBlanco[i] = (valorNegro == HIGH) ? LOW : HIGH;
  }
}

// Lee los 5 sensores y avisa en el Monitor Serie cuando uno ve blanco
void actualizarBarra(BarraLinea &b) {
  for (int i = 0; i < SENSORES_POR_BARRA; i++) {
    bool blanco = (digitalRead(b.pines[i]) == b.valorBlanco[i]);
#if DEBUG
    if (blanco && !b.veBlanco[i]) {
      Serial.print("BLANCO en ");
      Serial.print(b.nombre);
      Serial.print(" OUT");
      Serial.println(i + 1);
    }
#endif
    b.veBlanco[i] = blanco;
  }
}

// true si algun sensor de la barra ve blanco
bool barraVeBlanco(const BarraLinea &b) {
  for (int i = 0; i < SENSORES_POR_BARRA; i++) {
    if (b.veBlanco[i]) return true;
  }
  return false;
}

// Barra delantera: OUT1-OUT2 = lado izquierdo, OUT4-OUT5 = lado derecho
bool bordeAdelanteIzq() { return barraDelantera.veBlanco[0] || barraDelantera.veBlanco[1]; }
bool bordeAdelanteDer() { return barraDelantera.veBlanco[3] || barraDelantera.veBlanco[4]; }

// ==================================================================
// 7. SENSOR LASER (VL53L0X)
// ==================================================================

// Reinicia el laser con XSHUT y lo configura. false si no responde.
bool iniciarLaser() {
  pinMode(PIN_XSHUT, OUTPUT);
  digitalWrite(PIN_XSHUT, LOW);         // apagar
  delay(10);
  pinMode(PIN_XSHUT, INPUT);            // el modulo sube XSHUT solo -> enciende
  delay(10);

  laser = VL53L0X();                    // direccion normal 0x29
  laser.setTimeout(60);
  if (!laser.init()) {
    Wire.clearWireTimeoutFlag();
    return false;
  }
  laser.setMeasurementTimingBudget(20000);   // lecturas rapidas (~20 ms)
  laser.startContinuous();
  fallasLaser = 0;
  return true;
}

// Actualiza distanciaRival. Si falla varias veces seguidas se marca
// como caido y se reintenta mas tarde.
void leerLaser() {
  if (!laserFunciona) {
    distanciaRival = DIST_SIN_RIVAL;
    return;
  }

  int lectura = laser.readRangeContinuousMillimeters();

  bool errorBus = Wire.getWireTimeoutFlag();   // ruido de motores en el I2C
  if (errorBus) Wire.clearWireTimeoutFlag();
  bool sinRespuesta = laser.timeoutOccurred();
  bool lecturaImposible = (lectura < DIST_MIN_VALIDA_MM);

  if (sinRespuesta || errorBus || lecturaImposible) {
    distanciaRival = DIST_SIN_RIVAL;
    fallasLaser++;
    if (fallasLaser >= FALLAS_PARA_REINICIAR) {
      laserFunciona = false;
#if DEBUG
      Serial.print("Laser: FALLA (");
      if (sinRespuesta)  Serial.print("no responde");
      else if (errorBus) Serial.print("bus I2C trabado");
      else {             Serial.print("lectura imposible: ");
                         Serial.print(lectura);
                         Serial.print(" mm"); }
      Serial.println("), se reintentara");
#endif
    }
    return;
  }

  fallasLaser = 0;
  distanciaRival = (lectura > DIST_MAX_VALIDA_MM) ? DIST_SIN_RIVAL : lectura;
}

// Cada T_REINTENTO_LASER ms intenta recuperar el laser si esta caido
void reintentarLaser() {
  if (laserFunciona) return;
  if (millis() - ultimoReintentoLaser < T_REINTENTO_LASER) return;
  ultimoReintentoLaser = millis();
  laserFunciona = iniciarLaser();
  if (laserFunciona) logMsg("Laser: reconectado", "");
}

// true si el laser esta activo y ve algo a menos de 50 cm
bool hayRival() {
  return laserHabilitado && distanciaRival < DIST_ATAQUE_MM;
}

// ==================================================================
// 8. LECTURA GENERAL DE SENSORES (una vez por ciclo)
// ==================================================================

void actualizarSensores() {
  // El laser va PRIMERO porque tarda ~20 ms en leer. Asi las barras se
  // leen justo antes de decidir el movimiento y el borde se detecta sin
  // retraso (a maxima velocidad, 20 ms son varios centimetros).
  if (laserHabilitado) {
    leerLaser();
    reintentarLaser();
    if (hayRival()) ultimaVezVisto = millis();
  }

  actualizarBarra(barraDelantera);
  actualizarBarra(barraTrasera);
}

// ==================================================================
// 9. ESTADOS DEL ROBOT
// ==================================================================

void cambiarEstado(Estado nuevo) {
  estado = nuevo;
  inicioEstado = millis();
  switch (nuevo) {
    case ESPERA:     logMsg(">> ESPERA", "");     break;
    case RETROCEDER: logMsg(">> RETROCEDER", ""); break;
    case REGRESAR:   logMsg(">> REGRESAR", "");   break;
    case BUSCAR:     logMsg(">> BUSCAR", "");     break;
    case ATACAR:     logMsg(">> ATACAR", "");     break;
    case ESCAPAR:    logMsg(">> ESCAPAR", "");    break;
    case FIN:        logMsg(">> FIN", "");        break;
  }
}

unsigned long tiempoEnEstado() {
  return millis() - inicioEstado;
}

// ---------- ESPERA: 3 s quieto ----------
void ejecutarEspera() {
  detener();
  if (tiempoEnEstado() >= T_ESPERA_INICIO) {
    cambiarEstado(RETROCEDER);
  }
}

// ---------- RETROCEDER: marcha atras hasta ver blanco atras ----------
void ejecutarRetroceso() {
  // Antes de la primera linea el laser esta apagado: no puede atacar
  if (hayRival()) {
    iniciarAtaque();
    return;
  }
  if (barraVeBlanco(barraTrasera)) {
    unsigned long tiempoRetrocedido = tiempoEnEstado();
    if (!laserHabilitado) {
      laserHabilitado = true;
      logMsg("Linea encontrada -> laser ACTIVADO", "");
    }
    iniciarRegreso(min(tiempoRetrocedido, T_MAX_REGRESO));
    return;
  }
  mover(-VEL_RETROCESO, -VEL_RETROCESO);
}

// ---------- REGRESAR: avanzar lo mismo que retrocedio ----------
void iniciarRegreso(unsigned long duracion) {
  duracionRegreso = duracion;
  cambiarEstado(REGRESAR);
}

void ejecutarRegreso() {
  if (hayRival()) {
    iniciarAtaque();
    return;
  }
  if (tiempoEnEstado() >= duracionRegreso) {
    iniciarBusqueda();
    return;
  }
  mover(VEL_RETROCESO, VEL_RETROCESO);   // misma velocidad = misma distancia
}

// ---------- BUSCAR: gira de derecha a izquierda ----------
void iniciarBusqueda() {
  ladoGiro = DERECHA;
  duracionGiro = T_GIRO_BUSQUEDA;         // el primer giro es corto
  inicioGiro = millis();
  girosHechos = 0;
  cambiarEstado(BUSCAR);
}

void ejecutarBusqueda() {
  if (hayRival()) {
    iniciarAtaque();
    return;
  }

  // Al terminar un giro cambia de lado. Los siguientes duran el doble
  // para barrer de un extremo al otro pasando por el centro.
  if (millis() - inicioGiro >= duracionGiro) {
    ladoGiro = (ladoGiro == DERECHA) ? IZQUIERDA : DERECHA;
    duracionGiro = T_GIRO_BUSQUEDA * 2;
    inicioGiro = millis();
    girosHechos++;
  }

  // Si no aparece en varios giros, repetir: atras hasta la linea y regresar
  if (girosHechos >= GIROS_ANTES_DE_REPOSICIONAR) {
    cambiarEstado(RETROCEDER);
    return;
  }

  girarHacia(ladoGiro, VEL_GIRO);
}

// ---------- ATACAR: atras para tomar impulso, luego adelante a fondo ----------
void iniciarAtaque() {
  faseAtaque = ATAQUE_ATRAS;
  cambiarEstado(ATACAR);
#if DEBUG
  Serial.print("Rival a ");
  Serial.print(distanciaRival / 10);
  Serial.println(" cm");
#endif
}

void ejecutarAtaque() {
  if (faseAtaque == ATAQUE_ATRAS) {
    // Retroceso corto; si la barra trasera ve blanco, se corta y empuja ya
    if (tiempoEnEstado() >= T_ATAQUE_ATRAS || barraVeBlanco(barraTrasera)) {
      faseAtaque = ATAQUE_EMPUJE;
    } else {
      mover(-VEL_MAXIMA, -VEL_MAXIMA);
      return;
    }
  }

  // Empuje a maxima potencia mientras se vea al rival
  if (millis() - ultimaVezVisto > T_GRACIA_RIVAL) {
    iniciarBusqueda();                    // se perdio al rival: volver a buscar
    return;
  }
  mover(VEL_MAXIMA, VEL_MAXIMA);
}

// ---------- ESCAPAR: borde delantero -> atras y girar al centro ----------
void iniciarEscape() {
  // Borde a la izquierda -> girar a la derecha, y al reves.
  // Si es de frente (o los dos lados) gira a la derecha.
  ladoEscape = (bordeAdelanteDer() && !bordeAdelanteIzq()) ? IZQUIERDA : DERECHA;
  faseEscape = ESCAPE_FRENO;
  inicioFase = millis();
  frenar();                               // frenar en seco de inmediato
  cambiarEstado(ESCAPAR);
}

void ejecutarEscape() {
  // 1) Freno activo para cortar el impulso del ataque
  if (faseEscape == ESCAPE_FRENO) {
    if (millis() - inicioFase >= T_FRENO) {
      faseEscape = ESCAPE_ATRAS;
      inicioFase = millis();
    } else {
      frenar();
      return;
    }
  }

  // 2) Retroceder alejandose del borde
  if (faseEscape == ESCAPE_ATRAS) {
    // Corta el retroceso si la barra trasera tambien ve blanco
    if (millis() - inicioFase >= T_ESCAPE_ATRAS || barraVeBlanco(barraTrasera)) {
      faseEscape = ESCAPE_GIRO;
      inicioFase = millis();
    } else {
      mover(-VEL_MAXIMA, -VEL_MAXIMA);
      return;
    }
  }

  // 3) Girar hacia el centro de la pista
  girarHacia(ladoEscape, VEL_MAXIMA);
  if (millis() - inicioFase >= T_ESCAPE_GIRO) {
    iniciarBusqueda();
  }
}

// ---------- PROTECCION DE BORDES (se revisa en cada ciclo) ----------
void revisarBordes() {
  // Mientras retrocede buscando la linea, la barra trasera es la meta
  if (estado == ESPERA || estado == RETROCEDER) return;

  // Borde delantero: escapar (salvo si ya esta frenando o retrocediendo)
  bool yaEscapando = (estado == ESCAPAR && faseEscape != ESCAPE_GIRO);
  if (barraVeBlanco(barraDelantera) && !yaEscapando) {
    iniciarEscape();
    return;
  }

  // Borde trasero mientras busca: salir hacia adelante
  if (estado == BUSCAR && barraVeBlanco(barraTrasera)) {
    iniciarRegreso(T_SALIDA_BORDE);
  }
}

// ==================================================================
// 10. SETUP
// ==================================================================

void setup() {
#if DEBUG
  Serial.begin(9600);
#endif

  // Motores
  pinMode(PIN_ENA, OUTPUT); pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_ENB, OUTPUT); pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  detener();

  // Barras de linea: el robot debe estar sobre NEGRO al encender
  configurarBarra(barraDelantera, "barra delantera", PINES_BARRA_DELANTERA);
  configurarBarra(barraTrasera,   "barra trasera",   PINES_BARRA_TRASERA);
  calibrarBarra(barraDelantera);
  calibrarBarra(barraTrasera);

  // Laser
  Wire.begin();
  Wire.setWireTimeout(3000, true);     // evita que el programa se congele
  laserFunciona = iniciarLaser();
  logMsg("Laser: ", laserFunciona ? "listo" : "NO encontrado");

  cambiarEstado(ESPERA);
}

// ==================================================================
// 11. LOOP PRINCIPAL
// ==================================================================

void loop() {
  // A los 2 minutos el robot se detiene para siempre
  if (estado == FIN) {
    detener();
    return;
  }
  if (millis() >= T_DURACION_TOTAL) {
    detener();
    cambiarEstado(FIN);
    return;
  }

  actualizarSensores();
  revisarBordes();

  switch (estado) {
    case ESPERA:     ejecutarEspera();    break;
    case RETROCEDER: ejecutarRetroceso(); break;
    case REGRESAR:   ejecutarRegreso();   break;
    case BUSCAR:     ejecutarBusqueda();  break;
    case ATACAR:     ejecutarAtaque();    break;
    case ESCAPAR:    ejecutarEscape();    break;
    default:         detener();           break;
  }
}

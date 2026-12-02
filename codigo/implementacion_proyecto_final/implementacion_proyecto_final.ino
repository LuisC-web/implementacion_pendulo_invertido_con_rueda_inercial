// =============================================================================
// RWIP - Realimentación de estados + Estimador Actual + Swing-Up
// Arduino Mega 2560 | puente H BTS7960 | encoder LPD3806 (600 p/r x4 = 2400)
//
//  Encoder (INT4/INT5 = pines 2/3): cada flanco actualiza el contador de pulsos.
//  Timer1 (CTC, cada T): y[k] -> máquina de estados -> estimador -> u[k] -> PWM.
//  Timer3 (CTC, cada T_COM): comandos por Serial + telemetría + avisos, sin bloquear.
//  loop() está vacío: todo va por timers, así el control no compite con el Serial.
//
//  ESTIMACIÓN: el estimador corre en los estados ESTABILIZAR y MANUAL, SIN ventana
//  angular (no hay límite de |theta| para estimar). En PARADO, SWINGUP, CAPTURA y
//  en las fases de medición (F) no se estima: solo se mide y, y la telemetría envía
//  NaN en x1,x2,x3.
//
//  Comandos (texto terminado en '\n'; las respuestas del Arduino empiezan con '#'):
//    G            arrancar swing-up + control (captura automática; si en ESTABILIZAR
//                 |theta| > THETA_REL se apaga: u=0 y aviso, en G y en GC)
//    GS           solo swing-up: al llegar a la ventana de captura u=0 y aviso (est=5)
//    GC           solo control: sostén el péndulo cerca de la vertical antes de
//                 enviarlo
//    S            parar: u = 0
//    B            calibrar con el péndulo quieto colgando abajo   -> theta = +pi
//    A            calibrar con el péndulo sostenido arriba        -> theta = 0
//    M<volt>      lazo abierto a voltaje fijo (M0.8, M-0.8, M0) para identificar/validar
//    K1= K2= K3=  ganancias de realimentación (sin recompilar)
//    UC=<V>       saturación tras K en captura      UK=<V>  impulso inicial (kick)
//    DZ=<V>       zona muerta del motor [V] (0 = sin compensar)
//    F<grados>    fijar ángulo y medir (ej. F200): lleva el péndulo a ese ángulo y sostenlo
//                 (+-FIJAR_TOL durante ESTABLE_MUESTRAS*T) -> '#EVENTO fijado'; al soltarlo
//                 (cambio >= SUELTA_TOL) graba MAX_GRAB muestras con u=0 (est=8)
//                 -> '#EVENTO fin captura'
//    I            invertir el sentido del encoder (software)
//  B, A e I solo se aceptan con el sistema parado.
//
//  ÁNGULOS: el Arduino trabaja y envía SIEMPRE en radianes (y, x1, x2, x3); la
//  conversión a grados se hace en MATLAB. Solo el comando F recibe grados.
//
//  Telemetría (CSV): k,est,y,u,x1,x2,x3      (x1,x2,x3 = NaN si no se está estimando)
//    est: 0 parado | 1 manual | 3 swing-up | 4 estabilizar | 5 captura (fin de GS)
//         6 fijando | 7 fijado, esperando soltar | 8 grabando
//    Se envía una línea cada IMPRIMIR_CADA * T (por defecto 10*T).
//    u es el voltaje pedido por el controlador (antes de la compensación de zona muerta).
//  Avisos del Arduino: '#EVENTO captura' / 'fuera de rango' / 'fijado' / 'inicio captura'
//                      / 'fin captura' / 'sobrevelocidad' (solo si USAR_X3_MAX = 1)
// =============================================================================
#include <Arduino.h>

// ---------------- Opciones de compilación ----------------
#define USAR_X3_MAX 0                         // 1 = parar si |x3| > X3_MAX (protección de la rueda)

// ---------------- Pines ----------------
const int RPWM = 8, LPWM = 9;                 // BTS7960 (R_EN y L_EN conectados a 5V)
const int encoderA = 2, encoderB = 3;         // LPD3806 (INT4 = PE4, INT5 = PE5 en la Mega)

// ---------------- Tiempo (debe coincidir con MATLAB) ----------------
const float    T     = 0.08f;                                   // Periodo de muestreo [s]
const uint16_t OCR_T = (uint16_t)(T * 250000.0f + 0.5f) - 1;   // Timer1, prescaler 64 (16 MHz/64 = 250 kHz)

// Comunicación Serial (comandos + telemetría + avisos): Timer3, cada T_COM. loop() queda vacío.
// Nunca bloquea: si el buffer TX no tiene espacio, espera al siguiente tick.
const float    T_COM   = 10*T;                                        // [s]
const uint16_t OCR_COM = (uint16_t)(T_COM * 250000.0f + 0.5f) - 1;     // Timer3, prescaler 64
const uint8_t  TX_LIBRE_TELEM = 56;                                    // bytes libres en TX para enviar una línea de telemetría
const uint8_t  TX_LIBRE_MSG   = 40;                                    // bytes libres para avisos y respuestas a comandos

// ---------------- Controlador y estimador actual (exportados de MATLAB) -------
// u = -K*x_est
// x_est[k] = Ae*x_est[k-1] + Be*u[k-1] + L*y[k]   con Ae=(I-L*C)*G, Be=(I-L*C)*H
// IMPORTANTE: K, Ae, Be y Lest deben calcularse en MATLAB con el mismo Ts = T.
float K[3] = {-38.752157, -3.800991, -0.054991543};

const float Ae[3][3] = {{-1.1324275e-14, -9.2981178e-16, -4.3368087e-18},
                        {-14.090737, -0.42196786, 0.0022763734},
                        {-943.24639, -78.219536, 0.42196786}};
const float Be[3]   = {7.8062556e-17, -0.04188005, 10.634466};
const float Lest[3] = {1, 15.798458, 705.04225};

// ---------------- Saturaciones y parámetros de swing-up -----------------------
const float V_FUENTE  = 12.0;     // Alimentación del puente H [V]
const float U_LIM_SW  = 10.0;     // Saturación en swing-up y modo manual [V]
float       U_LIM_CAP = 8;      // Saturación de u = -K*x_est en ESTABILIZAR [V]
                                  // (revisar: con Ra ~ 0.18 ohm, 8 V puede pedir más corriente que la fuente)

const float C_SW    = 10.0;       // Pendiente del perfil de velocidad [rad/s por rad]
const float V0_SW   = 2.5;        // Velocidad objetivo en el tope [rad/s]
const float VMAX_SW = 20.0;       // Tope del perfil de velocidad [rad/s]
const float DV_SW   = 3.0;        // Banda de saturación del relé [rad/s]
float       U_KICK  = 1.0;        // Impulso inicial desde reposo abajo [V]

// Captura y liberación (ya no hay ventana de estimación)
const float THETA_CAP  = 15.0 * DEG_TO_RAD;   // Ventana angular de captura [rad]
const float DTHETA_CAP = 3.5;                 // Velocidad máxima de captura [rad/s]
const float THETA_REL  = 30.0 * DEG_TO_RAD;   // SEGURIDAD: en ESTABILIZAR, |theta| > THETA_REL -> PARADO (u=0) [rad]

// ---------------- Zona muerta del motor ----------------
float       V_DZ  = 0.50f;        // Voltaje mínimo que mueve el motor [V] (ajustable con DZ=)
const float U_EPS = 0.03f;        // |u| menor que esto -> salida 0 (evita vibración por cuantización) [V]

// ---------------- Protección opcional de la rueda ----------------
#if USAR_X3_MAX
const float X3_MAX = 100.0;       // Límite de |x3| en las unidades de x3 (AJUSTAR a tu rueda)
#endif

// ---------------- Fijar ángulo y medir (comando F) ----------------
const float    FIJAR_TOL        = 2.0 * DEG_TO_RAD;                 // tolerancia para dar el ángulo por fijado [rad]
const float    SUELTA_TOL       = 0.8 * DEG_TO_RAD;                 // cambio que dispara la grabación [rad]
const uint8_t  ESTABLE_MUESTRAS = (uint8_t)(0.6f / T + 0.5f);       // muestras estables = 0.6 s
const uint16_t MAX_GRAB         = (uint16_t)(120.0f / T + 0.5f);    // muestras de captura = 120 s

// ---------------- Encoder ----------------
const int16_t PULSOS_VUELTA   = 2400;
const int16_t PULSOS_PI       = 1200;                       // +180 deg (colgando abajo)
const float   RAD_POR_PULSO   = TWO_PI / 2400.0;
const float   RAD_S_POR_PULSO = RAD_POR_PULSO / T;          // velocidad = pulsos/T
volatile int16_t pulsos = PULSOS_PI;                        // posición en (-1200, 1200]
volatile int8_t  dirSign = 1;                               // 1 normal, -1 invertido por software (comando I)

// ---------------- Estado del controlador ----------------
enum : uint8_t { PARADO = 0, MANUAL = 1, SWINGUP = 3, ESTABILIZAR = 4, CAPTURA = 5,
                 FIJANDO = 6, SUELTA = 7, GRABANDO = 8 };
enum : uint8_t { MODO_AMBOS = 0, MODO_SWING = 1, MODO_CTRL = 2 };
volatile uint8_t estado   = PARADO;      // arranca parado: se activa con G / GS / GC
volatile uint8_t modo     = MODO_AMBOS;
volatile char    aviso    = 0;           // evento para la ISR de comunicación: C captura, R fuera de rango, J fijado, I/F captura, V sobrevelocidad
volatile float   u_manual = 0.0;

// Variables de la ISR de Timer1 (x guarda x_est[k-1] antes de actualizar y x_est[k] después)
float   x[3]    = {0.0, 0.0, 0.0};
float   u_prev  = 0.0;                   // u[k-1] pedido por el controlador (saturado, sin zona muerta)
int16_t p_prev  = PULSOS_PI;
bool    estimadorListo = false;

// Fijar ángulo y medir (comando F)
float    objetivo      = 0.0;    // ángulo a fijar [rad], envuelto a (-pi, pi]
float    y_fijo        = 0.0;    // ángulo en el que se sostuvo [rad]
uint8_t  cuentaEstable = 0;      // muestras consecutivas dentro de la tolerancia
uint16_t muestrasGrab  = 0;      // muestras grabadas

static inline float difAng(float a, float b) {   // a - b envuelto a (-pi, pi]
  float d = a - b;
  if (d > PI)        d -= TWO_PI;
  else if (d <= -PI) d += TWO_PI;
  return d;
}

// ---------------- Telemetría ----------------
const uint8_t IMPRIMIR_CADA = 10;                // una línea cada IMPRIMIR_CADA * T (el control tiene prioridad)
struct Telem { uint32_t k; uint8_t est; bool ok; float y, u, x1, x2, x3; };   // ok = hay estimación
Telem telem;
volatile bool nuevaMuestra = false;
uint32_t kMuestra    = 0;
uint8_t  contMuestras = 0;

// =========================================================================
// Encoder: solo cuenta pulsos (rápido). Lectura directa de puerto: A=PE4, B=PE5
// =========================================================================
static inline void contar(int8_t d) {
  int16_t p = pulsos + d * dirSign;
  if (p > PULSOS_PI)        p -= PULSOS_VUELTA;
  else if (p <= -PULSOS_PI) p += PULSOS_VUELTA;
  pulsos = p;
}
void flancoA() { uint8_t v = PINE; contar((((v >> 4) ^ (v >> 5)) & 1) ? -1 : +1); }  // A==B -> +1
void flancoB() { uint8_t v = PINE; contar((((v >> 4) ^ (v >> 5)) & 1) ? +1 : -1); }  // A!=B -> +1

// =========================================================================
// Estimador, leyes de control y salida al puente H
// =========================================================================
void reiniciarEstimador(float y, float dy) {
  x[0] = y;  x[1] = dy;  x[2] = 0.0;
  estimadorListo = false;
}

void actualizarEstimador(float y, float dy) {
  if (!estimadorListo) {                         // primer ciclo al empezar a estimar
    reiniciarEstimador(y, dy);
    estimadorListo = true;
    return;
  }
  float xn[3];
  for (uint8_t i = 0; i < 3; i++)
    xn[i] = Ae[i][0] * x[0] + Ae[i][1] * x[1] + Ae[i][2] * x[2]
          + Be[i] * u_prev + Lest[i] * y;
  for (uint8_t i = 0; i < 3; i++) x[i] = xn[i];
}

float leyEstabilizar() {
  float u = -(K[0] * x[0] + K[1] * x[1] + K[2] * x[2]);
  return constrain(u, -U_LIM_CAP, U_LIM_CAP);
}

// Relé suavizado sobre un perfil de velocidad. |u| <= U_LIM_SW por construcción.
float leySwingUp(float y, float dy) {
  if (fabs(dy) < 0.3 && fabs(y) > 150.0 * DEG_TO_RAD)       // impulso desde reposo abajo
    return (y >= 0.0) ? U_KICK : -U_KICK;

  float vref = min(V0_SW + C_SW * fabs(y), VMAX_SW);
  float sat  = constrain((vref - fabs(dy)) / DV_SW, -1.0, 1.0);
  float sgn  = (dy > 0.0) ? 1.0 : ((dy < 0.0) ? -1.0 : 0.0);
  return -U_LIM_SW * sgn * sat;
}

// ZOH sobre el BTS7960 con compensación de zona muerta:
//   |u| <= U_EPS        -> salida 0
//   U_EPS < |u| <= Vf    -> |v| = V_DZ + |u| * (1 - V_DZ/Vf)   (mapea (0,Vf] a (V_DZ,Vf])
// Siempre se apaga primero el lado opuesto, para no dejar ambos pines activos al invertir.
void aplicarVoltaje(float u) {
  const float a = fabs(u);
  int pwm = 0;
  if (a > U_EPS) {
    float v = V_DZ + a * (1.0f - V_DZ / V_FUENTE);
    pwm = constrain((int)((v / V_FUENTE) * 255.0f + 0.5f), 0, 255);
  }
  if (u > 0.0f) { analogWrite(LPWM, 0);   analogWrite(RPWM, pwm); }
  else          { analogWrite(RPWM, 0);   analogWrite(LPWM, pwm); }
}

// =========================================================================
// ISR TIMER1: cada T
// =========================================================================
ISR(TIMER1_COMPA_vect) {
  sei();                                        // el encoder sigue contando durante esta ISR

  // 1. y[k] instantánea (lectura atómica) y velocidad por diferencia de pulsos
  noInterrupts();
  const int16_t p = pulsos;
  interrupts();

  int16_t dp = p - p_prev;
  if (dp > PULSOS_PI)        dp -= PULSOS_VUELTA;
  else if (dp <= -PULSOS_PI) dp += PULSOS_VUELTA;
  p_prev = p;

  const float y  = p  * RAD_POR_PULSO;
  const float dy = dp * RAD_S_POR_PULSO;

  // 2. Transiciones según el modo de prueba
  if (estado == SWINGUP) {
    if (fabs(y) <= THETA_CAP && fabs(dy) <= DTHETA_CAP && y * dy < 0.0) {
      if (modo == MODO_AMBOS) estado = ESTABILIZAR;
      else { estado = CAPTURA; aviso = 'C'; }          // MODO_SWING: termina aquí
    }
  } else if (estado == ESTABILIZAR) {
    if (fabs(y) > THETA_REL) {                          // el péndulo se cayó: apagar siempre (seguridad)
      estado = PARADO;  aviso = 'R';
    }
  } else if (estado == FIJANDO) {                      // esperar ángulo estable (FIJAR_TOL durante 0.6 s)
    if (fabs(difAng(y, objetivo)) <= FIJAR_TOL) {
      if (++cuentaEstable >= ESTABLE_MUESTRAS) {
        y_fijo = y;  estado = SUELTA;  aviso = 'J';
      }
    } else cuentaEstable = 0;
  } else if (estado == SUELTA) {                       // grabar al empezar a caer
    if (fabs(difAng(y, y_fijo)) >= SUELTA_TOL) {
      muestrasGrab = 0;  estado = GRABANDO;  aviso = 'I';
    }
  } else if (estado == GRABANDO) {                     // MAX_GRAB muestras con u = 0
    if (++muestrasGrab >= MAX_GRAB) { estado = PARADO; aviso = 'F'; }
  }

  const uint8_t est = estado;                          // estado ya definitivo para este ciclo

  // 3. Estimador + ley de control (ESTABILIZAR, o MANUAL para validar el estimador en lazo abierto)
  float u = 0.0;
  bool  estimando = false;
  switch (est) {
    case ESTABILIZAR:
      actualizarEstimador(y, dy);
      estimando = true;
      u = leyEstabilizar();
#if USAR_X3_MAX
      if (fabs(x[2]) > X3_MAX) {                        // rueda demasiado rápida: parar
        estado = PARADO;  aviso = 'V';  u = 0.0;
      }
#endif
      break;
    case SWINGUP:
      reiniciarEstimador(y, dy);                // sin estimación: solo se usa y, dy
      u = leySwingUp(y, dy);
      break;
    case MANUAL:
      actualizarEstimador(y, dy);
      estimando = true;
      u = u_manual;
      break;
    default:                                    // PARADO, CAPTURA, FIJANDO, SUELTA, GRABANDO: u = 0, sin estimar
      reiniciarEstimador(y, dy);
      break;
  }

  // 4. Salida
  aplicarVoltaje(u);

  // 5. Datos para telemetría
  if (++contMuestras >= IMPRIMIR_CADA) {
    contMuestras = 0;
    telem.k = kMuestra;  telem.est = est;  telem.ok = estimando;
    telem.y = y;         telem.u   = u;
    telem.x1 = x[0];     telem.x2  = x[1];  telem.x3 = x[2];
    nuevaMuestra = true;
  }
  kMuestra++;
  u_prev = u;
}

// =========================================================================
// Comandos (se ejecutan en la ISR de Timer3; las variables compartidas se tocan con interrupciones bloqueadas)
// =========================================================================
void arrancar(uint8_t m) {
  noInterrupts();
  modo   = m;
  p_prev = pulsos;
  u_prev = 0.0;
  reiniciarEstimador(0.0, 0.0);
  kMuestra = 0;  contMuestras = 0;
  estado = (m == MODO_CTRL) ? ESTABILIZAR : SWINGUP;
  interrupts();
}

void fijarYMedir(float grados) {                // F<grados>: fijar el ángulo y medir (u = 0)
  noInterrupts();
  objetivo = difAng(grados * DEG_TO_RAD, 0.0);
  p_prev   = pulsos;
  u_prev   = 0.0;
  reiniciarEstimador(0.0, 0.0);
  kMuestra = 0;  contMuestras = 0;
  cuentaEstable = 0;  muestrasGrab = 0;
  estado = FIJANDO;
  interrupts();
}

void parar() {
  noInterrupts();
  estado = PARADO;
  analogWrite(RPWM, 0);  analogWrite(LPWM, 0);   // sin esperar al siguiente T
  interrupts();
}

void modoManual(float volt) {
  noInterrupts();
  u_manual = constrain(volt, -U_LIM_SW, U_LIM_SW);
  p_prev   = pulsos;
  u_prev   = 0.0;
  reiniciarEstimador(0.0, 0.0);
  estado   = MANUAL;
  interrupts();
}

void fijarPosicion(int16_t p) {                 // calibración de la referencia del encoder
  if (estado != PARADO) { Serial.println(F("#ERR primero S (parar)")); return; }
  noInterrupts();
  pulsos = p;  p_prev = p;
  interrupts();
  Serial.println(F("#OK"));
}

void asignarParametro(float &destino, const char* txt) {
  float v = atof(txt);
  noInterrupts();
  destino = v;
  interrupts();
  Serial.println(F("#OK"));
}

void asignarZonaMuerta(const char* txt) {      // DZ=<V>: se limita a [0, V_FUENTE)
  float v = constrain(atof(txt), 0.0f, V_FUENTE - 0.5f);
  noInterrupts();
  V_DZ = v;
  interrupts();
  Serial.println(F("#OK"));
}

void ejecutarComando(const char* s) {
  switch (s[0]) {
    case 'G': arrancar(s[1] == 'S' ? MODO_SWING : (s[1] == 'C' ? MODO_CTRL : MODO_AMBOS));
              Serial.println(F("#OK G")); break;
    case 'S': parar();                   Serial.println(F("#OK S")); break;
    case 'B': fijarPosicion(PULSOS_PI);  break;
    case 'A': fijarPosicion(0);          break;
    case 'M': modoManual(atof(s + 1));   Serial.println(F("#OK M")); break;
    case 'F': fijarYMedir(s[1] ? atof(s + 1) : 200.0);
              Serial.println(F("#OK F")); break;
    case 'I': if (estado != PARADO) { Serial.println(F("#ERR primero S (parar)")); break; }
              dirSign = -dirSign;        Serial.println(F("#OK I")); break;
    default:
      if      (!strncmp(s, "K1=", 3)) asignarParametro(K[0],      s + 3);
      else if (!strncmp(s, "K2=", 3)) asignarParametro(K[1],      s + 3);
      else if (!strncmp(s, "K3=", 3)) asignarParametro(K[2],      s + 3);
      else if (!strncmp(s, "UC=", 3)) asignarParametro(U_LIM_CAP, s + 3);
      else if (!strncmp(s, "UK=", 3)) asignarParametro(U_KICK,    s + 3);
      else if (!strncmp(s, "DZ=", 3)) asignarZonaMuerta(s + 3);
      else Serial.println(F("#ERR comando"));
  }
}

void leerComandos() {                           // no bloqueante; ejecuta como máximo UN comando por llamada
  static char    buf[20];
  static uint8_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (n) { buf[n] = 0; n = 0; ejecutarComando(buf); return; }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = (c >= 'a' && c <= 'z') ? c - 32 : c;   // a mayúsculas
    }
  }
}

// =========================================================================
// Telemetría: x1,x2,x3 = NaN cuando no se está estimando
// =========================================================================
void enviarTelemetria() {
  if (!nuevaMuestra) return;
  if (Serial.availableForWrite() < TX_LIBRE_TELEM) return;   // reintenta en el siguiente tick
  Telem t;
  noInterrupts();
  t = telem;
  nuevaMuestra = false;
  interrupts();

  Serial.print(t.k);     Serial.print(',');
  Serial.print(t.est);   Serial.print(',');
  Serial.print(t.y, 3);  Serial.print(',');
  Serial.print(t.u, 3);  Serial.print(',');
  if (t.ok) {
    Serial.print(t.x1, 3); Serial.print(',');
    Serial.print(t.x2, 3); Serial.print(',');
    Serial.println(t.x3, 2);
  } else {
    Serial.println(F("NaN,NaN,NaN"));              // MATLAB (sscanf %f) lo lee como NaN
  }
}

// =========================================================================
void setup() {
  Serial.begin(115200);

  pinMode(RPWM, OUTPUT);  pinMode(LPWM, OUTPUT);
  analogWrite(RPWM, 0);   analogWrite(LPWM, 0);

  // Opcional: PWM más rápido (por defecto 490 Hz en los pines 8 y 9). Cambiar AMBOS timers:
  // pin 8 -> Timer4: TCCR4B = (TCCR4B & 0xF8) | 0x02;   pin 9 -> Timer2: TCCR2B = (TCCR2B & 0xF8) | 0x02;
  // (los prescaler de Timer2 y Timer4 no son idénticos: verificar la frecuencia resultante y revalidar el modelo)

  pinMode(encoderA, INPUT_PULLUP);
  pinMode(encoderB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encoderA), flancoA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoderB), flancoB, CHANGE);

  noInterrupts();                               // Timer1: CTC, prescaler 64, periodo T
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS11) | (1 << CS10);
  OCR1A  = OCR_T;
  TCNT1  = 0;
  TIMSK1 = (1 << OCIE1A);

  TCCR3A = 0;                                   // Timer3: CTC, prescaler 64, periodo T_COM
  TCCR3B = (1 << WGM32) | (1 << CS31) | (1 << CS30);
  OCR3A  = OCR_COM;
  TCNT3  = 0;
  TIMSK3 = (1 << OCIE3A);
  interrupts();

  Serial.print("T,");
  Serial.println(T, 6);
}

void enviarAviso() {
  if (!aviso) return;
  if (Serial.availableForWrite() < TX_LIBRE_MSG) return;     // reintenta en el siguiente tick
  char a;
  noInterrupts();  a = aviso;  aviso = 0;  interrupts();
  switch (a) {
    case 'C': Serial.println(F("#EVENTO captura"));                    break;
    case 'R': Serial.println(F("#EVENTO fuera de rango"));             break;
    case 'J': Serial.println(F("#EVENTO fijado: suelta el pendulo"));  break;
    case 'I': Serial.println(F("#EVENTO inicio captura"));             break;
    case 'F': Serial.println(F("#EVENTO fin captura"));                break;
    case 'V': Serial.println(F("#EVENTO sobrevelocidad"));             break;
  }
}

// =========================================================================
// ISR TIMER3: comunicación cada T_COM (la ISR de control, Timer1, tiene prioridad de vector
// y puede interrumpir a esta). Nunca bloquea: cada función comprueba el espacio libre en TX.
// =========================================================================
ISR(TIMER3_COMPA_vect) {
  static bool ocupado = false;
  if (ocupado) return;                          // evita reentrada si un tick tardara más de T_COM
  ocupado = true;
  sei();                                        // permite que Timer1 (control) y el encoder interrumpan

  enviarTelemetria();
  enviarAviso();
  if (Serial.availableForWrite() >= TX_LIBRE_MSG) leerComandos();

  ocupado = false;
}

// loop() vacío a propósito: todo corre por timers (Timer1 = control, Timer3 = comunicación).
void loop() {}
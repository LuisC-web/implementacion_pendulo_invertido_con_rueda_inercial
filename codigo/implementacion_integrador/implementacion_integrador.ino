// =============================================================================
// RWIP - Control Polos + Integrador (r=0) + Estimador Actual + Recuperación
// Arduino Mega 2560 | BTS7960 (pines 8, 9) | Encoder LPD3806 2400 p/v (pines 2, 3)
//
// Arquitectura de interrupciones (loop() vacío):
//   - INT4 / INT5 : conteo exclusivo de pulsos de posición del encoder (C = [1 0 0]).
//   - Timer1      : lazo de control puro cada T (prioridad máxima).
//   - Timer3      : telemetría, avisos y comandos Serial cada T_TELEM (desfasado T/2).
//
// Comandos (texto terminado en '\n'; respuestas del Arduino empiezan con '#'):
//    G / GS / GC  swing-up + control / solo swing-up / solo control
//    S            parar (u = 0)
//    B / A        calibrar abajo (theta=+pi) / arriba (theta=0); solo parado
//    M<volt>      lazo abierto a voltaje fijo (sin compensar zona muerta)
//    F<grados>    fijar ángulo y medir (u = 0), graba al soltar
//    I            invertir sentido del encoder; solo parado
//    K1= K2= K3= KI= UC= US= UK= KE= KV= EO= WR= UR= AR= DZ=   ganancias y parámetros
//
// Telemetría CSV: k,est,y,u,x1,x2,x3,v   (rad, rad/s; NaN si no se estima)
//    est: 0 parado | 1 manual | 2 recuperacion | 3 swing-up | 4 estabilizar
//         5 captura | 6 fijando | 7 fijado | 8 grabando
// =============================================================================
#include <Arduino.h>

// ---------------- Opciones de compilación ----------------
#define USAR_X3_MAX 0                                             // 1 = parar si |x3| > X3_MAX (protección de la rueda)

// =============================================================================
// 1. PINES Y TEMPORIZADORES INDEPENDIENTES (CONTROL vs TELEMETRÍA)
// =============================================================================
const uint8_t RPWM     = 8;                                       // PWM giro horario del BTS7960 (Timer4)
const uint8_t LPWM     = 9;                                       // PWM giro antihorario del BTS7960 (Timer2)
const uint8_t encoderA = 2;                                       // INT4 (PE4), canal A del encoder
const uint8_t encoderB = 3;                                       // INT5 (PE5), canal B del encoder

const float    T       = 0.06f;                                   // Período de muestreo del controlador en Timer1 [s]
const float    T_TELEM = T;                                       // Período de Timer3 (telemetría/comandos) [s]
const uint8_t  DIV_CONTROL = 10;                                  // En control se envía una línea cada DIV_CONTROL*T_TELEM
const uint16_t OCR_T1  = (uint16_t)(T * 250000.0f + 0.5f) - 1;        // Timer1: prescaler 64 (250 kHz, 4 us/tick)
const uint16_t OCR_T3  = (uint16_t)(T_TELEM * 250000.0f + 0.5f) - 1;  // Timer3: prescaler 64

const uint8_t TX_LIBRE_TELEM = 60;                                // Bytes libres en TX para enviar una línea CSV (no bloquear)
const uint8_t TX_LIBRE_MSG   = 40;                                // Bytes libres para avisos y respuestas a comandos

// =============================================================================
// 2. GANANCIAS DEL CONTROLADOR, INTEGRADOR, ESTIMADOR Y PARÁMETROS FÍSICOS
// =============================================================================
const float ALPHA_LEAK = 0.9600;
float K[3]       = {-41.212358, -4.4677525, -0.022301285};
float Ki_int     = 0.12584108;

const float Ae[3][3]   = {{0.28343109, 0.015782251, 1.3713004e-05},
                          {-4.275654, 0.65136753, 0.0014128798},
                          {-381.72916, -21.149451, 0.92155156}};
const float Be[3]      = {-0.00086992984, -0.089630709, 4.9766366};
const float Lest[3]    = {0.74433765, 7.1720058, 341.11091};

// Parámetros físicos medidos de tu planta
const float K_GRAV     = 0.320198f;                               // m*g*l [N*m]
const float IT_M       = 0.00537336f;                             // Inercia total péndulo [kg*m^2]
const float IR_M       = 0.000160803f;                            // Inercia rueda [kg*m^2]
const float BM_M       = 0.000142447f;                            // Fricción viscosa motor [N*m*s/rad]
const float KI_M       = 0.00184178f;                             // Constante de torque [N*m/A]
const float KE_M       = 0.00184178f;                             // Constante FEM [V*s/rad]
const float RA_M       = 0.18f;                                   // Resistencia armadura [ohm]
const float I_MAX_M    = 10.0f;                                   // Límite de corriente [A]
const float WP         = 7.71945f;                                // sqrt(K_GRAV / IT_M) [rad/s]

// =============================================================================
// 3. COMPENSACIÓN DE ZONA MUERTA Y LÍMITES DEL ACTUADOR / SWING-UP
// =============================================================================
const float V_FUENTE       = 12.0f;                               // Alimentación del puente H [V]
float       U_LIM_SW       = 6.5f;                                // Voltaje máximo en swing-up [V] (US=)
const float U_LIM_MAN      = 10.0f;                               // Voltaje máximo en modo manual [V]
float       U_LIM_CAP      = 8.0f;                                // Saturación de u_ef en estabilización [V]
float       U_KICK         = 3.2f;                                // Pulso inicial desde reposo [V] (UK=)
const uint8_t N_KICK       = 4;                                   // Duración del pulso inicial (4*T = 0.24 s)
const float DU_SW_MAX      = 2.2f;                                // Rampa máxima por ciclo en swing-up [V/ciclo]
const float DU_PUMP_MAX    = 6.5f;                                // Rampa máx. por ciclo SOLO en bombeo del swing-up [V/ciclo]
const float ERR_BANGBANG   = 0.65f;                               // Si (EREF - En) > este valor, bombeo a tope (bang-bang)
const float DTH_MIN_BANG   = 0.25f;                               // Velocidad mínima [rad/s] para definir el sentido del bombeo

// Parámetros del swing-up por energía (ajustables por Serial)
float       EREF_SW        = 1.98f;                               // Energía objetivo para llegar suave a +-30° (EO=)
float       KE_SW          = 1.55f;                               // Ganancia de bombeo [V/(rad/s)] (KE=)
float       KV_SW          = 0.012f;                              // Amortiguamiento rueda solo en zona baja (KV=)
const float SW_CAPT_DTH    = 260.0f * DEG_TO_RAD;                 // Velocidad máxima del brazo para capturar [rad/s]

// Parámetros de recuperación por caída libre al salir de +-50°
float       W_REC          = 5.5f;                                // Reservado para compatibilidad Serial (WR=)
float       U_REC_MAX      = 6.0f;                                // Reservado para compatibilidad Serial (UR=)
float       ANG_FIN_REC    = 105.0f * DEG_TO_RAD;                 // Ángulo de subida donde empieza a acelerar [rad] (AR=)

// Detección de reposo abajo para repetir empujón inicial
const float   EN_QUIETO    = 0.05f;
const float   DTH_QUIETO   = 0.15f;
const uint8_t N_QUIETO     = 6;

const uint16_t N_REC_MAX   = (uint16_t)(3.5f / T + 0.5f);         // Tiempo máx. en recuperación antes de swing-up normal
const uint16_t SW_N_MAX    = (uint16_t)(45.0f / T + 0.5f);
const float    LIM_GIRO    = 720.0f * DEG_TO_RAD;

float       V_ZM           = 0.0f;                                // Zona muerta a compensar [V] (ajustable con DZ=)
const float U_MIN_ZM       = 0.0f;                                // Banda lineal alrededor de 0 V [V]

const float THETA_REL      = 50.0f * DEG_TO_RAD;                  // SEGURIDAD: en ESTABILIZAR, |theta| > 50° -> recuperación (captura sigue en 30°)
const float THETA_CAP      = 30.0f * DEG_TO_RAD;                  // Ventana angular de captura swing-up -> control

#if USAR_X3_MAX
const float X3_MAX = 100.0f;
#endif

const float    FIJAR_TOL        = 2.0f * DEG_TO_RAD;
const float    SUELTA_TOL       = 0.8f * DEG_TO_RAD;
const uint8_t  ESTABLE_MUESTRAS = (uint8_t)(0.6f / T + 0.5f);
const uint16_t MAX_GRAB         = (uint16_t)(120.0f / T + 0.5f);

// =============================================================================
// 4. VARIABLES DE ENCODER, CONTROL (TIMER1) Y TELEMETRÍA (TIMER3)
// =============================================================================
const int16_t PULSOS_VUELTA = 2400;
const int16_t PULSOS_PI     = 1200;
const float   RAD_POR_PULSO = TWO_PI / 2400.0f;

volatile int16_t pulsos  = PULSOS_PI;
volatile int8_t  dirSign = 1;

enum EstadoSistema : uint8_t {
  PARADO = 0, MANUAL = 1, RECUPERACION = 2, SWINGUP = 3, ESTABILIZAR = 4,
  CAPTURA = 5, FIJANDO = 6, SUELTA = 7, GRABANDO = 8
};
enum ModoOperacion : uint8_t { MODO_AMBOS = 0, MODO_SWING = 1, MODO_CTRL = 2 };

volatile uint8_t estado   = PARADO;
volatile uint8_t modo     = MODO_AMBOS;
volatile char    aviso    = 0;
volatile float   u_manual = 0.0f;

// Variables internas de la ISR de control (Timer1)
float    x[3]           = {0.0f, 0.0f, 0.0f};                     // Estados estimados [theta, dtheta, wr]
float    v_k            = 0.0f;                                   // Integrador v[k]
float    v_k_1          = 0.0f;                                   // Integrador v[k-1]
float    u_ef_prev      = 0.0f;                                   // u_ef[k-1] aplicado a la planta lineal [V]
float    y_prev         = PI;                                     // y[k-1] [rad]

// Variables de Swing-Up por energía y recuperación
float    dth_f          = 0.0f;                                   // dtheta compensado en fase [rad/s]
float    wi_est         = 0.0f;                                   // Velocidad inercial de la rueda (dtheta + wr) [rad/s]
float    th_unw         = PI;                                     // Ángulo acumulado sin envoltura [rad]
float    th_ref         = PI;                                     // Posición colgando de referencia del intento [rad]
uint8_t  kick_n         = 0;
uint8_t  quieto         = 0;
int8_t   kick_sgn       = 1;
uint16_t sw_k           = 0;
uint16_t fr_k           = 0;

float    objetivo       = 0.0f;
float    y_fijo         = 0.0f;
uint8_t  cuentaEstable  = 0;
uint16_t muestrasGrab   = 0;
uint32_t kMuestra       = 0;
bool     estimadorListo = false;

// Datos publicados por Timer1 para Timer3
volatile uint32_t pub_k   = 0;
volatile float    pub_y   = PI;
volatile float    pub_u   = 0.0f;
volatile float    pub_x1  = 0.0f;
volatile float    pub_x2  = 0.0f;
volatile float    pub_x3  = 0.0f;
volatile float    pub_v   = 0.0f;
volatile bool     pub_ok  = false;
volatile bool     enTelem = false;

// =============================================================================
// 5. ENCODER Y FUNCIONES DE CONTROL (TIMER1)
// =============================================================================
float diferenciaAngular(float a, float b) {                       // a - b envuelto a (-pi, pi]
  float d = a - b;
  if (d > PI)        d -= TWO_PI;
  else if (d <= -PI) d += TWO_PI;
  return d;
}

float colgandoCercano(float th_u) {                               // Múltiplo impar de PI más cercano
  return PI * (2.0f * roundf((th_u / PI - 1.0f) / 2.0f) + 1.0f);
}

float energiaNormalizada(float th, float dth) {                   // 0 colgando quieto, 2 arriba quieto
  float w = dth / WP;
  return 1.0f + cosf(th) + 0.5f * w * w;
}

static inline void actualizarPulsos(int8_t delta) {
  int16_t p = pulsos + delta * dirSign;
  if (p > PULSOS_PI)        p -= PULSOS_VUELTA;
  else if (p <= -PULSOS_PI) p += PULSOS_VUELTA;
  pulsos = p;
}

void flancoA() { uint8_t p = PINE; actualizarPulsos((((p >> 4) ^ (p >> 5)) & 1) ? -1 : +1); }
void flancoB() { uint8_t p = PINE; actualizarPulsos((((p >> 4) ^ (p >> 5)) & 1) ? +1 : -1); }

void reiniciarEstimador(float y_inicial, float dy_inicial = 0.0f, float wr_inicial = 0.0f) {
  x[0] = y_inicial; x[1] = dy_inicial; x[2] = wr_inicial;
  v_k  = 0.0f;      v_k_1 = 0.0f;
  estimadorListo = false;
}

void actualizarEstimador(float y_medida) {
  if (!estimadorListo) { reiniciarEstimador(y_medida); estimadorListo = true; return; }
  const float x0 = x[0], x1 = x[1], x2 = x[2];
  x[0] = Ae[0][0]*x0 + Ae[0][1]*x1 + Ae[0][2]*x2 + Be[0]*u_ef_prev + Lest[0]*y_medida;
  x[1] = Ae[1][0]*x0 + Ae[1][1]*x1 + Ae[1][2]*x2 + Be[1]*u_ef_prev + Lest[1]*y_medida;
  x[2] = Ae[2][0]*x0 + Ae[2][1]*x1 + Ae[2][2]*x2 + Be[2]*u_ef_prev + Lest[2]*y_medida;
}

float calcularControlLineal(float y_medida) {
  v_k = v_k_1 - y_medida;                                         // e[k] = 0 - y[k]
  float u_sin_sat  = -(K[0]*x[0] + K[1]*x[1] + K[2]*x[2]) + (Ki_int * v_k);
  float u_efectivo = constrain(u_sin_sat, -U_LIM_CAP, U_LIM_CAP);
  if (u_efectivo != u_sin_sat) v_k = v_k_1;                       // Anti-windup
  v_k_1 = v_k;
  return u_efectivo;
}

float compensarZonaMuerta(float u_efectivo) {
  float u_comp;
  if      (u_efectivo >  U_MIN_ZM) u_comp = u_efectivo + V_ZM;
  else if (u_efectivo < -U_MIN_ZM) u_comp = u_efectivo - V_ZM;
  else                             u_comp = (U_MIN_ZM > 0.0f) ? u_efectivo * (1.0f + V_ZM / U_MIN_ZM) : 0.0f;
  return constrain(u_comp, -V_FUENTE, V_FUENTE);
}

void aplicarVoltajePWM(float u_pwm) {
  int pwm = constrain((int)((fabs(u_pwm) / V_FUENTE) * 255.0f + 0.5f), 0, 255);
  if      (u_pwm > 0.0f) { analogWrite(LPWM, 0);   analogWrite(RPWM, pwm); }
  else if (u_pwm < 0.0f) { analogWrite(RPWM, 0);   analogWrite(LPWM, pwm); }
  else                   { analogWrite(RPWM, 0);   analogWrite(LPWM, 0);   }
}

// =============================================================================
// 6. ISR TIMER1: EXCLUSIVA PARA CÁLCULO DE CONTROL Y ACTUACIÓN (CADA T)
// =============================================================================
ISR(TIMER1_COMPA_vect) {
  sei();

  noInterrupts();
  const int16_t p_actual = pulsos;
  interrupts();

  const float y  = p_actual * RAD_POR_PULSO;                      // y[k] [rad]
  const float dy = diferenciaAngular(y, y_prev);
  th_unw += dy;

  // Velocidad angular con compensación de medio período usando tu modelo físico
  float wr_prev_est = wi_est - dth_f;
  float ia_prev     = constrain((u_ef_prev - KE_M * wr_prev_est) / RA_M, -I_MAX_M, I_MAX_M);
  float ddth        = (K_GRAV * sinf(y) - KI_M * ia_prev) / IT_M;
  dth_f             = dy / T + 0.5f * T * ddth;

  bool recien = false;

  // ---- Transiciones de máquina de estados ----
  if (estado == SWINGUP || estado == RECUPERACION) {
    // Actualiza velocidad inercial de la rueda: Ir * dwi/dt = Ki*ia - Bm*wr
    float wr_s = wi_est - dth_f;
    float ia   = constrain((u_ef_prev - KE_M * wr_s) / RA_M, -I_MAX_M, I_MAX_M);
    wi_est    += T * (KI_M * ia - BM_M * wr_s) / IR_M;
    wr_s       = wi_est - dth_f;
    sw_k++;

    if (fabs(y) <= THETA_CAP && fabs(dth_f) < SW_CAPT_DTH) {
      if (modo == MODO_AMBOS) {
        reiniciarEstimador(y, dth_f, wr_s);
        estimadorListo = true;
        recien = true;
        estado = ESTABILIZAR;
      } else {
        estado = CAPTURA; aviso = 'C';
      }
    } else if (fabs(th_unw - th_ref) > LIM_GIRO || sw_k > SW_N_MAX) {
      estado = PARADO; aviso = 'R';
    }
  } else if (estado == ESTABILIZAR) {
    if (fabs(y) > THETA_REL) {
      if (modo == MODO_AMBOS) {
        // Sale de +-THETA_REL: pasa a RECUPERACION (caída libre con u=0 hasta el otro lado)
        estado = RECUPERACION; fr_k = 0; sw_k = 0; quieto = 0; kick_n = 0;
        wi_est = x[2] + dth_f;
        th_ref = colgandoCercano(th_unw);
        aviso  = 'B';
      } else {
        estado = PARADO; aviso = 'R';
      }
    }
  } else if (estado == FIJANDO) {
    if (fabs(diferenciaAngular(y, objetivo)) <= FIJAR_TOL) {
      if (++cuentaEstable >= ESTABLE_MUESTRAS) { y_fijo = y; estado = SUELTA; aviso = 'J'; }
    } else cuentaEstable = 0;
  } else if (estado == SUELTA) {
    if (fabs(diferenciaAngular(y, y_fijo)) >= SUELTA_TOL) { muestrasGrab = 0; estado = GRABANDO; aviso = 'I'; }
  } else if (estado == GRABANDO) {
    if (++muestrasGrab >= MAX_GRAB) { estado = PARADO; aviso = 'F'; }
  }

  // ---- Cálculo de acción de control u_ef ----
  float u_ef      = 0.0f;
  float u_pwm     = 0.0f;
  bool  estimando = false;

  const uint8_t est = estado;
  if (est == ESTABILIZAR) {
    if (!recien) actualizarEstimador(y);                          // En la muestra de captura conserva [y, dth_f, wr_s]
    estimando = true;
    u_ef      = calcularControlLineal(y);
    u_pwm     = compensarZonaMuerta(u_ef);
#if USAR_X3_MAX
    if (fabs(x[2]) > X3_MAX) { estado = PARADO; aviso = 'V'; u_ef = 0.0f; u_pwm = 0.0f; }
#endif
  } else if (est == SWINGUP) {
    float En = energiaNormalizada(y, dth_f);
    if (kick_n > 0) {
      u_ef = kick_sgn * U_KICK;
      kick_n--;
      quieto = 0;
    } else {
      // Amortigua rueda solo en la mitad inferior (|y| > 90°); arriba deja todo el torque para coronar/frenar
      float damp_w = (fabs(y) > HALF_PI) ? (KV_SW * wi_est) : 0.0f;
      float err_E  = En - EREF_SW;
      if (err_E < -ERR_BANGBANG && fabs(dth_f) > DTH_MIN_BANG) {
        u_ef = (dth_f > 0.0f) ? -U_LIM_SW : U_LIM_SW;             // Lejos de la energía objetivo: bombeo a tope
      } else {
        u_ef = KE_SW * err_E * dth_f - damp_w;                    // Cerca: acelera si falta, frena si sobra
      }
      if (En < EN_QUIETO && fabs(dth_f) < DTH_QUIETO) {
        if (++quieto >= N_QUIETO) {
          quieto = 0; kick_sgn = -kick_sgn; kick_n = N_KICK;
        }
      } else {
        quieto = 0;
      }
    }
    u_ef  = constrain(u_ef, -U_LIM_SW, U_LIM_SW);
    u_ef  = constrain(u_ef, u_ef_prev - DU_PUMP_MAX, u_ef_prev + DU_PUMP_MAX);
    u_pwm = (u_ef != 0.0f) ? compensarZonaMuerta(u_ef) : 0.0f;
    reiniciarEstimador(y, dth_f, wi_est - dth_f);
  } else if (est == RECUPERACION) {
    fr_k++;
    bool subiendo_otro_lado = (fabs(y) < ANG_FIN_REC) && (y * dth_f < 0.0f);
    bool se_detuvo_abajo    = (fr_k > 6) && (fabs(dth_f) < DTH_QUIETO);
    if (subiendo_otro_lado || se_detuvo_abajo || fr_k > N_REC_MAX) {
      // Ya cruzó abajo y empieza a subir (< ANG_FIN_REC): entrega a swing-up suave
      estado = SWINGUP; quieto = 0; kick_n = 0;
      th_ref = colgandoCercano(th_unw);
      float damp_w = (fabs(y) > HALF_PI) ? (KV_SW * wi_est) : 0.0f;
      float En = energiaNormalizada(y, dth_f);
      u_ef = KE_SW * (En - EREF_SW) * dth_f - damp_w;
      u_ef = constrain(u_ef, -U_LIM_SW, U_LIM_SW);
      u_ef = constrain(u_ef, u_ef_prev - DU_SW_MAX, u_ef_prev + DU_SW_MAX);
    } else {
      // Caída libre y paso por abajo: u = 0 inmediato para aprovechar todo el impulso gravitacional
      u_ef = 0.0f;
    }
    u_pwm = (u_ef != 0.0f) ? compensarZonaMuerta(u_ef) : 0.0f;
    reiniciarEstimador(y, dth_f, wi_est - dth_f);
  } else if (est == MANUAL) {
    actualizarEstimador(y);
    estimando = true;
    v_k = 0.0f; v_k_1 = 0.0f;
    u_ef = u_manual; u_pwm = u_manual;
  } else {
    dth_f  = 0.0f;
    wi_est = 0.0f;
    reiniciarEstimador(y);
  }

  noInterrupts();
  if (estado == PARADO) u_pwm = 0.0f;
  aplicarVoltajePWM(u_pwm);
  interrupts();

  pub_k  = kMuestra++;
  pub_y  = y;
  pub_u  = u_pwm;
  pub_x1 = x[0];
  pub_x2 = x[1];
  pub_x3 = x[2];
  pub_v  = v_k;
  pub_ok = estimando;

  u_ef_prev = u_ef;
  y_prev    = y;
}

// =============================================================================
// 7. ISR TIMER3: EXCLUSIVA PARA TELEMETRÍA, AVISOS Y COMANDOS (NO BLOQUEA)
// =============================================================================
void detenerSistema() {
  noInterrupts();
  estado = PARADO; v_k = 0.0f; v_k_1 = 0.0f;
  dth_f = 0.0f; wi_est = 0.0f; kick_n = 0; u_ef_prev = 0.0f;
  aplicarVoltajePWM(0.0f);
  interrupts();
}

void iniciarModo(uint8_t nuevoEstado, uint8_t nuevoModo, float gradosObjetivo) {
  noInterrupts();
  modo = nuevoModo; objetivo = diferenciaAngular(gradosObjetivo * DEG_TO_RAD, 0.0f);
  u_ef_prev = 0.0f; y_prev = pulsos * RAD_POR_PULSO;
  th_unw = y_prev; th_ref = colgandoCercano(th_unw);
  dth_f = 0.0f; wi_est = 0.0f;
  sw_k = 0; fr_k = 0; quieto = 0;
  kick_n = (nuevoEstado == SWINGUP) ? N_KICK : 0;
  kick_sgn = 1;
  reiniciarEstimador(y_prev);
  kMuestra = 0; cuentaEstable = 0; muestrasGrab = 0;
  estado = nuevoEstado;
  interrupts();
}

void asignarParametro(float &dst, const char* txt) {
  float val = atof(txt);
  noInterrupts(); dst = val; interrupts();
  Serial.println(F("#OK"));
}

void procesarComando(const char* cmd) {
  switch (cmd[0]) {
    case 'G':
      iniciarModo(cmd[1] == 'C' ? ESTABILIZAR : SWINGUP,
                  cmd[1] == 'S' ? MODO_SWING  : (cmd[1] == 'C' ? MODO_CTRL : MODO_AMBOS), 0.0f);
      Serial.println(F("#OK G")); break;
    case 'S':
      detenerSistema(); Serial.println(F("#OK S")); break;
    case 'B': case 'A':
      if (estado != PARADO) { Serial.println(F("#ERR primero S")); break; }
      noInterrupts(); pulsos = (cmd[0] == 'B') ? PULSOS_PI : 0; y_prev = pulsos * RAD_POR_PULSO; interrupts();
      Serial.println(F("#OK")); break;
    case 'M':
      noInterrupts();
      u_manual = constrain(atof(cmd + 1), -U_LIM_MAN, U_LIM_MAN);
      u_ef_prev = 0.0f; y_prev = pulsos * RAD_POR_PULSO; reiniciarEstimador(y_prev);
      estado = MANUAL;
      interrupts();
      Serial.println(F("#OK M")); break;
    case 'F':
      iniciarModo(FIJANDO, MODO_AMBOS, cmd[1] ? atof(cmd + 1) : 200.0f);
      Serial.println(F("#OK F")); break;
    case 'I':
      if (estado != PARADO) { Serial.println(F("#ERR primero S")); break; }
      noInterrupts(); dirSign = -dirSign; interrupts();
      Serial.println(F("#OK I")); break;
    default:
      if      (!strncmp(cmd, "K1=", 3)) asignarParametro(K[0],      cmd + 3);
      else if (!strncmp(cmd, "K2=", 3)) asignarParametro(K[1],      cmd + 3);
      else if (!strncmp(cmd, "K3=", 3)) asignarParametro(K[2],      cmd + 3);
      else if (!strncmp(cmd, "KI=", 3)) asignarParametro(Ki_int,    cmd + 3);
      else if (!strncmp(cmd, "UC=", 3)) asignarParametro(U_LIM_CAP, cmd + 3);
      else if (!strncmp(cmd, "US=", 3)) asignarParametro(U_LIM_SW,  cmd + 3);
      else if (!strncmp(cmd, "UK=", 3)) asignarParametro(U_KICK,    cmd + 3);
      else if (!strncmp(cmd, "KE=", 3)) asignarParametro(KE_SW,     cmd + 3);
      else if (!strncmp(cmd, "KV=", 3)) asignarParametro(KV_SW,     cmd + 3);
      else if (!strncmp(cmd, "EO=", 3)) asignarParametro(EREF_SW,   cmd + 3);
      else if (!strncmp(cmd, "WR=", 3)) asignarParametro(W_REC,     cmd + 3);
      else if (!strncmp(cmd, "UR=", 3)) asignarParametro(U_REC_MAX, cmd + 3);
      else if (!strncmp(cmd, "AR=", 3)) {
        float val = constrain(atof(cmd + 3), 35.0f, 160.0f) * DEG_TO_RAD;
        noInterrupts(); ANG_FIN_REC = val; interrupts();
        Serial.println(F("#OK"));
      }
      else if (!strncmp(cmd, "DZ=", 3)) {
        float val = constrain(atof(cmd + 3), 0.0f, V_FUENTE * 0.5f);
        noInterrupts(); V_ZM = val; interrupts();
        Serial.println(F("#OK"));
      }
      else Serial.println(F("#ERR comando"));
  }
}

ISR(TIMER3_COMPA_vect) {
  if (enTelem) return;
  enTelem = true;
  sei();

  static char    buffer[20];
  static uint8_t indice = 0;
  if (Serial.availableForWrite() >= TX_LIBRE_MSG) {
    bool ejecutado = false;
    while (!ejecutado && Serial.available()) {
      char c = Serial.read();
      if (c == '\n' || c == '\r') {
        if (indice > 0) { buffer[indice] = '\0'; indice = 0; procesarComando(buffer); ejecutado = true; }
      } else if (indice < sizeof(buffer) - 1) {
        buffer[indice++] = (c >= 'a' && c <= 'z') ? (c - 32) : c;
      }
    }
  }

  if (aviso && Serial.availableForWrite() >= TX_LIBRE_MSG) {
    noInterrupts(); char cod = aviso; aviso = 0; interrupts();
    switch (cod) {
      case 'C': Serial.println(F("#EVENTO captura"));                   break;
      case 'R': Serial.println(F("#EVENTO fuera de rango"));            break;
      case 'B': Serial.println(F("#EVENTO caida -> recuperando"));      break;
      case 'J': Serial.println(F("#EVENTO fijado: suelta el pendulo")); break;
      case 'I': Serial.println(F("#EVENTO inicio captura"));            break;
      case 'F': Serial.println(F("#EVENTO fin captura"));               break;
      case 'V': Serial.println(F("#EVENTO sobrevelocidad"));            break;
    }
  }

  static uint8_t contTelem = 0;
  const uint8_t  est_t   = estado;
  const uint8_t  divisor = (est_t == PARADO || est_t >= FIJANDO) ? 1 : DIV_CONTROL;
  if (++contTelem >= divisor) {
    if (Serial.availableForWrite() >= TX_LIBRE_TELEM) {
      contTelem = 0;
      noInterrupts();
      uint32_t k  = pub_k;   bool  ok = pub_ok;
      float    y  = pub_y;   float u  = pub_u;  float v  = pub_v;
      float    x1 = pub_x1;  float x2 = pub_x2; float x3 = pub_x3;
      interrupts();

      Serial.print(k);     Serial.print(','); Serial.print(est_t); Serial.print(',');
      Serial.print(y, 3);  Serial.print(','); Serial.print(u, 3);  Serial.print(',');
      if (ok) {
        Serial.print(x1, 3); Serial.print(','); Serial.print(x2, 3); Serial.print(',');
        Serial.print(x3, 2); Serial.print(','); Serial.println(v, 4);
      } else {
        Serial.println(F("NaN,NaN,NaN,NaN"));
      }
    } else contTelem = divisor;
  }

  enTelem = false;
}

// =============================================================================
// 8. CONFIGURACIÓN INICIAL (LOOP VACÍO)
// =============================================================================
void setup() {
  Serial.begin(115200);
  pinMode(RPWM, OUTPUT); pinMode(LPWM, OUTPUT); aplicarVoltajePWM(0.0f);
  pinMode(encoderA, INPUT_PULLUP); pinMode(encoderB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encoderA), flancoA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoderB), flancoB, CHANGE);

  noInterrupts();
  TCCR1A = 0; TCCR1B = (1 << WGM12) | (1 << CS11) | (1 << CS10);
  OCR1A  = OCR_T1; TCNT1 = 0; TIMSK1 = (1 << OCIE1A);

  TCCR3A = 0; TCCR3B = (1 << WGM32) | (1 << CS31) | (1 << CS30);
  OCR3A  = OCR_T3; TCNT3 = OCR_T3 / 2; TIMSK3 = (1 << OCIE3A);
  interrupts();

  Serial.print("T,"); Serial.println(T, 6);
}

void loop() {}
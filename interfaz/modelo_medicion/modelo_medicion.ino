// --- PINES ---
const int PIN_ENC_A = 2;    // Canal A (Interrupción 0)
const int PIN_ENC_B = 3;    // Canal B (Interrupción 1)
const int PIN_RPWM  = 8;    // BTS7960 RPWM
const int PIN_LPWM  = 9;    // BTS7960 LPWM

// --- PARÁMETROS ---
const float V_ALIMENTACION = 12.0;  // Voltaje de fuente (V)
const long  PPR_BASE       = 600;   // PPR nominal de fábrica de tu encoder
const long  PULSOS_VUELTA  = PPR_BASE * 4; // Cuadratura 4X (2400 pulsos/vuelta)
const long  PULSOS_180     = PULSOS_VUELTA / 2;

// --- VARIABLES ---
volatile long pulsos = 0;
float voltaje_cmd = 0.0;
unsigned long tiempo_anterior = 0;
const unsigned long TS_MS = 10;     // 100 Hz: fluido y sin saturar el puerto serial

void setup() {
  Serial.begin(115200);
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  pinMode(PIN_RPWM, OUTPUT);
  pinMode(PIN_LPWM, OUTPUT);

  analogWrite(PIN_RPWM, 0);
  analogWrite(PIN_LPWM, 0);

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), isrCanalA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), isrCanalB, CHANGE);
}

void loop() {
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd == "SET180") {
      noInterrupts();
      pulsos = PULSOS_180;
      interrupts();
    } else {
      voltaje_cmd = cmd.toFloat();
      aplicarVoltaje(voltaje_cmd);
    }
  }

  unsigned long tiempo_actual = millis();
  if (tiempo_actual - tiempo_anterior >= TS_MS) {
    tiempo_anterior = tiempo_actual;

    noInterrupts();
    long pulsos_actuales = pulsos;
    interrupts();

    unsigned long t_us = micros();
    long checksum = (long)(t_us % 10000) + pulsos_actuales;

    Serial.print("<");
    Serial.print(t_us);
    Serial.print(",");
    Serial.print(voltaje_cmd, 2);
    Serial.print(",");
    Serial.print(pulsos_actuales);
    Serial.print(",");
    Serial.print(checksum);
    Serial.println(">");
  }
}

void isrCanalA() {
  if (digitalRead(PIN_ENC_A) == digitalRead(PIN_ENC_B)) {
    pulsos--;
  } else {
    pulsos++;
  }
}

void isrCanalB() {
  if (digitalRead(PIN_ENC_A) == digitalRead(PIN_ENC_B)) {
    pulsos++;
  } else {
    pulsos--;
  }
}

void aplicarVoltaje(float v) {
  if (v > V_ALIMENTACION) v = V_ALIMENTACION;
  if (v < -V_ALIMENTACION) v = -V_ALIMENTACION;

  int pwm = (int)((abs(v) / V_ALIMENTACION) * 255.0);

  if (v > 0.05) {
    analogWrite(PIN_RPWM, pwm);
    analogWrite(PIN_LPWM, 0);
  } else if (v < -0.05) {
    analogWrite(PIN_RPWM, 0);
    analogWrite(PIN_LPWM, pwm);
  } else {
    analogWrite(PIN_RPWM, 0);
    analogWrite(PIN_LPWM, 0);
  }
}
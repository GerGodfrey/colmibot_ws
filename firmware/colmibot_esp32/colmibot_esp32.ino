/* colmibot_esp32 (firmware v2)
 Basado en Move_Robot (ESP32 + Cytron MDD10A de 2 canales).

 Recibe por USB serial (115200), desde el nodo colmibot_hw de la Raspberry Pi:
     v,w\n          velocidad lineal (m/s) y angular (rad/s); mismo formato que Move_Robot
 Envia 50 veces por segundo:
     D,<ms>,<pulsos_izq>,<pulsos_der>,<tof_centro>,<tof_izq>,<tof_der>\n
   pulsos: cuenta acumulada de cada encoder (cuadratura x4), positiva hacia adelante
   tof (mm): >= 0 distancia valida
             -1  nada a la vista (fuera de rango)
             -2  lectura no confiable (se ignora)
             -3  objeto demasiado cerca (debajo del minimo del sensor)
             -9  sensor sin datos (no inicio o dejo de responder)
 Lineas que empiezan con '#' son mensajes para humanos (el nodo las muestra en el log).

 Seguridad:
   - Watchdog: si no llega una orden valida en WATCHDOG_MS, los motores se detienen.
   - Una linea mal formada se descarta (no mueve el robot).

 Conexiones (ver diagrama PinOut):
   Motores MDD10A: DIR1 14 / PWM1 27 (izquierdo), DIR2 26 / PWM2 25 (derecho)
   Encoders Pololu: izquierdo A 34 / B 35, derecho A 32 / B 33
   ToF VL53L1X (un solo bus I2C): SDA 21, SCL 22
     XSHUT: medio 18, izquierdo 19, derecho 23
   IMU BMI270: pendiente (todavia no esta conectada)

 Librerias: "VL53L1X" de Pololu (Gestor de librerias del Arduino IDE).
 Placa: "ESP32 Dev Module".
*/
#include <Wire.h>
#include <VL53L1X.h>

// ------------- Pines ----------------
#define LMot_dir 14
#define LMot_pwm 27
#define RMot_dir 26
#define RMot_pwm 25

#define ENC_L_A 34
#define ENC_L_B 35
#define ENC_R_A 32
#define ENC_R_B 33

#define I2C_SDA 21
#define I2C_SCL 22

// Orden de los ToF en el mensaje: centro, izquierdo, derecho
const uint8_t TOF_XSHUT[3] = {18, 19, 23};
const uint8_t TOF_DIR[3]   = {0x30, 0x31, 0x32};   // direcciones I2C nuevas
const char   *TOF_NOMBRE[3] = {"centro", "izquierdo", "derecho"};

// ------------- Parametros del robot ----------------
// Medir con regla (centro a centro de las llantas) y usar el MISMO valor en colmibot_hw.
const float WHEEL_SEPARATION = 0.174;   // m (CAD). Move_Robot usaba 0.20
const float WHEEL_RADIUS     = 0.03;    // m (llanta de 60 mm)
const float MAX_VEL          = 0.5;     // m/s con PWM 255 (165 RPM * 0.03 m)

// Signos: si una llanta gira al reves o su cuenta baja al avanzar, cambiar a -1
const int MOT_L_SIGN = 1;
const int MOT_R_SIGN = 1;
const int ENC_L_SIGN = 1;
const int ENC_R_SIGN = 1;

// PWM minimo para que la llanta empiece a girar (zona muerta del motor).
// 0 = igual que Move_Robot. Ajustar subiendo poco a poco hasta que gire a 0.05 m/s.
const int PWM_MIN = 0;

// Control de velocidad con encoders (PI). Apagado hasta medir TICKS_PER_REV:
// con colmibot_prueba_conexiones, girar la llanta 10 vueltas y dividir entre 10.
const bool  USE_PID = false;
const float TICKS_PER_REV = 0;          // pulsos por vuelta de la LLANTA (x4)
const float KP = 150.0;                 // PWM por (m/s) de error
const float KI = 600.0;                 // PWM por (m/s * s) de error

const unsigned long WATCHDOG_MS  = 500;
const unsigned long TELEMETRY_MS = 20;  // 50 Hz
const unsigned long TOF_STALE_MS = 300; // sin lectura nueva -> -9

// ------------- Estado ----------------
volatile long pulsos_izq = 0;
volatile long pulsos_der = 0;

VL53L1X tof[3];
bool tof_ok[3] = {false, false, false};
int  tof_mm[3] = {-9, -9, -9};
unsigned long tof_t[3] = {0, 0, 0};

float target_left = 0, target_right = 0;     // m/s de cada llanta
float integ_left = 0, integ_right = 0;
unsigned long t_ultima_orden = 0;
bool orden_vigente = false;

char linea[48];
uint8_t n_linea = 0;

// ------------- Encoders (cuadratura x4) ----------------
static const int8_t TABLA_QEI[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void IRAM_ATTR isr_izq() {
  static uint8_t prev = 0;
  uint8_t ab = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  pulsos_izq += TABLA_QEI[(prev << 2) | ab];
  prev = ab;
}

void IRAM_ATTR isr_der() {
  static uint8_t prev = 0;
  uint8_t ab = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
  pulsos_der += TABLA_QEI[(prev << 2) | ab];
  prev = ab;
}

// ------------- Motores ----------------
// duty en [-1, 1]
void aplicarMotor(int pin_dir, int pin_pwm, float duty, int signo) {
  duty = constrain(duty * signo, -1.0, 1.0);
  int pwm = 0;
  if (fabs(duty) > 0.001) {
    pwm = PWM_MIN + (int)(fabs(duty) * (255 - PWM_MIN));
  }
  digitalWrite(pin_dir, duty >= 0 ? HIGH : LOW);
  analogWrite(pin_pwm, pwm);
}

void detener() {
  target_left = target_right = 0;
  integ_left = integ_right = 0;
  aplicarMotor(LMot_dir, LMot_pwm, 0, 1);
  aplicarMotor(RMot_dir, RMot_pwm, 0, 1);
}

void nuevaOrden(float v, float w) {
  // Cinematica diferencial
  target_left  = v - (WHEEL_SEPARATION / 2.0) * w;
  target_right = v + (WHEEL_SEPARATION / 2.0) * w;
  t_ultima_orden = millis();
  orden_vigente = true;
}

// Se llama cada TELEMETRY_MS con la velocidad medida de cada llanta (m/s)
void controlMotores(float vel_left, float vel_right, float dt) {
  if (!orden_vigente) {
    detener();
    return;
  }
  float duty_l = target_left / MAX_VEL;     // lazo abierto (como Move_Robot)
  float duty_r = target_right / MAX_VEL;
  if (USE_PID && TICKS_PER_REV > 0) {
    float e_l = target_left - vel_left;
    float e_r = target_right - vel_right;
    integ_left  = constrain(integ_left  + e_l * dt, -0.2, 0.2);   // anti-windup
    integ_right = constrain(integ_right + e_r * dt, -0.2, 0.2);
    duty_l += (KP * e_l + KI * integ_left) / 255.0;
    duty_r += (KP * e_r + KI * integ_right) / 255.0;
    if (target_left == 0)  { duty_l = 0; integ_left = 0; }
    if (target_right == 0) { duty_r = 0; integ_right = 0; }
  }
  aplicarMotor(LMot_dir, LMot_pwm, duty_l, MOT_L_SIGN);
  aplicarMotor(RMot_dir, RMot_pwm, duty_r, MOT_R_SIGN);
}

// ------------- Serial ----------------
void procesarLinea(const char *s) {
  float v, w;
  if (sscanf(s, "%f,%f", &v, &w) != 2 || !isfinite(v) || !isfinite(w)) {
    return;   // linea mal formada: se ignora (no mueve el robot)
  }
  v = constrain(v, -MAX_VEL, MAX_VEL);
  w = constrain(w, -3.0, 3.0);
  nuevaOrden(v, w);
}

void leerSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (n_linea > 0) {
        linea[n_linea] = '\0';
        procesarLinea(linea);
      }
      n_linea = 0;
    } else if (n_linea < sizeof(linea) - 1) {
      linea[n_linea++] = c;
    } else {
      n_linea = 0;   // linea demasiado larga: descartar
    }
  }
}

// ------------- ToF ----------------
void iniciarToF() {
  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  // Apagar todos y encenderlos uno por uno para darles una direccion distinta
  for (int i = 0; i < 3; i++) {
    pinMode(TOF_XSHUT[i], OUTPUT);
    digitalWrite(TOF_XSHUT[i], LOW);
  }
  delay(10);
  for (int i = 0; i < 3; i++) {
    pinMode(TOF_XSHUT[i], INPUT);   // alta impedancia: el pull-up de la tarjeta lo enciende
    delay(10);
    tof[i].setBus(&Wire);
    tof[i].setTimeout(100);
    if (!tof[i].init()) {
      Serial.printf("# ERROR: no responde el ToF %s (XSHUT %d)\n", TOF_NOMBRE[i], TOF_XSHUT[i]);
      continue;
    }
    tof[i].setAddress(TOF_DIR[i]);
    tof[i].setDistanceMode(VL53L1X::Long);
    tof[i].setMeasurementTimingBudget(33000);
    tof[i].startContinuous(50);     // una medicion cada 50 ms (20 Hz)
    tof_ok[i] = true;
    Serial.printf("# ToF %s listo en 0x%02X\n", TOF_NOMBRE[i], TOF_DIR[i]);
  }
}

void leerToF() {
  unsigned long ahora = millis();
  for (int i = 0; i < 3; i++) {
    if (!tof_ok[i]) continue;
    if (tof[i].dataReady()) {
      uint16_t mm = tof[i].read(false);
      switch (tof[i].ranging_data.range_status) {
        case VL53L1X::RangeValid:
        case VL53L1X::RangeValidNoWrapCheckFail:
          tof_mm[i] = mm;
          break;
        case VL53L1X::RangeValidMinRangeClipped:
          tof_mm[i] = -3;
          break;
        case VL53L1X::SignalFail:
        case VL53L1X::OutOfBoundsFail:
          tof_mm[i] = -1;
          break;
        default:
          tof_mm[i] = -2;
          break;
      }
      tof_t[i] = ahora;
    }
    if (ahora - tof_t[i] > TOF_STALE_MS) {
      tof_mm[i] = -9;
    }
  }
}

// ------------- Setup / loop ----------------
void setup() {
  pinMode(LMot_dir, OUTPUT);
  pinMode(RMot_dir, OUTPUT);
  pinMode(LMot_pwm, OUTPUT);
  pinMode(RMot_pwm, OUTPUT);
  detener();

  Serial.begin(115200);
  delay(200);
  Serial.println("# colmibot_esp32 v2 iniciando");

  pinMode(ENC_L_A, INPUT);
  pinMode(ENC_L_B, INPUT);
  pinMode(ENC_R_A, INPUT);
  pinMode(ENC_R_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isr_izq, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_L_B), isr_izq, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isr_der, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_B), isr_der, CHANGE);

  iniciarToF();
  if (USE_PID && TICKS_PER_REV <= 0) {
    Serial.println("# AVISO: USE_PID sin TICKS_PER_REV; se usa lazo abierto");
  }
  Serial.println("# listo");
}

void loop() {
  leerSerial();

  // Watchdog: sin ordenes recientes -> alto
  if (orden_vigente && millis() - t_ultima_orden > WATCHDOG_MS) {
    orden_vigente = false;
    detener();
  }

  static unsigned long t_tof = 0;
  if (millis() - t_tof >= 5) {
    t_tof = millis();
    leerToF();
  }

  static unsigned long t_tel = 0;
  static long prev_l = 0, prev_r = 0;
  unsigned long ahora = millis();
  if (ahora - t_tel >= TELEMETRY_MS) {
    float dt = (ahora - t_tel) / 1000.0;
    t_tel = ahora;
    noInterrupts();
    long l = pulsos_izq * ENC_L_SIGN;
    long r = pulsos_der * ENC_R_SIGN;
    interrupts();

    float vel_l = 0, vel_r = 0;
    if (TICKS_PER_REV > 0 && dt > 0) {
      float m_por_pulso = 2.0 * PI * WHEEL_RADIUS / TICKS_PER_REV;
      vel_l = (l - prev_l) * m_por_pulso / dt;
      vel_r = (r - prev_r) * m_por_pulso / dt;
    }
    prev_l = l;
    prev_r = r;
    controlMotores(vel_l, vel_r, dt);

    Serial.printf("D,%lu,%ld,%ld,%d,%d,%d\n", ahora, l, r, tof_mm[0], tof_mm[1], tof_mm[2]);
  }
}

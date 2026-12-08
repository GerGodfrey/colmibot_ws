/* colmibot_esp32 (firmware v2)
 Basado en Move_Robot (ESP32 + Cytron MDD10A de 2 canales).

 Recibe por USB serial (115200), desde el nodo colmibot_hw de la Raspberry Pi:
     v,w\n          velocidad lineal (m/s) y angular (rad/s); mismo formato que Move_Robot
 Envia 50 veces por segundo:
     D,<ms>,<pulsos_izq>,<pulsos_der>,<tof_centro>,<tof_izq>,<tof_der>,<yaw>,<gz>\n
   pulsos: cuenta acumulada de cada encoder (cuadratura x4), positiva hacia adelante
   tof (mm): >= 0 distancia valida
             -1  nada a la vista (fuera de rango)
             -2  lectura no confiable (se ignora)
             -3  objeto demasiado cerca (debajo del minimo del sensor)
             -9  sensor sin datos (no inicio o dejo de responder)
   yaw (rad): rumbo integrado del giroscopio Z de la IMU (0 al arrancar, + a la izquierda)
   gz (rad/s): velocidad de giro; ambos 'nan' si la IMU no responde
   Al arrancar la IMU mide su sesgo 2 s: el robot debe estar QUIETO.
 Lineas que empiezan con '#' son mensajes para humanos (el nodo las muestra en el log).

 Seguridad:
   - Watchdog: si no llega una orden valida en WATCHDOG_MS, los motores se detienen.
   - Una linea mal formada se descarta (no mueve el robot).

 Conexiones (ver diagrama PinOut):
   Motores MDD10A: DIR1 14 / PWM1 27 (izquierdo), DIR2 26 / PWM2 25 (derecho)
   Encoders Pololu: izquierdo A 34 / B 35, derecho A 32 / B 33
   ToF VL53L0X o VL53L1X (se detecta solo; un solo bus I2C): SDA 21, SCL 22
     XSHUT: medio 18, izquierdo 19, derecho 23
   IMU BMI270: mismo bus I2C (SDA 21, SCL 22), direccion 0x69

 Librerias (Gestor de librerias del Arduino IDE): "VL53L0X" y "VL53L1X" de Pololu,
 "SparkFun BMI270 Arduino Library".
 Placa: "ESP32 Dev Module".
*/
#include <Wire.h>
#include <VL53L0X.h>
#include <VL53L1X.h>
#include <SparkFun_BMI270_Arduino_Library.h>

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
// 100 kHz: los cables a la defensa son largos y tienen empalmes (400 kHz puede fallar)
#define I2C_FREQ 100000

// Orden de los ToF en el mensaje: centro, izquierdo, derecho
const uint8_t TOF_XSHUT[3] = {18, 19, 23};
const uint8_t TOF_DIR[3]   = {0x30, 0x31, 0x32};   // direcciones I2C nuevas
const char   *TOF_NOMBRE[3] = {"centro", "izquierdo", "derecho"};

#define IMU_ADDR 0x69                   // 0x68 si el pin SDO de la IMU va a GND
// Montada plana con el chip hacia arriba: girar a la izquierda debe dar gz > 0.
// Si da negativo (IMU boca abajo), cambiar a -1.
const int IMU_Z_SIGN = 1;

// ------------- Parametros del robot ----------------
// Medir con regla (centro a centro de las llantas) y usar el MISMO valor en colmibot_hw.
const float WHEEL_SEPARATION = 0.174;   // m (CAD). Move_Robot usaba 0.20
const float WHEEL_RADIUS     = 0.03;    // m (llanta de 60 mm)
const float MAX_VEL          = 0.5;     // m/s con PWM 255 (165 RPM * 0.03 m)

// Signos: si una llanta gira al reves o su cuenta baja al avanzar, cambiar a -1
const int MOT_L_SIGN = -1;
const int MOT_R_SIGN = -1;
const int ENC_L_SIGN = -1;
const int ENC_R_SIGN = 1;

// PWM minimo para que la llanta empiece a girar (zona muerta del motor).
// 0 = igual que Move_Robot. Ajustar subiendo poco a poco hasta que gire a 0.05 m/s.
const int PWM_MIN = 0;

// Control de velocidad con encoders (PI). Apagado hasta medir TICKS_PER_REV:
// con colmibot_prueba_conexiones, girar la llanta 10 vueltas y dividir entre 10.
const bool  USE_PID = false;
const float TICKS_PER_REV = 1920;         // pulsos por vuelta de la LLANTA (x4)
const float KP = 150.0;                 // PWM por (m/s) de error
const float KI = 600.0;                 // PWM por (m/s * s) de error

const unsigned long WATCHDOG_MS  = 500;
const unsigned long TELEMETRY_MS = 20;  // 50 Hz
const unsigned long TOF_STALE_MS = 300; // sin lectura nueva -> -9
// Senal minima del VL53L0X (MCPS; fabrica 0.25). Los sensores van a 5-6 cm del
// piso y el borde de su cono toca el suelo a ~0.2 m: ese eco llega de lado y es
// debil, un obstaculo de frente regresa mucha mas luz. Subirlo descarta el piso;
// si los obstaculos oscuros dejan de detectarse, bajarlo (0.25 a 1.0).
const float TOF_SENAL_MIN = 0.5;

// ------------- Estado ----------------
volatile long pulsos_izq = 0;
volatile long pulsos_der = 0;

VL53L0X tof0[3];                  // si el sensor es VL53L0X
VL53L1X tof1[3];                  // si el sensor es VL53L1X
int tof_tipo[3] = {-1, -1, -1};   // 0 = VL53L0X, 1 = VL53L1X
bool tof_ok[3] = {false, false, false};
int  tof_mm[3] = {-9, -9, -9};
unsigned long tof_t[3] = {0, 0, 0};

BMI270 imu;
bool imu_ok = false;
float imu_yaw = 0;          // rad
float imu_gz = 0;           // rad/s, sin sesgo
float imu_bias = 0;         // rad/s
unsigned long imu_t_us = 0;
unsigned long t_parado = 0; // desde cuando no hay ordenes (para re-estimar el sesgo)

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
// Lee un registro de 8 bits en 0x29 (VL53L0X: 0xC0 = model id, vale 0xEE)
int leerReg8(uint8_t reg) {
  Wire.beginTransmission(0x29);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return -1;
  if (Wire.requestFrom((uint8_t)0x29, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

bool iniciarL0X(int i) {
  tof0[i].setBus(&Wire);
  tof0[i].setTimeout(100);
  if (!tof0[i].init()) return false;
  tof0[i].setAddress(TOF_DIR[i]);
  tof0[i].setSignalRateLimit(TOF_SENAL_MIN);
  tof0[i].setMeasurementTimingBudget(33000);
  tof0[i].startContinuous(50);      // una medicion cada 50 ms (20 Hz)
  return true;
}

bool iniciarL1X(int i) {
  tof1[i].setBus(&Wire);
  tof1[i].setTimeout(100);
  if (!tof1[i].init()) return false;
  tof1[i].setAddress(TOF_DIR[i]);
  tof1[i].setDistanceMode(VL53L1X::Long);
  tof1[i].setMeasurementTimingBudget(33000);
  tof1[i].startContinuous(50);
  return true;
}

void iniciarToF() {
  Wire.begin(I2C_SDA, I2C_SCL, I2C_FREQ);
  // Apagar todos y encenderlos uno por uno para darles una direccion distinta
  for (int i = 0; i < 3; i++) {
    pinMode(TOF_XSHUT[i], OUTPUT);
    digitalWrite(TOF_XSHUT[i], LOW);
  }
  delay(10);
  for (int i = 0; i < 3; i++) {
    pinMode(TOF_XSHUT[i], INPUT);   // alta impedancia: el pull-up de la tarjeta lo enciende
    delay(10);
    int id = leerReg8(0xC0);
    if (id < 0) {
      Serial.printf("# ERROR: el ToF %s (XSHUT %d) no responde en 0x29\n", TOF_NOMBRE[i], TOF_XSHUT[i]);
    } else if (id == 0xEE) {
      tof_tipo[i] = 0;                // VL53L0X
      tof_ok[i] = iniciarL0X(i);
    } else {
      tof_tipo[i] = 1;                // se intenta como VL53L1X
      tof_ok[i] = iniciarL1X(i);
    }
    if (tof_ok[i]) {
      Serial.printf("# ToF %s (%s) listo en 0x%02X\n", TOF_NOMBRE[i],
                    tof_tipo[i] == 0 ? "VL53L0X" : "VL53L1X", TOF_DIR[i]);
    } else if (id >= 0) {
      Serial.printf("# ERROR: no inicio el ToF %s (XSHUT %d), reg 0xC0 = 0x%02X\n",
                    TOF_NOMBRE[i], TOF_XSHUT[i], id);
    }
    if (!tof_ok[i]) {
      pinMode(TOF_XSHUT[i], OUTPUT);  // apagarlo para que no estorbe en 0x29
      digitalWrite(TOF_XSHUT[i], LOW);
    }
  }
}

// Una lectura nueva de un VL53L0X (o -100 si todavia no hay)
int lecturaL0X(int i) {
  if ((tof0[i].readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) == 0) return -100;
  // Estado de la medicion (bits 6..3 de RESULT_RANGE_STATUS). 11 = medicion
  // completa; cualquier otro (sin objetivo, senal debil) trae una distancia
  // basura, a veces de pocos mm, que frenaba al robot sin nada enfrente.
  uint8_t estado = (tof0[i].readReg(VL53L0X::RESULT_RANGE_STATUS) >> 3) & 0x0F;
  uint16_t mm = tof0[i].readRangeContinuousMillimeters();   // ya lista: no bloquea
  if (tof0[i].timeoutOccurred() || mm == 65535) return -2;
  if (estado != 11 || mm >= 8190) return -1;   // nada a la vista
  return mm;
}

// Una lectura nueva de un VL53L1X (o -100 si todavia no hay)
int lecturaL1X(int i) {
  if (!tof1[i].dataReady()) return -100;
  uint16_t mm = tof1[i].read(false);
  switch (tof1[i].ranging_data.range_status) {
    case VL53L1X::RangeValid:
    case VL53L1X::RangeValidNoWrapCheckFail:
      return mm;
    case VL53L1X::RangeValidMinRangeClipped:
      return -3;
    case VL53L1X::SignalFail:
    case VL53L1X::OutOfBoundsFail:
      return -1;
    default:
      return -2;
  }
}

void leerToF() {
  unsigned long ahora = millis();
  for (int i = 0; i < 3; i++) {
    if (!tof_ok[i]) continue;
    int mm = (tof_tipo[i] == 0) ? lecturaL0X(i) : lecturaL1X(i);
    // "Nada a la vista" solo despues de 3 lecturas seguidas (150 ms): con un
    // objeto cerca, el sensor a veces pierde el eco una lectura y eso soltaba el
    // freno 50 ms. Mientras tanto se manda -2 (la Pi lo ignora y conserva el valor).
    static uint8_t sin_eco[3] = {0, 0, 0};
    if (mm == -1) {
      if (sin_eco[i] < 3) {
        sin_eco[i]++;
        mm = -2;
      }
    } else if (mm >= 0 || mm == -3) {   // solo un eco real reinicia la cuenta
      sin_eco[i] = 0;                   // (antes un -2 la reiniciaba y el sensor
    }                                   //  se quedaba en -2 -> "sin datos")
    if (mm != -100) {
      tof_mm[i] = mm;
      tof_t[i] = ahora;
    }
    if (ahora - tof_t[i] > TOF_STALE_MS) {
      tof_mm[i] = -9;
    }
  }
}

// ------------- IMU (BMI270) ----------------
void iniciarIMU() {
  if (imu.beginI2C(IMU_ADDR, Wire) != BMI2_OK) {
    Serial.printf("# ERROR: la IMU no responde en 0x%02X (sin IMU: yaw = nan)\n", IMU_ADDR);
    return;
  }
  // Sesgo del giroscopio: promedio de 2 s con el robot quieto
  Serial.println("# IMU: midiendo sesgo 2 s, no mover el robot...");
  float suma = 0;
  int n = 0;
  for (int k = 0; k < 200; k++) {
    if (imu.getSensorData() == BMI2_OK) {
      suma += imu.data.gyroZ * DEG_TO_RAD;
      n++;
    }
    delay(10);
  }
  if (n < 100) {
    Serial.println("# ERROR: la IMU no entrega datos (sin IMU: yaw = nan)");
    return;
  }
  imu_bias = suma / n;
  imu_t_us = micros();
  imu_ok = true;
  Serial.printf("# IMU lista en 0x%02X, sesgo %.4f rad/s\n", IMU_ADDR, imu_bias);
}

void leerIMU() {
  if (!imu_ok || imu.getSensorData() != BMI2_OK) return;
  unsigned long ahora = micros();
  float dt = (ahora - imu_t_us) * 1e-6;
  imu_t_us = ahora;
  float crudo = imu.data.gyroZ * DEG_TO_RAD;
  // Robot quieto (sin ordenes > 1 s y casi sin giro): seguir corrigiendo el sesgo,
  // asi el rumbo no deriva mientras espera (en un punto de control o en MANUAL)
  if (!orden_vigente && millis() - t_parado > 1000 && fabs(crudo - imu_bias) < 0.05) {
    imu_bias = 0.995 * imu_bias + 0.005 * crudo;
  }
  imu_gz = IMU_Z_SIGN * (crudo - imu_bias);
  if (dt > 0 && dt < 0.1) {
    imu_yaw += imu_gz * dt;
    if (imu_yaw > PI) imu_yaw -= 2 * PI;
    if (imu_yaw < -PI) imu_yaw += 2 * PI;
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
  iniciarIMU();
  if (USE_PID && TICKS_PER_REV <= 0) {
    Serial.println("# AVISO: USE_PID sin TICKS_PER_REV; se usa lazo abierto");
  }
  Serial.println("# listo");
}

// Repite el estado de los ToF cada 10 s (por si el nodo o picocom se conectaron tarde)
void reportarEstado() {
  static unsigned long t = 0;
  if (millis() - t < 10000) return;
  t = millis();
  Serial.printf("# ToF iniciados: centro=%s izquierdo=%s derecho=%s | IMU=%s\n",
                tof_ok[0] ? "si" : "NO", tof_ok[1] ? "si" : "NO", tof_ok[2] ? "si" : "NO",
                imu_ok ? "si" : "NO");
}

void loop() {
  leerSerial();
  reportarEstado();

  // Watchdog: sin ordenes recientes -> alto
  if (orden_vigente && millis() - t_ultima_orden > WATCHDOG_MS) {
    orden_vigente = false;
    t_parado = millis();
    detener();
  }

  static unsigned long t_imu = 0;
  if (millis() - t_imu >= 5) {      // 200 Hz
    t_imu = millis();
    leerIMU();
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

    if (imu_ok) {
      Serial.printf("D,%lu,%ld,%ld,%d,%d,%d,%.4f,%.4f\n", ahora, l, r,
                    tof_mm[0], tof_mm[1], tof_mm[2], imu_yaw, imu_gz);
    } else {
      Serial.printf("D,%lu,%ld,%ld,%d,%d,%d,nan,nan\n", ahora, l, r,
                    tof_mm[0], tof_mm[1], tof_mm[2]);
    }
  }
}

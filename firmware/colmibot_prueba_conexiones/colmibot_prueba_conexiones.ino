/* colmibot_prueba_conexiones
 Programa de PRUEBA del cableado del Colmibot (ESP32 DevKit, 30 pines).
 NO mueve los motores: deja el PWM en 0 todo el tiempo.

 Que hace:
   1. Escanea el bus I2C con todas las combinaciones de los pines 21, 22 y 23
      (SDA, SCL) e imprime que dispositivos responde cada una:
        0x29 = ToF VL53L1X (los tres traen esa direccion de fabrica)
        0x68 / 0x69 = IMU BMI270
   2. Enciende los ToF uno por uno con su XSHUT (18 medio, 19 izquierdo,
      23 derecho) para saber en que bus esta cada uno. Si el 23 resulta ser
      parte de un bus I2C, no se usa como XSHUT.
   3. Imprime los pulsos de los encoders cada 0.5 s. Gira cada llanta A MANO:
      hacia adelante los pulsos deben crecer. Da 10 vueltas completas y divide
      entre 10 para obtener los pulsos por vuelta.

 Uso: Arduino IDE, placa "ESP32 Dev Module", Serial Monitor a 115200.
 Para repetir el escaneo: boton EN (reset) del ESP32.
*/
#include <Wire.h>

// ---- Motores (Cytron MDD10A): solo para dejarlos apagados ----
#define LMot_dir 14
#define LMot_pwm 27
#define RMot_dir 26
#define RMot_pwm 25

// ---- Encoders Pololu (34 y 35 son solo entrada, sin pull-up interno) ----
#define ENC_L_A 34
#define ENC_L_B 35
#define ENC_R_A 32
#define ENC_R_B 33

// ---- XSHUT de los ToF ----
const int XSHUT_PINS[] = {18, 19, 23};
const char *XSHUT_NOMBRES[] = {"medio (18)", "izquierdo (19)", "derecho (23)"};
const int N_XSHUT = 3;

// ---- Combinaciones de I2C a probar (SDA, SCL) ----
const int PARES[][2] = {{21, 22}, {22, 23}, {21, 23}, {22, 21}, {23, 22}, {23, 21}};
const int N_PARES = 6;
bool par_funciona[N_PARES];

volatile long pulsos_izq = 0;
volatile long pulsos_der = 0;

// Cuadratura x4: cuenta en cada cambio de A y de B
void IRAM_ATTR isr_izq() {
  static uint8_t prev = 0;
  uint8_t ab = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  static const int8_t tabla[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};
  pulsos_izq += tabla[(prev << 2) | ab];
  prev = ab;
}

void IRAM_ATTR isr_der() {
  static uint8_t prev = 0;
  uint8_t ab = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
  static const int8_t tabla[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};
  pulsos_der += tabla[(prev << 2) | ab];
  prev = ab;
}

// Escanea un par de pines; imprime lo que encuentra. Regresa cuantos respondieron.
int escanear(int sda, int scl, bool imprimir) {
  Wire.begin(sda, scl, 100000);
  int encontrados = 0;
  String lista = "";
  for (uint8_t dir = 0x08; dir < 0x78; dir++) {
    Wire.beginTransmission(dir);
    if (Wire.endTransmission() == 0) {
      encontrados++;
      char buf[24];
      const char *que = (dir == 0x29) ? " (ToF)" : (dir == 0x68 || dir == 0x69) ? " (IMU)" : "";
      snprintf(buf, sizeof(buf), " 0x%02X%s", dir, que);
      lista += buf;
    }
  }
  Wire.end();
  if (imprimir) {
    Serial.printf("  SDA=%d SCL=%d -> %s\n", sda, scl,
                  encontrados ? lista.c_str() : "nada");
  }
  return encontrados;
}

bool pin_en_bus(int pin) {
  for (int i = 0; i < N_PARES; i++) {
    if (par_funciona[i] && (PARES[i][0] == pin || PARES[i][1] == pin)) return true;
  }
  return false;
}

void setup() {
  // Motores apagados antes que nada
  pinMode(LMot_dir, OUTPUT);
  pinMode(RMot_dir, OUTPUT);
  pinMode(LMot_pwm, OUTPUT);
  pinMode(RMot_pwm, OUTPUT);
  digitalWrite(LMot_pwm, LOW);
  digitalWrite(RMot_pwm, LOW);

  Serial.begin(115200);
  delay(1500);
  Serial.println("\n===== Colmibot: prueba de conexiones (motores apagados) =====");

  // XSHUT en alta impedancia: los ToF quedan encendidos (pull-up de su tarjeta)
  for (int i = 0; i < N_XSHUT; i++) pinMode(XSHUT_PINS[i], INPUT);
  delay(50);

  // ---- 1. Escaneo I2C ----
  Serial.println("\n[1] Escaneo I2C con todos los ToF encendidos:");
  for (int i = 0; i < N_PARES; i++) {
    par_funciona[i] = escanear(PARES[i][0], PARES[i][1], true) > 0;
  }

  // ---- 2. Que ToF esta en que bus ----
  Serial.println("\n[2] Encendiendo un ToF a la vez (XSHUT):");
  int usables[N_XSHUT];
  int n_usables = 0;
  for (int i = 0; i < N_XSHUT; i++) {
    if (pin_en_bus(XSHUT_PINS[i])) {
      Serial.printf("  GPIO %d es parte de un bus I2C: no se usa como XSHUT\n", XSHUT_PINS[i]);
    } else {
      usables[n_usables++] = i;
    }
  }
  for (int k = 0; k < n_usables; k++) {
    // Apagar todos los XSHUT usables, encender solo uno
    for (int j = 0; j < n_usables; j++) {
      pinMode(XSHUT_PINS[usables[j]], OUTPUT);
      digitalWrite(XSHUT_PINS[usables[j]], LOW);
    }
    delay(20);
    pinMode(XSHUT_PINS[usables[k]], INPUT);
    delay(50);
    Serial.printf("  Solo ToF %s encendido:\n", XSHUT_NOMBRES[usables[k]]);
    for (int i = 0; i < N_PARES; i++) {
      if (par_funciona[i]) escanear(PARES[i][0], PARES[i][1], true);
    }
  }
  // Todos apagados: lo que siga respondiendo no es un ToF controlado por XSHUT
  for (int j = 0; j < n_usables; j++) {
    pinMode(XSHUT_PINS[usables[j]], OUTPUT);
    digitalWrite(XSHUT_PINS[usables[j]], LOW);
  }
  delay(20);
  Serial.println("  Todos los XSHUT apagados (lo que responda aqui es la IMU u otro ToF sin XSHUT):");
  for (int i = 0; i < N_PARES; i++) {
    if (par_funciona[i]) escanear(PARES[i][0], PARES[i][1], true);
  }
  for (int j = 0; j < n_usables; j++) pinMode(XSHUT_PINS[usables[j]], INPUT);

  // ---- 3. Encoders ----
  pinMode(ENC_L_A, INPUT);
  pinMode(ENC_L_B, INPUT);
  pinMode(ENC_R_A, INPUT);
  pinMode(ENC_R_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isr_izq, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_L_B), isr_izq, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isr_der, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_B), isr_der, CHANGE);
  Serial.println("\n[3] Encoders: gira cada llanta a mano (hacia adelante deben crecer)");
}

void loop() {
  static long prev_izq = 0, prev_der = 0;
  noInterrupts();
  long izq = pulsos_izq, der = pulsos_der;
  interrupts();
  Serial.printf("  izquierdo: %8ld (%+5ld)   derecho: %8ld (%+5ld)   A/B izq=%d%d der=%d%d\n",
                izq, izq - prev_izq, der, der - prev_der,
                digitalRead(ENC_L_A), digitalRead(ENC_L_B),
                digitalRead(ENC_R_A), digitalRead(ENC_R_B));
  prev_izq = izq;
  prev_der = der;
  delay(500);
}

#include <Arduino.h>
#include <math.h>
#include "trayectoria_trebol.h"

// --- ASIGNACIÓN DE PINES ---
const int PIN_M1_PWM = 25;
const int PIN_M1_IN1 = 26;
const int PIN_M1_IN2 = 27;
const int PIN_E1_A   = 32;
const int PIN_E1_B   = 33;

const int PIN_M2_EN   = 13; 
const int PIN_M2_RPWM = 14; 
const int PIN_M2_LPWM = 12; 
const int PIN_E2_A    = 18; 
const int PIN_E2_B    = 19; 

// --- CONFIGURACIÓN DE PWM (Core v2.x) ---
const int FRECUENCIA = 20000;      
const int RESOLUCION = 10;         
const int CANAL_M1   = 0;          
const int CANAL_M2_R = 1;          
const int CANAL_M2_L = 2;          

// --- CONSTANTES DE JOGGING MANUAL ---
const int VELOCIDAD_JOG_M1 = 600; // PWM moderado para ajuste fino
const int VELOCIDAD_JOG_M2 = 500; // PWM moderado para ajuste fino

// --- CONSTANTES DE CINEMÁTICA EN CUADRATURA (4X) ---
const float PULSOS_REV_ESLABON_1 = 9592.0f;   // 11 PPR * 4 * 218
const float PULSOS_REV_ESLABON_2 = 21600.0f; // 16 PPR * 4 * 270 * 9

// --- PARÁMETROS FÍSICOS Y CONSTANTES DE GRAVEDAD ---
const float G1_COEF1 = 0.118877f; // (m1*lc1 + m2*l1)*g
const float G1_COEF2 = 0.056845f; // m2*lc2*g
const float G2_COEF  = 0.056845f; // m2*lc2*g

const float K_NM_TO_PWM_1 = 3300.664f; // 580 PWM / tau_grav_max1
const float K_NM_TO_PWM_2 = 2392.456f; // 136 PWM / tau_grav_max2

// --- CONSTANTES DE FRICCIÓN REALES (en PWM) ---
const float B_pwm1 = 130.1927f;
const float C_pwm1 = 577.0f; // Umbral M1 = 577 PWM
const float B_pwm2 = 328.2523f;
const float C_pwm2 = 135.0f; // Umbral M2 = 135 PWM

// --- GANANCIAS SINTONIZADAS EN MATLAB (en Nm/rad y Nms/rad) ---
const float Kp1 = 1.2574f;
const float Kd1 = 0.1257f;
const float Kp2 = 0.4023f;
const float Kd2 = 0.0402f;

// --- VARIABLES VOLÁTILES (ENCODERS) ---
volatile long contadorEncoder1 = 0;
volatile long contadorEncoder2 = 0;

// --- VARIABLES DEL CONTROLADOR ---
unsigned long tiempoAnteriorControl = 0;
const unsigned long PERIODO_CONTROL_US = 20000; // 20 ms = 50 Hz

float q1_prev = 0.0f;
float q2_prev = 0.0f;

bool trackingActivo = false;
int waypointIndex = -1;

unsigned long tiempoUltimaImpresion = 0;

// --- INTERRUPCIONES DE ENCODER (4X) ---
void IRAM_ATTR ISR_Encoder1_A() {
  if (digitalRead(PIN_E1_A) != digitalRead(PIN_E1_B)) contadorEncoder1++;
  else contadorEncoder1--;
}
void IRAM_ATTR ISR_Encoder1_B() {
  if (digitalRead(PIN_E1_A) == digitalRead(PIN_E1_B)) contadorEncoder1++;
  else contadorEncoder1--;
}

void IRAM_ATTR ISR_Encoder2_A() {
  if (digitalRead(PIN_E2_A) != digitalRead(PIN_E2_B)) contadorEncoder2++;
  else contadorEncoder2--;
}
void IRAM_ATTR ISR_Encoder2_B() {
  if (digitalRead(PIN_E2_A) == digitalRead(PIN_E2_B)) contadorEncoder2++;
  else contadorEncoder2--;
}

// --- FUNCIONES DE MOVIMIENTO ---
void moverMotor1(int velocidad, int direccion) {
  ledcWrite(CANAL_M1, velocidad);
  if (direccion == 1) { 
    digitalWrite(PIN_M1_IN1, HIGH); 
    digitalWrite(PIN_M1_IN2, LOW); 
  } 
  else if (direccion == -1) { 
    digitalWrite(PIN_M1_IN1, LOW); 
    digitalWrite(PIN_M1_IN2, HIGH); 
  } 
  else { 
    digitalWrite(PIN_M1_IN1, LOW); 
    digitalWrite(PIN_M1_IN2, LOW); 
  }
}

void moverMotor2(int velocidad, int direccion) {
  if (direccion == 1) { 
    ledcWrite(CANAL_M2_L, 0); 
    ledcWrite(CANAL_M2_R, velocidad); 
  } 
  else if (direccion == -1) { 
    ledcWrite(CANAL_M2_R, 0); 
    ledcWrite(CANAL_M2_L, velocidad); 
  } 
  else { 
    ledcWrite(CANAL_M2_R, 0); 
    ledcWrite(CANAL_M2_L, 0); 
  }
}

// Función auxiliar para signo
float sign(float val) {
  return (val > 0.0f) ? 1.0f : ((val < 0.0f) ? -1.0f : 0.0f);
}

// Función auxiliar para signo suave (soft-sign)
float signo_suave(float valor, float umbral) {
  if (valor > umbral) return 1.0f;
  if (valor < -umbral) return -1.0f;
  return valor / umbral;
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_M1_IN1, OUTPUT); 
  pinMode(PIN_M1_IN2, OUTPUT);
  pinMode(PIN_M2_EN, OUTPUT);  
  digitalWrite(PIN_M2_EN, HIGH); 

  // Inicialización de canales PWM
  ledcSetup(CANAL_M1, FRECUENCIA, RESOLUCION);     
  ledcAttachPin(PIN_M1_PWM, CANAL_M1);
  ledcSetup(CANAL_M2_R, FRECUENCIA, RESOLUCION);   
  ledcAttachPin(PIN_M2_RPWM, CANAL_M2_R);
  ledcSetup(CANAL_M2_L, FRECUENCIA, RESOLUCION);   
  ledcAttachPin(PIN_M2_LPWM, CANAL_M2_L);

  pinMode(PIN_E1_A, INPUT_PULLUP); 
  pinMode(PIN_E1_B, INPUT_PULLUP);
  pinMode(PIN_E2_A, INPUT_PULLUP); 
  pinMode(PIN_E2_B, INPUT_PULLUP);

  // Adjuntar interrupciones de cuadratura 4X
  attachInterrupt(digitalPinToInterrupt(PIN_E1_A), ISR_Encoder1_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_E1_B), ISR_Encoder1_B, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_E2_A), ISR_Encoder2_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_E2_B), ISR_Encoder2_B, CHANGE);

  Serial.println("\n=======================================================");
  Serial.println("  SISTEMA DE CONTROL DE SEGUIMIENTO 2R - DOBLE HOME");
  Serial.println("=======================================================");
  Serial.println("Instrucciones de Calibración:");
  Serial.println(" 1. Usa Q/A para ajustar el eslabón 1 totalmente horizontal.");
  Serial.println(" 2. Usa W/S para ajustar el eslabón 2 totalmente horizontal.");
  Serial.println(" 3. Presiona 'H' para definir el nuevo CERO (0 grados).");
  Serial.println(" 4. Presiona 'T' para iniciar la trayectoria (Transición suave a Home + Trébol).");
  Serial.println(" [X] - PARADA DE EMERGENCIA / DETENER MOTORES");
  Serial.println("=======================================================\n");

  tiempoAnteriorControl = micros();
  tiempoUltimaImpresion = millis();
}

void loop() {
  // LECTURA DE COMANDOS SERIALES
  if (Serial.available() > 0) {
    char comando = toupper(Serial.read());

    switch (comando) {
      case 'X':
        trackingActivo = false;
        waypointIndex = -1;
        moverMotor1(0, 0); 
        moverMotor2(0, 0);
        Serial.println("\n[!] MOTORES Y SEGUIMIENTO ABORTADOS.");
        break;

      case 'T':
        if (!trackingActivo) {
          Serial.println("\n>>> INICIANDO SEGUIMIENTO (Transición desde 0,0 a Home de Simulación) <<<");
          q1_prev = 0.0f;
          q2_prev = 0.0f;
          waypointIndex = 0;
          trackingActivo = true;
          tiempoAnteriorControl = micros();
        }
        break;

      case 'H':
        if (!trackingActivo) {
          noInterrupts();
          contadorEncoder1 = 0;
          contadorEncoder2 = 0;
          interrupts();
          q1_prev = 0.0f;
          q2_prev = 0.0f;
          Serial.println("\n*** ENCODERS RESETEADOS A CERO (HORIZONTALES) ***\n");
        }
        break;

      // JOGGING MOTOR 1 (Solo si no está en seguimiento)
      case 'Q':
        if (!trackingActivo) {
          moverMotor1(VELOCIDAD_JOG_M1, 1);
          Serial.println("> Jog M1 Adelante");
        }
        break;
      case 'A':
        if (!trackingActivo) {
          moverMotor1(VELOCIDAD_JOG_M1, -1);
          Serial.println("> Jog M1 Atras");
        }
        break;

      // JOGGING MOTOR 2 (Solo si no está en seguimiento)
      case 'W':
        if (!trackingActivo) {
          moverMotor2(VELOCIDAD_JOG_M2, 1);
          Serial.println("> Jog M2 Adelante");
        }
        break;
      case 'S':
        if (!trackingActivo) {
          moverMotor2(VELOCIDAD_JOG_M2, -1);
          Serial.println("> Jog M2 Atras");
        }
        break;
    }
  }

  // BUCLE DE CONTROL CRÍTICO A 50 HZ (micros)
  unsigned long tiempoActual = micros();
  if (tiempoActual - tiempoAnteriorControl >= PERIODO_CONTROL_US) {
    // Actualizar tiempo anterior de control (evitando deriva)
    tiempoAnteriorControl += PERIODO_CONTROL_US;

    // 1. Obtener conteo de encoders en forma atómica
    noInterrupts();
    long copiaEncoder1 = contadorEncoder1;
    long copiaEncoder2 = contadorEncoder2;
    interrupts();

    // 2. Convertir pulsos a ángulos en radianes
    float q1 = ((float)copiaEncoder1) * (2.0f * PI / PULSOS_REV_ESLABON_1);
    float q2 = ((float)copiaEncoder2) * (2.0f * PI / PULSOS_REV_ESLABON_2);

    // 3. Estimar velocidad con diferenciación numérica cruda (sin retardo de fase)
    float q1_dot = (q1 - q1_prev) / 0.020f;
    float q2_dot = (q2 - q2_prev) / 0.020f;

    q1_prev = q1;
    q2_prev = q2;

    if (trackingActivo) {
      if (waypointIndex >= 0 && waypointIndex < NUM_WAYPOINTS) {
        // 4. Leer referencias del archivo .h (PROGMEM)
        float q1_ref     = pgm_read_float(&qd1[waypointIndex]);
        float q2_ref     = pgm_read_float(&qd2[waypointIndex]);
        float q1_dot_ref = pgm_read_float(&qd_dot1[waypointIndex]);
        float q2_dot_ref = pgm_read_float(&qd_dot2[waypointIndex]);
        float tau_ff1_v  = pgm_read_float(&tau_ff1[waypointIndex]);
        float tau_ff2_v  = pgm_read_float(&tau_ff2[waypointIndex]);

        // 5. Ley de control PD + Gravedad + Feedforward
        float error_q1 = q1_ref - q1;
        float error_q2 = q2_ref - q2;
        float error_qd1 = q1_dot_ref - q1_dot;
        float error_qd2 = q2_dot_ref - q2_dot;

        // 5.5 Verificar límites de seguridad y errores de seguimiento
        bool limiteViolado = false;
        float q1_deg = q1 * 180.0f / PI;
        float q2_deg = q2 * 180.0f / PI;
        float e1_deg = abs(error_q1) * 180.0f / PI;
        float e2_deg = abs(error_q2) * 180.0f / PI;

        if (q1_deg < -0.1f || q1_deg > 145.1f) {
          limiteViolado = true;
          Serial.printf("\n[ERROR CRÍTICO] Límite de Eslabón 1 violado: %.2f deg (permitido [0, 145])\n", q1_deg);
        }
        if (waypointIndex < 150 || waypointIndex > NUM_WAYPOINTS - 250) {
          if (q2_deg < -135.1f || q2_deg > 10.0f) {
            limiteViolado = true;
            Serial.printf("\n[ERROR CRÍTICO] Límite de Eslabón 2 en transición/retorno violado: %.2f deg (permitido [-135, 10])\n", q2_deg);
          }
        } /*else {
          if (q2_deg < -135.1f || q2_deg > -94.9f) {
            limiteViolado = true;
            Serial.printf("\n[ERROR CRÍTICO] Límite de Eslabón 2 en seguimiento violado: %.2f deg (permitido [-135, -45])\n", q2_deg);
          }
        }*/
        if (e1_deg > 20.0f) {
          limiteViolado = true;
          Serial.printf("\n[ERROR CRÍTICO] Error de seguimiento en Eslabón 1 excedido: %.2f deg (máx 20.0 deg)\n", e1_deg);
        }
        if (e2_deg > 20.0f) {
          limiteViolado = true;
          Serial.printf("\n[ERROR CRÍTICO] Error de seguimiento en Eslabón 2 excedido: %.2f deg (máx 20.0 deg)\n", e2_deg);
        }

        if (limiteViolado) {
          trackingActivo = false;
          waypointIndex = -1;
          moverMotor1(0, 0);
          moverMotor2(0, 0);
          Serial.println("[!] EMERGENCIA: LÍMITES EXCEDIDOS\n");
          return;
        }

        // Feedback + Feedforward en Nm
        float G1 = G1_COEF1 * cosf(q1) + G1_COEF2 * cosf(q1 + q2);
        float G2 = G2_COEF * cosf(q1 + q2);

        float tau1 = Kp1 * error_q1 + Kd1 * error_qd1 + tau_ff1_v + G1;
        float tau2 = Kp2 * error_q2 + Kd2 * error_qd2 + tau_ff2_v + G2;

        // Convertir torques ideales a unidades de PWM
        float pwm1_ideal = tau1 * K_NM_TO_PWM_1;
        float pwm2_ideal = tau2 * K_NM_TO_PWM_2;

        // 6. Inyectar compensación de fricción online (viscosa y Coulomb suave en ref_vel)
        float friction_comp1 = B_pwm1 * q1_dot_ref + signo_suave(q1_dot_ref, 0.05f) * C_pwm1;
        float friction_comp2 = B_pwm2 * q2_dot_ref + signo_suave(q2_dot_ref, 0.05f) * C_pwm2;

        float pwm1_cmd = pwm1_ideal + friction_comp1;
        float pwm2_cmd = pwm2_ideal + friction_comp2;

        // 7. Saturation de seguridad
        int u1_pwm = constrain((int)pwm1_cmd, -1023, 1023);
        int u2_pwm = constrain((int)pwm2_cmd, -1023, 1023);

        // 8. Actuación física
        moverMotor1(abs(u1_pwm), (u1_pwm > 0) ? 1 : ((u1_pwm < 0) ? -1 : 0));
        moverMotor2(abs(u2_pwm), (u2_pwm > 0) ? 1 : ((u2_pwm < 0) ? -1 : 0));

        // 9. Monitoreo por puerto serial (cada 240 ms / 12 periodos)
        if (waypointIndex % 12 == 0) {
          Serial.printf("WP: %5d/%5d | Err1: %6.2f | Err2: %6.2f | PWM1: %5d | PWM2: %5d | ANG1 : %6.2f | ANG2: %6.2f\n",
                        waypointIndex, NUM_WAYPOINTS, error_q1 * 180.0f / PI, error_q2 * 180.0f / PI, u1_pwm, u2_pwm, q1_deg, q2_deg);
        }

        waypointIndex++;
      } 
      else {
        // Trayectoria finalizada
        moverMotor1(0, 0);
        moverMotor2(0, 0);
        trackingActivo = false;
        waypointIndex = -1;
        Serial.println("\n*** SEGUIMIENTO COMPLETADO EXITOSAMENTE ***\n");
      }
    }
  }

  // Impresión de depuración en reposo (cada 500 ms)
  if (!trackingActivo && millis() - tiempoUltimaImpresion >= 500) {
    noInterrupts();
    long copiaEncoder1 = contadorEncoder1;
    long copiaEncoder2 = contadorEncoder2;
    interrupts();

    float deg1 = ((float)copiaEncoder1) * 360.0f / PULSOS_REV_ESLABON_1;
    float deg2 = ((float)copiaEncoder2) * 360.0f / PULSOS_REV_ESLABON_2;

    Serial.printf("[REPOSO] Eslabon 1: %6.2f deg | Eslabon 2: %6.2f deg\n", deg1, deg2);
    tiempoUltimaImpresion = millis();
  }
}
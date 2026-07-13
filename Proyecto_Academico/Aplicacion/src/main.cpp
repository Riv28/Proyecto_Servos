#include <Arduino.h>
#include <math.h>
#include "trayectoria_trebol.h" // Archivo de trayectorias de MATLAB

// --- ASIGNACIÓN DE PINES ORIGINAL (L298N en Motor 1, IBT-2 en Motor 2) ---
const int PIN_M1_PWM = 25;
const int PIN_M1_IN1 = 26;
const int PIN_M1_IN2 = 27;
const int PIN_E1_A   = 32;
const int PIN_E1_B   = 33;

const int PIN_M2_EN    = 13; 
const int PIN_M2_RPWM  = 14; 
const int PIN_M2_LPWM  = 12; 
const int PIN_E2_A     = 18; 
const int PIN_E2_B     = 19; 

// --- CONFIGURACIÓN DE PWM (Core v2.x compatible) ---
const int FRECUENCIA   = 20000;      
const int RESOLUCION   = 10;         
const int CANAL_M1     = 0;  // Motor 1 usa un solo canal PWM (L298N)         
const int CANAL_M2_R   = 1;  // Motor 2 usa canales cruzados (IBT-2)        
const int CANAL_M2_L   = 2;          

// --- CONSTANTES DE JOGGING MANUAL ---
const int VELOCIDAD_JOG_M1 = 600; 
const int VELOCIDAD_JOG_M2 = 500; 

// --- CONSTANTES DE ENCODERS (Corregido: Pulsos del motor 2 sin duplicar reducción) ---
const float PULSOS_REV_ESLABON_1 = 9052.0f;   
const float PULSOS_REV_ESLABON_2 = 16000.0f; // Directos del motor 2 (reducción 16:20 aplicada en fórmula)

// --- PARÁMETROS FÍSICOS Y GRAVEDAD ---
const float G1_COEF1 = 0.118877f; 
const float G1_COEF2 = 0.056845f; 
const float G2_COEF  = 0.056845f; 

const float K_NM_TO_PWM_1 = 3300.664f; 
const float K_NM_TO_PWM_2 = 2392.456f; 

// --- CONSTANTES DE FRICCIÓN REALES ---
const float B_pwm1 = 130.1927f;
const float C_pwm1 = 577.0f; 
const float B_pwm2 = 328.2523f;
const float C_pwm2 = 135.0f; 

// --- GANANCIAS SINTONIZADAS (Rígidas para wn = 45 rad/s + PID) ---
const float Kp1 = 6.3380f;
const float Kd1 = 0.2817f;
const float Ki1 = 5.0f;

const float Kp2 = 2.0250f;
const float Kd2 = 0.0900f;
const float Ki2 = 3.0f;

// --- VARIABLES VOLÁTILES DE LOS ENCODERS (Rutina de interrupción) ---
volatile long contadorEncoder1 = 0;
volatile long contadorEncoder2 = 0;

// --- VARIABLES MULTIHILO (COMPARTIDAS ENTRE NÚCLEOS) ---
volatile float q1_filtrado = 0.0f;
volatile float q2_filtrado = 0.0f;
volatile float q1_dot_filtrada = 0.0f;
volatile float q2_dot_filtrada = 0.0f;

SemaphoreHandle_t xMutexVariables = NULL; 
TaskHandle_t TareaControlHandle = NULL;

volatile bool trackingActivo = false;
volatile int waypointIndex = -1;
unsigned long tiempoUltimaImpresion = 0;

// --- VARIABLES PARA RETORNO SUAVE A HOME ---
volatile bool goingHome = false;
int homeStep = 0;
const int HOME_STEPS = 400; // 4 segundos a 100 Hz (4.0s / 0.010s)
float q1_home_start = 0.0f;
float q2_home_start = 0.0f;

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

// --- FUNCIONES DE MOVIMIENTO (Fieles a la lógica original + Frenado Dinámico Corregido) ---
void moverMotor1(int velocidad, int direccion) {
  if (direccion == 1) { 
    ledcWrite(CANAL_M1, velocidad);
    digitalWrite(PIN_M1_IN1, HIGH); 
    digitalWrite(PIN_M1_IN2, LOW); 
  } 
  else if (direccion == -1) { 
    ledcWrite(CANAL_M1, velocidad);
    digitalWrite(PIN_M1_IN1, LOW); 
    digitalWrite(PIN_M1_IN2, HIGH); 
  } 
  else { 
    // FRENADO DINÁMICO CORREGIDO L298N: ENA (PWM) debe estar HIGH para frenar
    ledcWrite(CANAL_M1, 1023); 
    digitalWrite(PIN_M1_IN1, HIGH); 
    digitalWrite(PIN_M1_IN2, HIGH); 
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
    // FRENADO DINÁMICO CORREGIDO IBT-2: Activar ambos lados a 1023
    ledcWrite(CANAL_M2_R, 1023); 
    ledcWrite(CANAL_M2_L, 1023); 
  }
}

float signo_suave(float valor, float umbral) {
  if (valor > umbral) return 1.0f;
  if (valor < -umbral) return -1.0f;
  return valor / umbral;
}

// =========================================================================
// --- TAREA NÚCLEO 0: LECTURA ENCODERS + DESACOPLO DE CORREA + FILTRADO ---
// =========================================================================
void TareaLecturaAltaVelocidad(void * pvParameters) {
  float q1_anterior = 0.0f;
  float q2_anterior = 0.0f;
  unsigned long tiempoAnteriorLectura = micros();

  for(;;) {
    unsigned long tiempoActualLectura = micros();
    float dt = (tiempoActualLectura - tiempoAnteriorLectura) / 1000000.0f;
    if (dt < 0.001f) dt = 0.001f; 
    tiempoAnteriorLectura = tiempoActualLectura;

    noInterrupts();
    long copiaEncoder1 = contadorEncoder1;
    long copiaEncoder2 = contadorEncoder2;
    interrupts();

    // Ángulos de motores en la base
    float theta1 = ((float)copiaEncoder1) * (2.0f * PI / PULSOS_REV_ESLABON_1);
    float theta2 = ((float)copiaEncoder2) * (2.0f * PI / PULSOS_REV_ESLABON_2);

    // Mapeo geométrico considerando la correa 16:20 (Fórmula de reducción corregida sin duplicación)
    float q1_inst = theta1; 
    float q2_inst = (theta2 * (16.0f / 20.0f)) - theta1; 

    float q1_dot_inst = (q1_inst - q1_anterior) / dt;
    float q2_dot_inst = (q2_inst - q2_anterior) / dt;
    q1_anterior = q1_inst;
    q2_anterior = q2_inst;

    // Filtro Pasa-Bajas digital
    float alpha = 0.20f; 
    
    if (xSemaphoreTake(xMutexVariables, pdMS_TO_TICKS(1)) == pdTRUE) {
      q1_filtrado = q1_inst;
      q2_filtrado = q2_inst;
      q1_dot_filtrada = (alpha * q1_dot_inst) + ((1.0f - alpha) * q1_dot_filtrada);
      q2_dot_filtrada = (alpha * q2_dot_inst) + ((1.0f - alpha) * q2_dot_filtrada);
      xSemaphoreGive(xMutexVariables);
    }

    vTaskDelay(pdMS_TO_TICKS(1)); 
  }
}

// =========================================================================
// --- TAREA NÚCLEO 1: LAZO CERRADO PID + GRAVEDAD + ACTUACIÓN (100 Hz) ---
// =========================================================================
void TareaControlPID(void * pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(10); 

  static float error_q1_int = 0.0f;
  static float error_q2_int = 0.0f;

  for(;;) {
    float q1, q2, q1_dot, q2_dot;

    if (xSemaphoreTake(xMutexVariables, portMAX_DELAY) == pdTRUE) {
      q1 = q1_filtrado;
      q2 = q2_filtrado;
      q1_dot = q1_dot_filtrada;
      q2_dot = q2_dot_filtrada;
      xSemaphoreGive(xMutexVariables);
    }

    if (trackingActivo) {
      if (waypointIndex >= 0 && waypointIndex < NUM_WAYPOINTS) {
        if (waypointIndex == 0) {
          error_q1_int = 0.0f;
          error_q2_int = 0.0f;
        }

        // Si hay ciclos infinitos y sobrepasamos el final del trébol, volvemos al inicio del trébol
        if (INFINITE_CYCLES && waypointIndex > CLOVER_END_INDEX) {
          waypointIndex = CLOVER_START_INDEX;
        }

        float q1_ref     = pgm_read_float(&qd1[waypointIndex]);
        float q2_ref     = pgm_read_float(&qd2[waypointIndex]);
        float q1_dot_ref = pgm_read_float(&qd_dot1[waypointIndex]);
        float q2_dot_ref = pgm_read_float(&qd_dot2[waypointIndex]);
        float tau_ff1_v  = pgm_read_float(&tau_ff1[waypointIndex]);
        float tau_ff2_v  = pgm_read_float(&tau_ff2[waypointIndex]);

        float error_q1 = q1_ref - q1;
        float error_q2 = q2_ref - q2;
        float error_qd1 = q1_dot_ref - q1_dot;
        float error_qd2 = q2_dot_ref - q2_dot;

        // Seguridad Avanzada (Te compañero: Simplificada sin límites de Eslabón 2)
        float q1_deg = q1 * 180.0f / PI;
        if (abs(error_q1)*180.0f/PI > 20.0f || abs(error_q2)*180.0f/PI > 20.0f || q1_deg < -5.0f || q1_deg > 155.0f) {
          trackingActivo = false;
          waypointIndex = -1;
          moverMotor1(0,0); // Detiene y clava freno dinámico
          moverMotor2(0,0); // Detiene y clava freno dinámico
          Serial.println("\n[EMERGENCIA] DETENIDO EN SECO POR LÍMITES O ERROR.");
          continue;
        }

        // Integrar error para el término I
        error_q1_int += error_q1 * 0.010f; // paso fijo de 100 Hz = 10 ms
        error_q2_int += error_q2 * 0.010f;

        // Anti-windup: limitar la contribución integral a max 300 unidades de PWM
        float max_int_torque1 = 300.0f / K_NM_TO_PWM_1;
        float max_int_torque2 = 300.0f / K_NM_TO_PWM_2;
        error_q1_int = constrain(error_q1_int, -max_int_torque1 / Ki1, max_int_torque1 / Ki1);
        error_q2_int = constrain(error_q2_int, -max_int_torque2 / Ki2, max_int_torque2 / Ki2);

        // El torque de feedforward (tau_ff_v) calculado por MATLAB ya incluye la compensación
        // nominal de gravedad y fricción. Para evitar doble compensación en el lazo cerrado,
        // calculamos la ley de control sumando la acción correctora PID y el feedforward:
        float tau1 = Kp1 * error_q1 + Kd1 * error_qd1 + Ki1 * error_q1_int + tau_ff1_v;
        float tau2 = Kp2 * error_q2 + Kd2 * error_qd2 + Ki2 * error_q2_int + tau_ff2_v;

        float pwm1_ideal = tau1 * K_NM_TO_PWM_1;
        float pwm2_ideal = tau2 * K_NM_TO_PWM_2;

        int u1_pwm = constrain((int)pwm1_ideal, -920, 920);
        int u2_pwm = constrain((int)pwm2_ideal, -920, 920);

        // Actuación física coordinada
        moverMotor1(abs(u1_pwm), (u1_pwm > 0) ? 1 : ((u1_pwm < 0) ? -1 : 0));
        moverMotor2(abs(u2_pwm), (u2_pwm > 0) ? 1 : ((u2_pwm < 0) ? -1 : 0));

        if (waypointIndex % 12 == 0) {
          // Imprimir datos seriales legibles por máquina para graficación (DATA:index,total,q1,q2,q1_ref,q2_ref)
          Serial.printf("DATA:%d,%d,%.4f,%.4f,%.4f,%.4f\n",
                        waypointIndex, NUM_WAYPOINTS, q1, q2, q1_ref, q2_ref);
          Serial.printf("WP: %4d/%4d | Err1: %5.1f | Err2: %5.1f | PWM1: %5d | PWM2: %5d | ANG1: %5.1f | ANG2: %5.1f\n",
                        waypointIndex, NUM_WAYPOINTS, error_q1*180.0f/PI, error_q2*180.0f/PI, u1_pwm, u2_pwm, q1*180.0f/PI, q2*180.0f/PI);
        }
        waypointIndex++;
      } 
      else {
        moverMotor1(0, 0); moverMotor2(0, 0);
        trackingActivo = false;
        waypointIndex = -1;
        Serial.println("\n** TRAYECTORIA COMPLETA **\n");
      }
    }
    else if (goingHome) {
      if (homeStep == 0) {
        error_q1_int = 0.0f;
        error_q2_int = 0.0f;
      }

      if (homeStep < HOME_STEPS) {
        float tau = (float)homeStep / (float)HOME_STEPS;
        float s = 10.0f * pow(tau, 3) - 15.0f * pow(tau, 4) + 6.0f * pow(tau, 5); // Perfil quíntico

        float q1_ref = (1.0f - s) * q1_home_start;
        float q2_ref = (1.0f - s) * q2_home_start;
        float q1_dot_ref = 0.0f;
        float q2_dot_ref = 0.0f;

        float error_q1 = q1_ref - q1;
        float error_q2 = q2_ref - q2;
        float error_qd1 = q1_dot_ref - q1_dot;
        float error_qd2 = q2_dot_ref - q2_dot;

        // Seguridad
        float q1_deg = q1 * 180.0f / PI;
        if (abs(error_q1)*180.0f/PI > 20.0f || abs(error_q2)*180.0f/PI > 20.0f || q1_deg < -5.0f || q1_deg > 155.0f) {
          goingHome = false;
          moverMotor1(0, 0);
          moverMotor2(0, 0);
          Serial.println("\n[EMERGENCIA] DETENIDO EN RETORNO A HOME.");
          continue;
        }

        error_q1_int += error_q1 * 0.010f;
        error_q2_int += error_q2 * 0.010f;

        // Anti-windup
        float max_int_torque1 = 300.0f / K_NM_TO_PWM_1;
        float max_int_torque2 = 300.0f / K_NM_TO_PWM_2;
        error_q1_int = constrain(error_q1_int, -max_int_torque1 / Ki1, max_int_torque1 / Ki1);
        error_q2_int = constrain(error_q2_int, -max_int_torque2 / Ki2, max_int_torque2 / Ki2);

        // Compensación de gravedad nominal
        float G1 = G1_COEF1 * cos(q1) + G1_COEF2 * cos(q1 + q2);
        float G2 = G2_COEF * cos(q1 + q2);

        float tau1 = Kp1 * error_q1 + Kd1 * error_qd1 + Ki1 * error_q1_int + G1;
        float tau2 = Kp2 * error_q2 + Kd2 * error_qd2 + Ki2 * error_q2_int + G2;

        float pwm1_ideal = tau1 * K_NM_TO_PWM_1;
        float pwm2_ideal = tau2 * K_NM_TO_PWM_2;

        int u1_pwm = constrain((int)pwm1_ideal, -920, 920);
        int u2_pwm = constrain((int)pwm2_ideal, -920, 920);

        moverMotor1(abs(u1_pwm), (u1_pwm > 0) ? 1 : ((u1_pwm < 0) ? -1 : 0));
        moverMotor2(abs(u2_pwm), (u2_pwm > 0) ? 1 : ((u2_pwm < 0) ? -1 : 0));

        if (homeStep % 12 == 0) {
          // Imprimir datos seriales legibles por máquina para graficación (DATA:-1,paso_home,q1,q2,q1_ref,q2_ref)
          Serial.printf("DATA:-1,%d,%.4f,%.4f,%.4f,%.4f\n",
                        homeStep, q1, q2, q1_ref, q2_ref);
          Serial.printf("HOME: %3d%% | Err1: %5.1f | Err2: %5.1f | PWM1: %5d | PWM2: %5d | ANG1: %5.1f | ANG2: %5.1f\n",
                        (homeStep * 100) / HOME_STEPS, error_q1*180.0f/PI, error_q2*180.0f/PI, u1_pwm, u2_pwm, q1*180.0f/PI, q2*180.0f/PI);
        }
        homeStep++;
      } else {
        moverMotor1(0, 0); moverMotor2(0, 0);
        goingHome = false;
        Serial.println("\n** ARRIBADO A HOME (HORIZONTAL) **\n");
      }
    }
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void setup() {
  Serial.begin(115200);

  // Configuración de Pines de salida de control direccional e inhibición
  pinMode(PIN_M1_PWM, OUTPUT); // Declarado explícitamente como salida
  pinMode(PIN_M1_IN1, OUTPUT); 
  pinMode(PIN_M1_IN2, OUTPUT);
  pinMode(PIN_M2_EN, OUTPUT);  
  digitalWrite(PIN_M2_EN, HIGH); 

  // Configuración canales PWM individuales (API v2.x compatible)
  ledcSetup(CANAL_M1, FRECUENCIA, RESOLUCION);   ledcAttachPin(PIN_M1_PWM, CANAL_M1);
  ledcSetup(CANAL_M2_R, FRECUENCIA, RESOLUCION); ledcAttachPin(PIN_M2_RPWM, CANAL_M2_R);
  ledcSetup(CANAL_M2_L, FRECUENCIA, RESOLUCION); ledcAttachPin(PIN_M2_LPWM, CANAL_M2_L);

  pinMode(PIN_E1_A, INPUT_PULLUP); pinMode(PIN_E1_B, INPUT_PULLUP);
  pinMode(PIN_E2_A, INPUT_PULLUP); pinMode(PIN_E2_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(PIN_E1_A), ISR_Encoder1_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_E1_B), ISR_Encoder1_B, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_E2_A), ISR_Encoder2_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_E2_B), ISR_Encoder2_B, CHANGE);

  xMutexVariables = xSemaphoreCreateMutex();
  
  // Creación de tareas asignadas estratégicamente a cada núcleo del ESP32
  xTaskCreatePinnedToCore(TareaLecturaAltaVelocidad, "LecturaFiltro", 4096, NULL, 5, NULL, 0);
  xTaskCreatePinnedToCore(TareaControlPID, "ControlPID", 8192, NULL, 4, &TareaControlHandle, 1);

  Serial.println("\n--- SISTEMA ASÍNCRONO MULTIHILO OPTIMIZADO CON FRENO ACTIVO ---");
}

void loop() {
  if (Serial.available() > 0) {
    char comando = toupper(Serial.read());
    if (comando == 'X') {
      trackingActivo = false;
      goingHome = false;
      waypointIndex = -1;
      moverMotor1(0,0); moverMotor2(0,0); // Clava frenos dinámicos inmediatamente
      Serial.println("\n[!] ABORTADO POR USUARIO (FRENOS APLICADOS).");
    }
    if (comando == 'T' && !trackingActivo && !goingHome) {
      waypointIndex = 0; trackingActivo = true;
      Serial.println("\n[>] INICIANDO TRÉBOL...");
    }
    if (comando == 'G' && !trackingActivo && !goingHome) {
      if (xSemaphoreTake(xMutexVariables, pdMS_TO_TICKS(5)) == pdTRUE) {
        q1_home_start = q1_filtrado;
        q2_home_start = q2_filtrado;
        xSemaphoreGive(xMutexVariables);
      }
      homeStep = 0;
      goingHome = true;
      Serial.println("\n[>] INICIANDO RETORNO A HOME (SUAVE)...");
    }
    if (comando == 'H' && !trackingActivo && !goingHome) {
      noInterrupts(); contadorEncoder1 = 0; contadorEncoder2 = 0; interrupts();
      Serial.println("\n[*] ENCODERS RESETEADOS.");
    }
    if (!trackingActivo && !goingHome) {
      if (comando == 'Q') moverMotor1(VELOCIDAD_JOG_M1, 1);
      if (comando == 'A') moverMotor1(VELOCIDAD_JOG_M1, -1);
      if (comando == 'W') moverMotor2(VELOCIDAD_JOG_M2, 1);
      if (comando == 'S') moverMotor2(VELOCIDAD_JOG_M2, -1);
    }
  }
  
  if (!trackingActivo && !goingHome && millis() - tiempoUltimaImpresion >= 500) {
    float q1_v, q2_v;
    if (xSemaphoreTake(xMutexVariables, pdMS_TO_TICKS(5)) == pdTRUE) {
      q1_v = q1_filtrado * 180.0f / PI; q2_v = q2_filtrado * 180.0f / PI;
      xSemaphoreGive(xMutexVariables);
    }
    Serial.printf("[REPOSO] Eslabon 1: %6.2f deg | Eslabon 2: %6.2f deg\n", q1_v, q2_v);
    tiempoUltimaImpresion = millis();
  }
  
  vTaskDelay(pdMS_TO_TICKS(50)); // Libera CPU en el loop principal
}
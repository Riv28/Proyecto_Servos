# Proyecto Mecanismo 2R: Control de Seguimiento de Trayectorias Reales

Este archivo detalla el estado actual, las modificaciones de hardware/software, los resultados de caracterización empírica y la lógica de control implementada para el manipulador robótico 2R de movimiento controlado (trazado del trébol de n-pétalos).

---

## 1. Parámetros Físicos y de Caracterización Real

Se integraron las mediciones empíricas del hardware real en la simulación de MATLAB (`setup_proyecto_2R_v2.m`) y en el firmware de la ESP32 (`main.cpp`), reemplazando las estimaciones teóricas por el comportamiento real de fricción y gravedad.

### Constantes Físicas del Robot

| Parámetro | Eslabón 1 (M1) | Eslabón 2 (M2) |
| :--- | :--- | :--- |
| **Masa ($m$)** | $0.03557 \text{ kg}$ | $0.04445 \text{ kg}$ |
| **Longitud total ($l$)** | $0.195 \text{ m}$ | $0.26 \text{ m}$ |
| **Distancia al centro de masa ($lc$)** | $0.096997 \text{ m}$ | $0.130363 \text{ m}$ |
| **Relación de Reducción** | $218:1$ | $270:1$ |
| **Resolución del Encoder (4X)** | $9592 \text{ PPR}$ | $21600 \text{ PPR}$ |

### Parámetros de Calibración de Actuadores (Fricción y Gravedad)

Para vencer el apriete físico y la zona muerta de los engranajes, se determinaron experimentalmente los umbrales de PWM (10 bits, 0-1023):

1. **Fricción Estática de Coulomb ($C_{\text{pwm}}$):**
   - **Motor 1 ($C_{\text{pwm1}}$):** $577 \text{ PWM}$ (esfuerzo mínimo para romper inercia en reposo).
   - **Motor 2 ($C_{\text{pwm2}}$):** $135 \text{ PWM}$ (esfuerzo mínimo para romper inercia en reposo).

2. **Fricción Viscosa ($B_{\text{pwm}}$):**
   - **Eje 1 ($B_{\text{pwm1}}$):** $130.1927 \text{ PWM/(rad/s)}$.
   - **Eje 2 ($B_{\text{pwm2}}$):** $328.2523 \text{ PWM/(rad/s)}$.

3. **Mapeo Real de Torque a PWM (Balanza de Gravedad):**
   - **Eje 1 ($K_{\text{NM\_TO\_PWM\_1}}$):** $3300.664 \text{ PWM/Nm}$ (derivado del torque máximo en horizontal de $0.175722 \text{ Nm}$ balanceado con $580 \text{ PWM}$).
   - **Eje 2 ($K_{\text{NM\_TO\_PWM\_2}}$):** $2392.456 \text{ PWM/Nm}$ (derivado del torque máximo en horizontal de $0.056845 \text{ Nm}$ balanceado con $136 \text{ PWM}$).

---

## 2. Mejoras de Software e Implementación del Puente ESP32

### A. Doble Home de Calibración Manual
Dado que los sensores magnéticos Hall integrados son incrementales y no guardan la posición absoluta:
1. **Fase Manual (Jogging):** El usuario puede enviar comandos serie (`Q`/`A` para M1 y `W`/`S` para M2) para inyectar pequeñas ráfagas de PWM y posicionar los eslabones perfectamente horizontales ($0^\circ$).
2. **Definición de Home de Hardware (`H`):** Al presionar 'H', se resetean los contadores de encoders a cero absoluto ($0.0 \text{ rad}$).
3. **Transición Suave (`T`):** Al presionar 'T', la ESP32 realiza una transición de interpolación en el espacio articular de 3 segundos desde la posición manual ($0^\circ, 0^\circ$) hasta el Home de la Simulación mediante un polinomio cúbico de velocidad continua, reduciendo sacudidas mecánicas.

### B. Compensación de Fricción con Signo Suave (Soft-Sign)
En la ESP32 se implementó una ley de control dinámica activa a **50 Hz**:
- **Viscosa:** Compensada de forma estándar con $B_{\text{pwm}} \cdot \dot{q}_{\text{ref}}$.
- **Coulomb:** Compensada usando un signo suave para evitar chattering alrededor de cero velocidad, aplicando una capa límite de $0.05 \text{ rad/s}$:
  $$\text{pwm\_cmd} = \text{pwm\_ideal} + B_{\text{pwm}} \cdot \dot{q}_{\text{ref}} + \text{signo\_suave}(\dot{q}_{\text{ref}}, 0.05) \cdot C_{\text{pwm}}$$

### C. Almacenamiento de Trayectorias en Flash (`PROGMEM`)
Para evitar el desbordamiento de la SRAM de la ESP32 al almacenar trayectorias largas (10,593 waypoints), todos los arreglos de referencias (`qd1`, `qd2`, `qd_dot1`, `qd_dot2`, `tau_ff1`, `tau_ff2`) se reubicaron en la memoria Flash usando la directiva `PROGMEM` de Arduino y se leen de forma secuencial en el bucle de control.

---

## 3. Estado de los Límites de Seguridad (Restaurados)

Para garantizar la integridad del hardware real, **se ha restaurado la parada de software de emergencia** a 50 Hz en `main.cpp`:
- **Límites de Posición Angular:**
  - **Eslabón 1:** $q_1 \in [0.0^\circ, 145.0^\circ]$.
  - **Eslabón 2:** $q_2 \in [-135.0^\circ, 0.0^\circ]$ en transición, y $q_2 \in [-135.0^\circ, -45.0^\circ]$ en trayectoria.
- **Límites de Error de Seguimiento:** Si el error absoluto de posición superación los $20^\circ$ en cualquier eslabón, el control se aborta inmediatamente.
- **Acción:** Apagado inmediato de motores (`PWM = 0`), cancelación del seguimiento (`trackingActivo = false`) y reporte del error por puerto serial.

---

## 4. Guía de Ejecución Rápida

1. **MATLAB Setup:** Corre `setup_proyecto_2R_v2.m` para configurar los coeficientes y exportar el archivo de waypoints y constantes `trayectoria_trebol.h`.
2. **MATLAB Simulación:** Ejecuta `simulacion_dinamica_2R.m` para comprobar el RMSE (diseñado para sintonizarse bajo $1.0^\circ$ de error usando los parámetros de fricción compensados).
3. **ESP32 Compile & Upload:** Coloca `trayectoria_trebol.h` en `Codigo_ESP32/src/` y sube el firmware con PlatformIO.
4. **Operación Física:**
   - Envía `Q`/`A`/`W`/`S` en la terminal serie para alinear los eslabones.
   - Envía `H` para establecer el Home Físico.
   - Envía `T` para iniciar la ejecución del trébol.
   - Envía `X` en cualquier momento para parada de emergencia por comandos.

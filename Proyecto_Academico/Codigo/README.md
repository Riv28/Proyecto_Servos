# Documentación Técnica del Manipulador Robótico Planar 2R (Servomecanismos)

Este repositorio contiene la implementación matemática, simulación en MATLAB y firmware para ESP32 del proyecto académico **"Mecanismo 2R de movimiento controlado en un plano vertical"**. 

El sistema está diseñado y optimizado para realizar el seguimiento automático de trayectorias complejas de alta precisión en forma de trébol estilizado de 4 pétalos (rosa polar), cumpliendo con rigurosos requerimientos de transiciones suaves, perfiles de velocidad controlada y caracterización experimental del robot físico.

---

## 1. Ficha del Proyecto Académico
* **Institución:** Universidad Nacional de Colombia (Sede Bogotá)
* **Facultad:** Facultad de Ingeniería
* **Programa:** Ingeniería Mecatrónica
* **Asignatura:** Servomecanismos (2017288) v2026-1S
* **Profesor Facilitador:** Victor Hugo Grisales Palacio
* **Metodología:** Aprendizaje Basado en Problemas orientado a Proyectos (PBL)

---

## 2. Arquitectura y Parámetros del Robot 2R

El servomecanismo consta de una base fija y dos eslabones móviles rotacionales que operan en el **plano vertical**, lo cual implica la presencia de cargas gravitatorias dinámicas directas sobre el movimiento de ambos eslabones.

```
       (Base)
         O  [Articulación 1 (q1)] - Acople Directo
        /
       /  Eslabón 1 (l1, m1, I1, lc1)
      /
     O  [Articulación 2 (q2)] - Transmisión por polea/correa (16:20)
      \
       \  Eslabón 2 (l2, m2, I2, lc2)
        \
        [EE] (Efector Final - Trazador)
```

La articulación 1 (base) está conectada mediante acople directo al motor reductor. La articulación 2 (codo) es accionada de forma remota por un motor en la base a través de una correa dentada síncrona con relación de transmisión de $16:20$ (16 dientes en polea motora, 20 dientes en polea conducida), lo cual reduce el peso suspendido del brazo.

### Parámetros Físicos y Geométricos Reales
Los parámetros se obtuvieron a partir del diseño detallado en CAD (SolidWorks) y pesajes experimentales:

| Parámetro | Eslabón 1 (Base) | Eslabón 2 (Codo) | Descripción |
| :--- | :---: | :---: | :--- |
| **Longitud ($l$)** | $0.195 \text{ m}$ | $0.260 \text{ m}$ | Longitud total del eslabón |
| **Masa ($m$)** | $0.03557 \text{ kg}$ | $0.04445 \text{ kg}$ | Masa del eslabón físico |
| **Centro de Masa ($lc$)** | $0.096997 \text{ m}$ | $0.130363 \text{ m}$ | Distancia al centro de masa desde su articulación |
| **Momento de Inercia ($I$)** | $1.1274 \times 10^{-4} \text{ kg}\cdot\text{m}^2$ | $2.5037 \times 10^{-4} \text{ kg}\cdot\text{m}^2$ | Inercia baricéntrica ($I_{zz}$) |
| **Relación de Reducción** | $218:1$ | $270:1$ | Relación de la caja reductora del motor |
| **Resolución del Encoder** | $9052 \text{ PPR}$ | $16000 \text{ PPR}$ | Cuentas por revolución en cuadratura (4X) |
| **Actuador y Driver** | Motorreductor DC (Puente H L298N) | Motorreductor DC (Puente H IBT-2) | Sistemas de potencia independientes |

---

## 3. Modelado Cinemático

### A. Cinemática Directa (Posición del Efector Final)
Dada la configuración angular de las articulaciones ($q_1, q_2$), las coordenadas cartesianas del efector final ($x_{ee}, y_{ee}$) en el plano de trabajo se calculan como:
$$x_{ee} = l_1 \cos(q_1) + l_2 \cos(q_1 + q_2)$$
$$y_{ee} = l_1 \sin(q_1) + l_2 \sin(q_1 + q_2)$$

### B. Cinemática Inversa (Codo Abajo)
Para evitar colisiones con el piso y la base y alejarse de singularidades de borde, se implementa analíticamente la configuración de **codo abajo** ($q_2 \le 0$):

1. **Distancia radial al cuadrado ($r^2$):**
   $$r^2 = x_{ee}^2 + y_{ee}^2$$

2. **Ángulo de la articulación 2 ($q_2$):**
   $$\cos(q_2) = \frac{r^2 - l_1^2 - l_2^2}{2 l_1 l_2}$$
   $$\sin(q_2) = -\sqrt{1 - \cos^2(q_2)}$$
   $$q_2 = \operatorname{atan2}\left(\sin(q_2), \cos(q_2)\right)$$

3. **Ángulo de la articulación 1 ($q_1$):**
   $$q_1 = \operatorname{atan2}(y_{ee}, x_{ee}) - \operatorname{atan2}\left(l_2 \sin(q_2), l_1 + l_2 \cos(q_2)\right)$$

---

## 4. Planificación de la Trayectoria del Trébol Estilizado

La trayectoria de referencia se define en el espacio cartesiano y se parametriza con marcas temporales a 100 Hz.

```
                  (Pétalo Norte)
                       .-.
                      /   \
           (Oeste)   |     |   (Este)
             .-.     |  O  |     .-.
            /   \     \   /     /   \
           |     |-----'-'-----|     |
            \   /               \   /
             '-'     .-.         '-'
                    /   \
                   |     |
                    \   /
                     '-'
                (Pétalo Sur)
```

### A. Ecuación Polar de la Trayectoria
El trébol de 4 pétalos se describe en coordenadas polares locales mediante una rosa polar desplazada para evitar que la trayectoria pase por el origen (donde ocurrirían picos inadmisibles de aceleración y singularidad cinemática):
$$r(\theta) = a + b \cos(n \cdot \theta)$$
Donde:
* $n = 4$ pétalos.
* $b = L_{\text{trebol}} / 8 = 0.20 \text{ m} / 8 = 0.025 \text{ m}$ (amplitud).
* $a = 3 \cdot b = 0.075 \text{ m}$ (offset de radio).
* $\theta \in [0, 2\pi]$ (parámetro angular).

Esta relación geométrica ($a = 3b$) asegura un radio máximo de $r_{\max} = 10 \text{ cm}$ (diámetro total de $20 \text{ cm}$) y un radio mínimo de $r_{\min} = 5 \text{ cm}$.

Las coordenadas cartesianas de la trayectoria se obtienen aplicando un factor de escala $e$ y un ángulo de rotación $\beta$, seguidos de un desplazamiento hacia el cuadrante seguro de trabajo ($X > 0, Y > 0$):
$$\begin{bmatrix} x_{\text{local}} \\ y_{\text{local}} \end{bmatrix} = e \cdot \begin{bmatrix} \cos(\beta) & -\sin(\beta) \\ \sin(\beta) & \cos(\beta) \end{bmatrix} \begin{bmatrix} r(\theta) \cos(\theta) \\ r(\theta) \sin(\theta) \end{bmatrix}$$
$$x_{\text{ref}} = x_{\text{local}} + X_c, \quad y_{\text{ref}} = y_{\text{local}} + Y_c$$
*Parámetros de diseño:* Escalado $e \in [0.8, 1.25]$ (nominal $1.0$), rotación $\beta \in [-45^\circ, 45^\circ]$ (nominal $0^\circ$), offsets de seguridad $X_c = 18 \text{ cm}$, $Y_c = 25 \text{ cm}$.

### B. Transiciones con Perfil Polinómico Quíntico
Para cumplir el requerimiento de iniciar desde una posición segura de calibración o reposo ($0^\circ, 0^\circ$), moverse de forma controlada y luego regresar, la trayectoria completa se divide en 5 fases secuenciales:
1. **Fase 0 (Calibración a Home):** Lleva el brazo desde el reposo absoluto ($0^\circ, 0^\circ$) hasta la posición de Home ($X_h = 30 \text{ cm}, Y_h = 20 \text{ cm}$) en un tiempo de $T = 5.0 \text{ s}$.
2. **Fase 1 (Aproximación - Home a Trébol):** Acopla tangencialmente el efector final al primer waypoint de la trayectoria en $T = 3.0 \text{ s}$.
3. **Fase 2 (Recorrido del Trébol):** Ejecuta de 1 a 10 ciclos automáticos del trébol a velocidad constante.
4. **Fase 3 (Retorno 1 - Trébol a Home):** Retorna el efector de forma segura desde el trébol a Home en $3.0 \text{ s}$.
5. **Fase 4 (Retorno 2 - Home a Calibración):** Retorna a la posición de reposo ($0^\circ, 0^\circ$) en $5.0 \text{ s}$.

Las interpolaciones articulares para las fases de transición se calculan mediante un polinomio de 5to orden para garantizar velocidad y aceleración inicial y final nulas (suavidad de movimiento):
$$s(\tau) = 10 \tau^3 - 15 \tau^4 + 6 \tau^5 \quad \text{donde } \tau = \frac{t}{T} \in [0, 1]$$
$$q_i(t) = (1 - s(\tau)) \cdot q_{i,\text{inicio}} + s(\tau) \cdot q_{i,\text{fin}}$$

### C. Escalamiento Temporal por Curvatura Local
Para evitar que la dinámica del robot redondee las esquinas internas del trébol y se pierda precisión cartesiana, se implementa un escalamiento temporal en el script [setup_proyecto_2R_v2.m](file:///c:/Users/jesus/OneDrive/Escritorio/2026-1Jesus/Servos/Proyecto_Academico/Codigo/setup_proyecto_2R_v2.m):
1. Se calcula la curvatura geométrica local $\kappa$:
   $$\kappa = \frac{|\dot{x}\ddot{y} - \dot{y}\ddot{x}|}{(\dot{x}^2 + \dot{y}^2)^{3/2}}$$
2. Se reduce la velocidad lineal local en proporción inversa a la curvatura:
   $$v(\kappa) = \frac{v_{\text{nominal}}}{1 + c \cdot \kappa}$$
   Donde el factor $c$ está calibrado para reducir la velocidad nominal (de $1$ a $10 \text{ cm/s}$) hasta un $25\%$ de su valor en las zonas de mayor curvatura.
3. Se re-escalan los pasos de tiempo locales ($dt$) de modo que la velocidad promedio en el trébol coincida exactamente con la velocidad nominal programada.

---

## 5. Modelado Dinámico de Euler-Lagrange

El comportamiento dinámico del manipulador planar 2R que opera bajo la gravedad vertical se expresa mediante:
$$M(q)\ddot{q} + C(q, \dot{q})\dot{q} + G(q) + F(\dot{q}) = \tau$$

### A. Matriz de Inercia Articular ($M(q)$):
$$M(q) = \begin{bmatrix} M_{11}(q_2) & M_{12}(q_2) \\ M_{12}(q_2) & M_{22} \end{bmatrix}$$
* $M_{11}(q_2) = m_1 lc_1^2 + m_2 (l_1^2 + lc_2^2 + 2 l_1 lc_2 \cos(q_2)) + I_1 + I_2$
* $M_{12}(q_2) = m_2 (lc_2^2 + l_1 lc_2 \cos(q_2)) + I_2$
* $M_{22} = m_2 lc_2^2 + I_2$

### B. Matriz de Coriolis y Fuerzas Centrífugas ($C(q, \dot{q})$):
$$C(q, \dot{q}) = \begin{bmatrix} C_{11} & C_{12} \\ C_{21} & C_{22} \end{bmatrix}$$
* $h = -m_2 l_1 lc_2 \sin(q_2)$
* $C_{11} = h \dot{q}_2, \quad C_{12} = h (\dot{q}_1 + \dot{q}_2)$
* $C_{21} = -h \dot{q}_1, \quad C_{22} = 0$

### C. Vector de Fuerzas Gravitatorias ($G(q)$):
Dado que el robot opera en el plano vertical, la gravedad actúa permanentemente sobre ambos eslabones:
$$G(q) = \begin{bmatrix} G_1(q_1, q_2) \\ G_2(q_1, q_2) \end{bmatrix} = \begin{bmatrix} (m_1 lc_1 + m_2 l_1) g \cos(q_1) + m_2 lc_2 g \cos(q_1 + q_2) \\ m_2 lc_2 g \cos(q_1 + q_2) \end{bmatrix}$$

### D. Fricción No Lineal ($F(\dot{q})$):
Se modela mediante la suma de la fricción viscosa y el término de Coulomb suavizado con la función tangente hiperbólica para evitar inestabilidad en simulación alrededor de cero:
$$F_i(\dot{q}_i) = B_i \dot{q}_i + C_i \tanh\left(\frac{\dot{q}_i}{\epsilon}\right)$$
Con factor de banda límite $\epsilon = 0.02$.

---

## 6. Caracterización Experimental de los Actuadores

Para operar en la planta física real, se realizaron tres tipos de pruebas experimentales detalladas en la raíz del proyecto.

### A. Experimento 1: Identificación de la Zona Muerta y Coulomb (Umbral PWM)
Implementado en el código [CódigoUmbralPWM.txt](file:///c:/Users/jesus/OneDrive/Escritorio/2026-1Jesus/Servos/Proyecto_Academico/Codigo/C%C3%B3digoUmbralPWM.txt):
* **Procedimiento:** Se inyecta al motor un ciclo de PWM que se incrementa en $+10$ unidades/segundo. El usuario registra por terminal el instante exacto en el que el eslabón inicia el movimiento mecánico (rompe la inercia y fricción estática). Se realiza en ambos sentidos y se promedia.
* **Valores Obtenidos (en cuentas PWM de 10 bits):**
  * **Eslabón 1 (Base - Driver L298N):** $C_{\text{pwm1}} = 577.0 \text{ PWM}$
  * **Eslabón 2 (Codo - Driver IBT-2):** $C_{\text{pwm2}} = 135.0 \text{ PWM}$

### B. Experimento 2: Coeficiente de Fricción Viscosa
Implementado en [ExpFriccionViscosa.txt](file:///c:/Users/jesus/OneDrive/Escritorio/2026-1Jesus/Servos/Proyecto_Academico/Codigo/ExpFriccionViscosa.txt):
* **Procedimiento:** Se aplica tensión de control PWM constante en lazo abierto. Se espera a que la velocidad angular de la articulación se estabilice en régimen permanente. La velocidad se calcula mediante lecturas en cuadratura 4X de encoder a muestreo de 100 ms.
* **Ajuste de Mínimos Cuadrados en MATLAB:** Mediante el script [caracterizacion_friccion.m](file:///c:/Users/jesus/OneDrive/Escritorio/2026-1Jesus/Servos/Proyecto_Academico/Codigo/caracterizacion_friccion.m), se ajustaron los datos estables de velocidad respecto al esfuerzo PWM aplicado ($u = B_{\text{pwm}} \dot{q} + C_{\text{pwm}}$):
  * **Eslabón 1 (Base):** $B_{\text{pwm1}} = 130.1927 \text{ PWM / (rad/s)}$
  * **Eslabón 2 (Codo):** $B_{\text{pwm2}} = 328.2523 \text{ PWM / (rad/s)}$

### C. Experimento 3: Mapeo de Torque a PWM (Balanza de Gravedad)
Implementado en [CodigoMapeoPWMaTorque.txt](file:///c:/Users/jesus/OneDrive/Escritorio/2026-1Jesus/Servos/Proyecto_Academico/Codigo/CodigoMapeoPWMaTorque.txt):
* **Procedimiento:** Se posiciona manualmente el eslabón en posición totalmente horizontal ($q = 0^\circ$). Mediante software, se incrementa el esfuerzo de control del motor hasta lograr el equilibrio mecánico exacto contra la fuerza de gravedad.
* **Cálculo de Constantes de Conversión ($K_{\text{NM\_TO\_PWM}}$):**
  * **Articulación 2:** Sostener el eslabón 2 horizontal requiere un torque máximo teórico de $\tau_{\text{grav,max2}} = m_2 g lc_2 = 0.056845 \text{ Nm}$. Físicamente se equilibró con un valor de $136 \text{ PWM}$.
    $$K_{\text{NM\_TO\_PWM\_2}} = \frac{136 \text{ PWM}}{0.056845 \text{ Nm}} = 2392.456 \text{ PWM/Nm}$$
  * **Articulación 1:** Con ambos eslabones horizontales, el torque de gravedad en el eje 1 es $\tau_{\text{grav,max1}} = (m_1 lc_1 + m_2 l_1)g + m_2 lc_2 g = 0.175722 \text{ Nm}$. Se equilibró experimentalmente con $580 \text{ PWM}$.
    $$K_{\text{NM\_TO\_PWM\_1}} = \frac{580 \text{ PWM}}{0.175722 \text{ Nm}} = 3300.664 \text{ PWM/Nm}$$

### D. Funciones de Transferencia de la Planta (Lazo Abierto)
A partir de los parámetros físicos, las ganancias de control y los coeficientes de fricción, se derivaron las funciones de transferencia locales en unidades de PWM:
1. **Articulación 1 (Base):**
   $$G_{\text{pwm}, 1}(s) = \frac{\Omega_1(s)}{U_{\text{pwm}, 1}(s)} = \frac{0.00768}{0.0797 s + 1}$$
2. **Articulación 2 (Codo):**
   $$G_{\text{pwm}, 2}(s) = \frac{\Omega_2(s)}{U_{\text{pwm}, 2}(s)} = \frac{0.00305}{0.0073 s + 1}$$

---

## 7. Arquitectura y Diseño del Controlador de Lazo Cerrado

El esquema adoptado es un **Control por Torque Precalculado (Feedforward dinámico en base a modelo) + Realimentación PID + Gravedad Activa**:

```mermaid
graph TD
    classDef block fill:#f5f7fa,stroke:#34495e,stroke-width:2px,color:#2c3e50;
    classDef sum fill:#e74c3c,stroke:#c0392b,stroke-width:2px,color:#fff;
    classDef io fill:#3498db,stroke:#2980b9,stroke-width:2px,color:#fff;

    QD["qd_ref (Posición Ref)"]:::io --> |"+"| Sum1((+)):::sum
    Q["q_real (Posición Real)"] --> |"-"| Sum1
    
    QDD["qd_dot_ref (Velocidad Ref)"]:::io --> |"+"| Sum2((+)):::sum
    QD_dot["qd_dot_real (Velocidad Real)"] --> |"-"| Sum2

    Sum1 --> |"e_pos"| Kp["Proporcional: Kp"]:::block
    Sum1 --> |"e_pos"| Ki["Integral: Ki / s"]:::block
    Sum2 --> |"e_vel"| Kd["Derivativo: Kd"]:::block

    Kp --> SumPID((+)):::sum
    Kd --> SumPID
    Ki --> SumPID

    TAU_FF["tau_ff_ref (Feedforward Dinámico)"]:::io --> |"+"| SumFF((+)):::sum
    SumPID --> |"tau_control"| SumFF
    
    SumFF --> |"tau_cmd"| PWM_conv["Conversión Torque a PWM: K_NM_TO_PWM"]:::block
    PWM_conv --> |"pwm_ideal"| Clamping["Límite de Seguridad (±920 PWM)"]:::block
    
    Clamping --> |"pwm_sat"| H_Bridge["Puente H (L298N / IBT-2)"]:::block
    H_Bridge --> |"Voltaje"| Motors["Motores DC"]:::block
    Motors --> |"Movimiento"| Dynamics["Dinámica Mecánica 2R"]:::block
    
    Dynamics --> |"Ángulos theta1, theta2"| Encoders["Lectura Encoder (Core 0)"]:::block
    Encoders --> |"Desacoplo Correa (16:20) + Filtro"| Feedback["q_real, qd_real (Variables Compartidas)"]:::block
    
    Feedback --> Q
    Feedback --> QD_dot
```

---

### A. Ley de Control Articular Completa
La acción de actuación aplicada al manipulador combina la acción predictiva en lazo abierto (Feedforward) y la acción correctora en lazo cerrado (PID):
$$\tau_{\text{cmd}}(t) = \tau_{\text{PID}}(t) + \tau_{\text{ff}}(t)$$
$$\tau_{\text{cmd}}(t) = K_p (q_{\text{ref}}(t) - q(t)) + K_d (\dot{q}_{\text{ref}}(t) - \dot{q}(t)) + K_i \int_{0}^{t} (q_{\text{ref}}(\tau) - q(\tau)) d\tau + \tau_{\text{ff}}(t)$$

---

### B. Proceso de Diseño del Feedforward Dinámico (Torque Precalculado)
El término de **Feedforward ($\tau_{\text{ff}}$)** tiene la función de calcular de antemano el perfil nominal de torque que requiere el robot teórico para realizar el seguimiento exacto de la trayectoria planificada, reduciendo el esfuerzo del lazo cerrado.

1. **Hipótesis de Parámetros Nominales:** Se asume que el robot se comporta fielmente al modelo de cuerpo rígido de Euler-Lagrange, evaluándose el vector de torque nominal directamente sobre los perfiles de referencia planificados ($q_{\text{ref}}, \dot{q}_{\text{ref}}, \ddot{q}_{\text{ref}}$):
   $$\tau_{\text{ff}}(t) = M(q_{\text{ref}}) \ddot{q}_{\text{ref}} + C(q_{\text{ref}}, \dot{q}_{\text{ref}}) \dot{q}_{\text{ref}} + G(q_{\text{ref}}) + F(\dot{q}_{\text{ref}})$$
2. **Cálculo Numérico y Suavizado (MATLAB):** 
   - A partir de la cinemática inversa, se obtiene el vector discreto de ángulos articulares deseados $q_{\text{ref}}$ a la frecuencia de muestreo del control ($100\text{ Hz}$).
   - Para evitar discontinuidades numéricas en velocidad ($\dot{q}_{\text{ref}}$) y aceleración ($\ddot{q}_{\text{ref}}$), se calculan sus derivadas temporales mediante diferencias finitas y se procesan a través de filtros **Savitzky-Golay** (`sgolayfilt` de orden 3 y ventana de 21 muestras) en MATLAB.
   - En cada muestra $k$, se calculan las matrices dinámicas $M(q_{\text{ref},k})$, $C(q_{\text{ref},k}, \dot{q}_{\text{ref},k})$ e inyecciones no lineales de gravedad y fricción.
3. **Exportación a Flash:** Los perfiles calculados de $\tau_{\text{ff}1}$ y $\tau_{\text{ff}2}$ se compilan en arreglos estáticos en `trayectoria_trebol.h` bajo la directiva `PROGMEM` de Arduino para optimizar el consumo de memoria RAM de la ESP32.

---

### C. Proceso de Diseño y Linealización de la Dinámica del Error (PID)
Debido a que el robot real posee incertidumbre paramétrica, variaciones térmicas en motores y perturbaciones (como las holguras mecánicas de poleas y correa), el controlador en lazo cerrado PID debe compensar las desviaciones del efector final.

#### 1. Derivación del Modelo de Error
La ecuación física de movimiento de la planta real es:
$$M(q)\ddot{q} + C(q, \dot{q})\dot{q} + G(q) + F(\dot{q}) = \tau_{\text{cmd}}(t)$$
Sustituyendo la ley de control $\tau_{\text{cmd}}(t) = \tau_{\text{PID}}(t) + \tau_{\text{ff}}(t)$:
$$M(q)\ddot{q} + C(q, \dot{q})\dot{q} + G(q) + F(\dot{q}) = \tau_{\text{PID}}(t) + M(q_{\text{ref}}) \ddot{q}_{\text{ref}} + C(q_{\text{ref}}, \dot{q}_{\text{ref}}) \dot{q}_{\text{ref}} + G(q_{\text{ref}}) + F(\dot{q}_{\text{ref}})$$

Asumiendo que el Feedforward dinámico precalculado realiza una compensación nominal excelente del sistema y linealizando localmente alrededor de una inercia constante promedio del eslabón ($M(q) \approx M(q_{\text{ref}}) \approx J$), los términos dinámicos no lineales del lado izquierdo y derecho se aproximan mutuamente y se cancelan ($C(q,\dot{q})\dot{q} - C(q_{\text{ref}}, \dot{q}_{\text{ref}})\dot{q}_{\text{ref}} \approx 0$, etc.). 

Esto nos permite modelar la dinámica lineal de error para cada eje articular independiente:
$$J (\ddot{q}_{\text{ref}} - \ddot{q}) = \tau_{\text{PID}}(t)$$
Definiendo el error de seguimiento angular como $e(t) = q_{\text{ref}}(t) - q(t)$ (donde $\ddot{e} = \ddot{q}_{\text{ref}} - \ddot{q}$):
$$J \ddot{e}(t) = K_p e(t) + K_d \dot{e}(t) + K_i \int_{0}^{t} e(\tau) d\tau$$

#### 2. Ecuación Característica del Error en el Dominio de Laplace
Derivando respecto al tiempo en ambos miembros para eliminar la integral:
$$J \dddot{e}(t) + K_d \ddot{e}(t) + K_p \dot{e}(t) + K_i e(t) = 0$$
Dividiendo por el término de inercia $J$:
$$\dddot{e}(t) + \frac{K_d}{J} \ddot{e}(t) + \frac{K_p}{J} \dot{e}(t) + \frac{K_i}{J} e(t) = 0$$
Aplicando la transformada de Laplace bajo condiciones iniciales nulas, obtenemos el polinomio característico del sistema de lazo cerrado:
$$s^3 + \frac{K_d}{J} s^2 + \frac{K_p}{J} s + \frac{K_i}{J} = 0$$

#### 3. Sintonización Analítica mediante Asignación de Polos Críticos
Para asegurar que el error de seguimiento se extinga de la forma más rápida posible sin introducir oscilaciones perjudiciales ni sobreimpulsos, se asigna un **polo real triple** en el semiplano izquierdo de Laplace, correspondiente a la frecuencia natural de diseño del lazo cerrado $\omega_n$:
$$P(s) = (s + \omega_n)^3 = s^3 + 3\omega_n s^2 + 3\omega_n^2 s + \omega_n^3 = 0$$
Igualando término a término los coeficientes de las potencias de $s$:
1. Coeficiente $s^2$:
   $$\frac{K_d}{J_i} = 3\omega_n \quad \implies \quad K_{d,i} = 3 \omega_n J_i$$
2. Coeficiente $s^1$:
   $$\frac{K_p}{J_i} = 3\omega_n^2 \quad \implies \quad K_{p,i} = 3 \omega_n^2 J_i$$
3. Coeficiente $s^0$:
   $$\frac{K_i}{J_i} = \omega_n^3 \quad \implies \quad K_{i,i} = \omega_n^3 J_i$$

Donde $J_i$ es la inercia nominal del eslabón $i$.

---

### D. Sintonización Analítica e Implementación en el Firmware
En el robot físico real, la acción integral pura acoplada a una ganancia muy elevada ($K_{i,i} = \omega_n^3 J_i$) puede inducir ciclos límite y "chattering" violento debido a la fricción estática (zona muerta). 

Por lo tanto, la sintonización final se estructuró en dos etapas:
1. **Lazo PD de Rigidez y Amortiguamiento Crítico (Segundo Orden):** Se calcularon $K_{p,i}$ y $K_{d,i}$ usando la ecuación de segundo orden críticamente amortiguada con $\omega_n = 20.0 \text{ rad/s}$ en simulación para no saturar los motores y $\omega_n = 45.0 \text{ rad/s}$ en firmware para una respuesta ágil:
   $$K_{p,i} = \omega_n^2 J_i \quad \text{y} \quad K_{d,i} = 2\omega_n J_i$$
2. **Acción Integral Suavizada e Inyección Directa:** Se añadió de forma experimental una ganancia integral reducida ($K_{i1}=5.0$, $K_{i2}=3.0$) y se limitó por software el error integrado acumulado mediante una lógica de Clamping (anti-windup restringiendo la acción a un máximo de $\pm 300\text{ PWM}$), logrando el equilibrio óptimo entre eliminación de error de estado estable y estabilidad del manipulador.

* **Inercias nominales de diseño:**
  * $J_1 = M_{11,\text{nom}} \approx 0.0031434 \text{ kg}\cdot\text{m}^2$ (con $q_2 = -90^\circ$).
  * $J_2 = M_{22,\text{nom}} \approx 0.0010058 \text{ kg}\cdot\text{m}^2$.

* **Ganancias finales de lazo cerrado aplicadas en firmware:**

| Parámetro | Ganancia Proporcional ($K_p$) | Ganancia Derivativa ($K_d$) | Ganancia Integral ($K_i$) |
| :--- | :---: | :---: | :---: |
| **Eslabón 1 (Base)** | $6.3380 \text{ Nm/rad}$ | $0.2817 \text{ Nm}\cdot\text{s/rad}$ | $5.0 \text{ Nm/(rad}\cdot\text{s)}$ |
| **Eslabón 2 (Codo)** | $2.0250 \text{ Nm/rad}$ | $0.0900 \text{ Nm}\cdot\text{s/rad}$ | $3.0 \text{ Nm/(rad}\cdot\text{s)}$ |

---

### E. Justificación Analítica de las Ganancias de Control del Sistema Real
Para validar analíticamente que las ganancias inyectadas garantizan estabilidad y amortiguamiento crítico, evaluamos las raíces del polinomio característico de lazo cerrado:
$$P(s) = s^3 + a_2 s^2 + a_1 s + a_0 = s^3 + \frac{K_d}{J} s^2 + \frac{K_p}{J} s + \frac{K_i}{J} = 0$$

Utilizando los parámetros reales de inercia nominal ($J_1 \approx 0.0031434 \text{ kg}\cdot\text{m}^2$ y $J_2 \approx 0.0010058 \text{ kg}\cdot\text{m}^2$) y las ganancias de firmware, justificamos el comportamiento dinámico mediante análisis de polos:

#### 1. Análisis de Polos para el Eslabón 1 (Base)
Calculamos los coeficientes del polinomio:
* $a_2 = \frac{K_{d1}}{J_1} = \frac{0.2817}{0.0031434} \approx 89.62 \text{ rad/s}$
* $a_1 = \frac{K_{p1}}{J_1} = \frac{6.3380}{0.0031434} \approx 2016.29 \text{ (rad/s)}^2$
* $a_0 = \frac{K_{i1}}{J_1} = \frac{5.0}{0.0031434} \approx 1590.63 \text{ (rad/s)}^3$

Reemplazando en la ecuación característica:
$$P_1(s) = s^3 + 89.62 s^2 + 2016.29 s + 1590.63 = 0$$

Dado que el término integral ($a_0$) es menor en magnitud respecto a $a_1$, podemos aproximar el polinomio como la perturbación de un sistema de segundo orden con un polo real lento en $-p \approx -a_0/a_1$:
$$p \approx \frac{1590.63}{2016.29} \approx 0.789 \text{ rad/s}$$

Factorizando el polinomio original mediante la raíz real exacta en $s_1 = -0.791 \text{ rad/s}$, obtenemos:
$$P_1(s) \approx (s + 0.791)(s^2 + 88.83 s + 2010.9) = 0$$

Analizando la ecuación cuadrática dominante ($s^2 + 2\zeta_d \omega_d s + \omega_d^2 = 0$):
* **Frecuencia natural dominante:** $\omega_d = \sqrt{2010.9} \approx 44.84 \text{ rad/s}$ (cercana a la frecuencia de diseño nominal de $45 \text{ rad/s}$).
* **Amortiguamiento dominante:** $\zeta_d = \frac{88.83}{2 \cdot 44.84} \approx 0.99$ (es decir, amortiguamiento crítico prácticamente perfecto $\zeta \approx 1$).

Las raíces (polos) del Eslabón 1 se sitúan en:
* $s_1 = -0.79 \text{ rad/s}$ (polo real lento encargado de anular de manera suave el error estático sin oscilaciones).
* $s_{2,3} = -44.4 \pm 6.1j \text{ rad/s}$ (polos rápidos dominantes de lazo cerrado).

---

#### 2. Análisis de Polos para el Eslabón 2 (Codo)
Calculamos los coeficientes del polinomio:
* $a_2 = \frac{K_{d2}}{J_2} = \frac{0.0900}{0.0010058} \approx 89.48 \text{ rad/s}$
* $a_1 = \frac{K_{p2}}{J_2} = \frac{2.0250}{0.0010058} \approx 2013.32 \text{ (rad/s)}^2$
* $a_0 = \frac{K_{i2}}{J_2} = \frac{3.0}{0.0010058} \approx 2982.70 \text{ (rad/s)}^3$

Ecuación característica:
$$P_2(s) = s^3 + 89.48 s^2 + 2013.32 s + 2982.70 = 0$$

Aproximamos la raíz del término integral lento en $-p \approx -a_0/a_1$:
$$p \approx \frac{2982.70}{2013.32} \approx 1.48 \text{ rad/s}$$

Factorizando mediante la raíz real exacta en $s_1 = -1.492 \text{ rad/s}$, se obtiene:
$$P_2(s) \approx (s + 1.492)(s^2 + 87.99 s + 1999.1) = 0$$

Analizando la ecuación cuadrática dominante:
* **Frecuencia natural dominante:** $\omega_d = \sqrt{1999.1} \approx 44.71 \text{ rad/s}$.
* **Amortiguamiento dominante:** $\zeta_d = \frac{87.99}{2 \cdot 44.71} \approx 0.98$ (amortiguamiento crítico residual).

Las raíces (polos) del Eslabón 2 se sitúan en:
* $s_1 = -1.49 \text{ rad/s}$ (polo real para la corrección integral, constante de tiempo de $\tau_I = 0.67\text{ s}$).
* $s_{2,3} = -44.0 \pm 9.2j \text{ rad/s}$ (polos dominantes de respuesta transitoria).

#### Conclusión del Análisis Analítico
Ambos análisis demuestran que las ganancias sintonizadas en firmware están plenamente justificadas bajo un **criterio de asignación de polos dominantes críticamente amortiguados** ($\zeta_d \ge 0.98$, $\omega_d \approx 45 \text{ rad/s}$), asegurando que la acción integral inyectada actúe como un filtro lento de error estático ($\tau_I \approx 0.67\text{ s} - 1.26\text{ s}$) sin poner en riesgo el comportamiento transitorio y la estabilidad del servomecanismo real.

---

### F. Justificación del Desempeño Superior: Comparativa de P, PD y PID + Feedforward
Para justificar el cumplimiento del requerimiento de **mayor desempeño frente a un control Proporcional (P) o Proporcional-Derivativo (PD) básico**, se realiza la siguiente comparativa analítica y física:

#### 1. Limitaciones del Control Proporcional (P) Puro
En un manipulador que opera en el **plano vertical**, la fuerza de gravedad $G(q)$ actúa como una perturbación persistente no lineal sobre las articulaciones. 
- Bajo un control P puro, el torque generado es $\tau = K_p e(t)$.
- En estado estable, para mantener el brazo suspendido, se requiere que la ley de control iguale la gravedad: $\tau_{ss} = K_p e_{ss} = G(q_{ss})$.
- Esto impone un **error de estado estable permanente e inevitable**:
  $$e_{ss}(t) = \frac{G(q(t))}{K_p}$$
- Dado que la gravedad $G(q)$ varía continuamente según la postura del brazo, el error $e_{ss}$ cambia a lo largo de la trayectoria. Si se intenta disminuir aumentando masivamente $K_p$, el sistema reduce drásticamente su amortiguamiento, induciendo sobrepicos severos, oscilaciones violentas, saturación de los motores o inestabilidad.
- **Resultado:** El seguimiento de trayectoria con control P puro falla por completo.

#### 2. Limitaciones del Control Proporcional-Derivativo (PD) con Feedforward
El control PD añade amortiguamiento activo mediante el término derivativo, permitiendo ganancias $K_p$ más altas, y el término de Feedforward compensa teóricamente el peso gravitatorio. Sin embargo, en el robot real se presentan fenómenos no lineales no modelados como:
- **Fricción estática y de Coulomb (Zona Muerta):** La fricción Coulomb actúa como un par resistente constante $C_i \operatorname{sgn}(\dot{q}_i)$.
- Al detenerse el robot en una postura o al intentar realizar movimientos muy lentos, el motor experimenta una zona muerta de fricción. Si el error es pequeño, el torque del lazo PD es inferior al umbral de fricción y el robot se detiene antes de alcanzar el objetivo, generando una banda muerta de error persistente:
  $$|e_{ss}| \le \frac{C_i}{K_p}$$
  Para nuestro robot, con umbrales de fricción física altos ($C_{\text{pwm}1}=577\text{ PWM}$ y $C_{\text{pwm}2}=135\text{ PWM}$), esta banda muerta degrada considerablemente la precisión del trazo de trébol.

#### 3. Desempeño Superior del Control PID + Feedforward
El término **Integral (I)** acumula el error en el tiempo de forma continua:
$$\tau_{\text{I}}(t) = K_i \int_{0}^{t} e(\tau) d\tau$$
- Aunque la desviación instantánea se encuentre dentro de la banda muerta de fricción ($|e| < C_i/K_p$), el integrador acumula de forma constante esta pequeña desviación a lo largo del tiempo.
- Consecuentemente, el torque acumulado se incrementa de forma monótona hasta **superar la barrera de fricción estática o Coulomb**.
- Una
---

## 8. Modelado en Espacio de Estados y Planta Ampliada

En el diseño de sistemas de control modernos, la representación en el espacio de estados proporciona una estructura robusta para modelar la dinámica y diseñar controladores mediante asignación de polos. Para este servomecanismo, se adopta un enfoque de diseño desacoplado por articulación, asumiendo que los efectos dinámicos acoplados no lineales (gravedad y Coriolis) y no lineales estáticos (fricción de Coulomb) son compensados por el bucle de precalculado (Feedforward) y compensación activa. 

Esto nos permite modelar cada articulación $i$ ($i=1$ para la base y $i=2$ para el codo) como un sistema lineal independiente de segundo orden en posición.

### A. Espacio de Estados en Lazo Abierto
A partir de la función de transferencia experimental obtenida para la velocidad angular en lazo abierto (Sección 6.D):
$$G_{\text{pwm}, i}(s) = \frac{\Omega_i(s)}{U_{\text{pwm}, i}(s)} = \frac{K_{v, i}}{\tau_i s + 1}$$

Dado que la variable de interés principal para el seguimiento de la trayectoria es la posición angular $q_i(t)$, se integra el comportamiento de la velocidad, resultando en la función de transferencia de posición en lazo abierto:
$$P_i(s) = \frac{Q_i(s)}{U_{\text{pwm}, i}(s)} = \frac{1}{s} G_{\text{pwm}, i}(s) = \frac{K_{v, i}}{s(\tau_i s + 1)} = \frac{K_{v, i}}{\tau_i s^2 + s}$$

La ecuación diferencial lineal asociada es:
$$\tau_i \ddot{q}_i(t) + \dot{q}_i(t) = K_{v, i} u_{\text{pwm}, i}(t) \quad \implies \quad \ddot{q}_i(t) = -\frac{1}{\tau_i} \dot{q}_i(t) + \frac{K_{v, i}}{\tau_i} u_{\text{pwm}, i}(t)$$

Definiendo el vector de estado como $x_i(t) = \begin{bmatrix} q_i(t) \\ \dot{q}_i(t) \end{bmatrix}$ y la entrada como $u_{\text{pwm}, i}(t)$, obtenemos el modelo en espacio de estados en lazo abierto:
$$\dot{x}_i(t) = A_i x_i(t) + B_i u_{\text{pwm}, i}(t)$$
$$y_i(t) = C_i x_i(t)$$

Donde las matrices de estado y entrada son:
$$A_i = \begin{bmatrix} 0 & 1 \\ 0 & -\frac{1}{\tau_i} \end{bmatrix}, \quad B_i = \begin{bmatrix} 0 \\ \frac{K_{v, i}}{\tau_i} \end{bmatrix}, \quad C_i = \begin{bmatrix} 1 & 0 \end{bmatrix}$$

Sustituyendo los parámetros numéricos identificados experimentalmente:
* **Articulación 1 (Base):** $K_{v, 1} = 0.00768 \text{ rad/(s}\cdot\text{PWM)}$, $\tau_1 = 0.0797 \text{ s}$.
  $$A_1 = \begin{bmatrix} 0 & 1 \\ 0 & -12.547 \end{bmatrix}, \quad B_1 = \begin{bmatrix} 0 \\ 0.09636 \end{bmatrix}, \quad C_1 = \begin{bmatrix} 1 & 0 \end{bmatrix}$$

* **Articulación 2 (Codo):** $K_{v, 2} = 0.00305 \text{ rad/(s}\cdot\text{PWM)}$, $\tau_2 = 0.0073 \text{ s}$.
  $$A_2 = \begin{bmatrix} 0 & 1 \\ 0 & -136.986 \end{bmatrix}, \quad B_2 = \begin{bmatrix} 0 \\ 0.4178 \end{bmatrix}, \quad C_2 = \begin{bmatrix} 1 & 0 \end{bmatrix}$$

---

### B. Formulación de la Planta Ampliada (Augmented Plant)
Para garantizar un error de seguimiento nulo en estado estacionario ante la presencia de perturbaciones externas constantes o de variación lenta (como la fricción de Coulomb residual o desviaciones gravitacionales no modeladas), se introduce un estado integrador del error de seguimiento cartesiano/articular.

El estado del integrador se define como:
$$x_{\text{int}, i}(t) = \int_{0}^{t} e_i(\tau) d\tau = \int_{0}^{t} \left( q_{\text{ref}, i}(\tau) - q_i(\tau) \right) d\tau$$

Por ende, su derivada temporal es simplemente la señal de error de posición:
$$\dot{x}_{\text{int}, i}(t) = q_{\text{ref}, i}(t) - q_i(t)$$

Definiendo el vector de estado ampliado del sistema como $X_{\text{aug}, i}(t) = \begin{bmatrix} q_i(t) \\ \dot{q}_i(t) \\ x_{\text{int}, i}(t) \end{bmatrix}$, combinamos las dinámicas del lazo abierto y del integrador para conformar la **Planta Ampliada**:
$$\dot{X}_{\text{aug}, i}(t) = A_{\text{aug}, i} X_{\text{aug}, i}(t) + B_{\text{aug}, i} u_{\text{pwm}, i}(t) + B_{\text{ref}, i} q_{\text{ref}, i}(t)$$

Donde las matrices correspondientes a la planta ampliada son:
$$A_{\text{aug}, i} = \begin{bmatrix} 0 & 1 & 0 \\ 0 & -\frac{1}{\tau_i} & 0 \\ -1 & 0 & 0 \end{bmatrix}, \quad B_{\text{aug}, i} = \begin{bmatrix} 0 \\ \frac{K_{v, i}}{\tau_i} \\ 0 \end{bmatrix}, \quad B_{\text{ref}, i} = \begin{bmatrix} 0 \\ 0 \\ 1 \end{bmatrix}$$

Reemplazando los valores numéricos correspondientes, obtenemos las matrices del modelo ampliado de cada subsistema:
* **Eslabón 1 (Base):**
  $$A_{\text{aug}, 1} = \begin{bmatrix} 0 & 1 & 0 \\ 0 & -12.547 & 0 \\ -1 & 0 & 0 \end{bmatrix}, \quad B_{\text{aug}, 1} = \begin{bmatrix} 0 \\ 0.09636 \\ 0 \end{bmatrix}, \quad B_{\text{ref}, 1} = \begin{bmatrix} 0 \\ 0 \\ 1 \end{bmatrix}$$

* **Eslabón 2 (Codo):**
  $$A_{\text{aug}, 2} = \begin{bmatrix} 0 & 1 & 0 \\ 0 & -136.986 & 0 \\ -1 & 0 & 0 \end{bmatrix}, \quad B_{\text{aug}, 2} = \begin{bmatrix} 0 \\ 0.4178 \\ 0 \end{bmatrix}, \quad B_{\text{ref}, 2} = \begin{bmatrix} 0 \\ 0 \\ 1 \end{bmatrix}$$

---

### C. Control por Realimentación de Estado en la Planta Ampliada
La ley de control por realimentación del estado ampliado se define como:
$$u_{\text{pwm}, i}(t) = -K_{\text{aug}, i} X_{\text{aug}, i}(t) + K_{\text{ff}, i} \begin{bmatrix} q_{\text{ref}, i}(t) \\ \dot{q}_{\text{ref}, i}(t) \end{bmatrix}$$

Donde el vector de ganancias del estado realimentado es $K_{\text{aug}, i} = \begin{bmatrix} K_{1, i} & K_{2, i} & K_{3, i} \end{bmatrix}$. 

Para lograr que la realimentación de estados actúe directamente sobre el error de seguimiento (en lugar de solo lazo de regulación a cero) y sea homóloga a un controlador PID industrial, se realiza la siguiente asignación de ganancias:
* $K_{1, i} = -K_{p, \text{pwm}, i}$ (Ganancia Proporcional en unidades de PWM/rad)
* $K_{2, i} = -K_{d, \text{pwm}, i}$ (Ganancia Derivativa en unidades de PWM/(rad/s))
* $K_{3, i} = K_{i, \text{pwm}, i}$ (Ganancia Integral en unidades de PWM/(rad·s))

Al elegir el término de feedforward como $K_{\text{ff}, i} = \begin{bmatrix} K_{p, \text{pwm}, i} & K_{d, \text{pwm}, i} \end{bmatrix}$, la ley de control final se expresa como:
$$u_{\text{pwm}, i}(t) = K_{p, \text{pwm}, i} \left( q_{\text{ref}, i}(t) - q_i(t) \right) + K_{d, \text{pwm}, i} \left( \dot{q}_{\text{ref}, i}(t) - \dot{q}_i(t) \right) + K_{i, \text{pwm}, i} x_{\text{int}, i}(t)$$

La cual es la **estructura clásica de un regulador PID linealizado**.

#### Conversión de Ganancias Físicas a Ganancias en PWM
Las ganancias sintonizadas en unidades de torque físico ($\text{Nm}$, $\text{Nm}\cdot\text{s/rad}$, $\text{Nm/(rad}\cdot\text{s)}$) se convierten a unidades de PWM del firmware mediante la multiplicación por la constante experimental de escala $K_{\text{NM\_TO\_PWM}, i}$:
$$K_{p, \text{pwm}, i} = K_{p, i} \cdot K_{\text{NM\_TO\_PWM}, i}$$
$$K_{d, \text{pwm}, i} = K_{d, i} \cdot K_{\text{NM\_TO\_PWM}, i}$$
$$K_{i, \text{pwm}, i} = K_{i, i} \cdot K_{\text{NM\_TO\_PWM}, i}$$

Esto resulta en los siguientes vectores de ganancia del estado ampliado para cada articulación:

| Parámetro | $K_{p, \text{pwm}}$ (PWM/rad) | $K_{d, \text{pwm}}$ (PWM/(rad/s)) | $K_{i, \text{pwm}}$ (PWM/(rad·s)) | Vector $K_{\text{aug}, i}$ final |
| :--- | :---: | :---: | :---: | :--- |
| **Eslabón 1 (Base)** | $20919.61$ | $929.80$ | $16503.32$ | $\begin{bmatrix} -20919.61 & -929.80 & 16503.32 \end{bmatrix}$ |
| **Eslabón 2 (Codo)** | $4844.72$ | $215.32$ | $7177.37$ | $\begin{bmatrix} -4844.72 & -215.32 & 7177.37 \end{bmatrix}$ |

---

### D. Diagrama de Bloques en Espacio de Estados de la Planta Ampliada

El siguiente diagrama ilustra la realimentación de estados ampliada con la inclusión del integrador en lazo cerrado para cada articulación del robot:

```mermaid
graph LR
    classDef block fill:#f5f7fa,stroke:#34495e,stroke-width:2px,color:#2c3e50;
    classDef sum fill:#e74c3c,stroke:#c0392b,stroke-width:2px,color:#fff;
    classDef state fill:#2ecc71,stroke:#27ae60,stroke-width:2px,color:#fff;
    classDef io fill:#3498db,stroke:#2980b9,stroke-width:2px,color:#fff;

    Qref["q_ref (Posición Ref)"]:::io --> |"+"| SumErr((+)):::sum
    
    subgraph Planta Ampliada (Augmented Plant)
        SumErr --> |"e(t)"| Integrator["Integrador: ∫ dt"]:::block
        Integrator --> |"x_int"| StateVec["Vector de Estado Ampliado: X_aug"]:::state
        
        SubOpenLoop["Subsistema de la Articulación en Lazo Abierto"]:::block
        SubOpenLoop --> |"q(t)"| StateVec
        SubOpenLoop --> |"qd(t)"| StateVec
    end

    StateVec --> |"X_aug = [q; qd; x_int]"| GainK["Ganancia de Control: K_aug"]:::block
    
    Qref_dot["qd_ref (Velocidad Ref)"]:::io --> |"+"| SumFF((+)):::sum
    Qref --> |"+"| SumFF
    SumFF --> |"Feedforward"| GainFF["Ganancias FF"]:::block
    
    GainK --> |"-"| SumControl((+)):::sum
    GainFF --> |"+"| SumControl
    
    SumControl --> |"u_pwm"| SubOpenLoop
    SubOpenLoop --> |"-"| SumErr
```

---

### E. Dinámica en Lazo Cerrado y Justificación Física de la Estabilidad
Sustituyendo la ley de realimentación de estados en el modelo de la planta ampliada, la matriz del sistema en lazo cerrado $A_{\text{cl}, i}$ es:
$$A_{\text{cl}, i} = A_{\text{aug}, i} - B_{\text{aug}, i} K_{\text{aug}, i}$$
$$A_{\text{cl}, i} = \begin{bmatrix} 0 & 1 & 0 \\ -\frac{K_{v,i}}{\tau_i} K_{p, \text{pwm}, i} & -\frac{1}{\tau_i} - \frac{K_{v,i}}{\tau_i} K_{d, \text{pwm}, i} & \frac{K_{v,i}}{\tau_i} K_{i, \text{pwm}, i} \\ -1 & 0 & 0 \end{bmatrix}$$

El polinomio característico de lazo cerrado obtenido mediante $\det(sI - A_{\text{cl}, i}) = 0$ está dado por:
$$P_{\text{cl}, i}(s) = s^3 + \left( \frac{1}{\tau_i} + \frac{K_{v,i}}{\tau_i} K_{d, \text{pwm}, i} \right) s^2 + \left( \frac{K_{v,i}}{\tau_i} K_{p, \text{pwm}, i} \right) s + \frac{K_{v,i}}{\tau_i} K_{i, \text{pwm}, i} = 0$$

Al sustituir las equivalencias físicas de la caracterización experimental ($\tau_i = J_i / B_i$ y $K_{v, i} = 1 / (B_i K_{\text{NM\_TO\_PWM}, i})$), se demuestra que los coeficientes del polinomio se simplifican exactamente a:
$$P_{\text{cl}, i}(s) = s^3 + \left( \frac{B_i + K_{d, i}}{J_i} \right) s^2 + \left( \frac{K_{p, i}}{J_i} \right) s + \frac{K_{i, i}}{J_i} = 0$$

#### Análisis de Polos Reales (Efecto del Amortiguamiento Viscoso Físico)
Esta formulación matemática revela un aspecto fundamental del control físico real: el término de amortiguamiento viscoso del motor ($B_i$) se suma directamente a la ganancia derivativa activa ($K_{d, i}$), incrementando sustancialmente el coeficiente del término $s^2$ (amortiguamiento neto del lazo cerrado).

Al evaluar numéricamente las raíces del polinomio característico para cada eslabón con sus ganancias y parámetros físicos reales, se obtienen los siguientes polos del lazo cerrado:

1. **Eslabón 1 (Base):**
   * Polinomio característico: $s^3 + 102.16 s^2 + 2016.29 s + 1590.63 = 0$
   * Raíces (polos):
     * $s_1 = -0.82 \text{ rad/s}$ (Polo integrador lento para eliminación suave del error permanente)
     * $s_2 = -25.5 \text{ rad/s}$ (Polo rápido dominante de posicionamiento)
     * $s_3 = -75.9 \text{ rad/s}$ (Polo de alta estabilidad transitoria)
   * **Comportamiento:** Completamente sobreamortiguado ($\zeta > 1$). La fricción viscosa física $B_1$ desplaza los polos del sistema original críticamente amortiguado ($\omega_n=45$) hacia ubicaciones puramente reales y estables, eliminando toda oscilación transitoria en la base.

2. **Eslabón 2 (Codo):**
   * Polinomio característico: $s^3 + 225.89 s^2 + 2013.32 s + 2982.70 = 0$
   * Raíces (polos):
     * $s_1 = -1.87 \text{ rad/s}$ (Polo integrador rápido, constante de tiempo de $0.53\text{ s}$)
     * $s_2 = -7.36 \text{ rad/s}$ (Polo transitorio intermedio)
     * $s_3 = -216.66 \text{ rad/s}$ (Polo extremadamente rápido por alto amortiguamiento de la relación de reducción)
   * **Comportamiento:** Fuertemente sobreamortiguado. Debido al alto valor de fricción viscosa en la transmisión de polea/correa del codo, el sistema adquiere una inmensa estabilidad y robustez contra vibraciones mecánicas y rebotes ante los cambios rápidos de trayectoria.

Este modelado y análisis demuestran formalmente que la planta ampliada se encuentra en una configuración de estabilidad absoluta, en donde el amortiguamiento pasivo del hardware físico complementa de forma ideal la rigidez electrónica inyectada por el firmware.

---

## 9. Implementación de Hardware y Firmware en la ESP32

El firmware desarrollado en [main.cpp](file:///c:/Users/jesus/OneDrive/Escritorio/2026-1Jesus/Servos/Proyecto_Academico/Codigo/Codigo_ESP32/src/main.cpp) utiliza el sistema operativo de tiempo real **FreeRTOS** para paralelizar de forma determinista el procesamiento en los dos núcleos físicos del microcontrolador.

### A. Distribución Multihilo
* **Núcleo 0 (Core 0 - Tarea de Lectura Asíncrona):** 
  * Ejecuta `TareaLecturaAltaVelocidad` con muestreo rápido.
  * Lee los acumuladores de pulsos de interrupciones externas (modos de cuadratura 4X).
  * **Fórmula de Desacoplamiento Mecánico de la Correa:** Debido a que el motor 2 está montado en la base, cuando la articulación 1 gira, arrastra físicamente la correa de la articulación 2. Este acoplamiento se corrige instantáneamente en el microcontrolador:
    $$q_{1,\text{real}} = \theta_1$$
    $$q_{2,\text{real}} = \left(\theta_2 \cdot \frac{16.0}{20.0}\right) - \theta_1$$
  * **Filtro Digital:** La velocidad se estima numéricamente y se pasa por un filtro Pasa-Bajas digital de primer orden con coeficiente de suavizado $\alpha = 0.20$ para suprimir el ruido de cuantización del encoder.
* **Núcleo 1 (Core 1 - Tarea de Control Determinista a 100 Hz):**
  * Ejecuta `TareaControlPID` cada **$10 \text{ ms}$** fijos sincronizada mediante temporizadores de hardware (`vTaskDelayUntil`).
  * Realiza el cálculo del lazo cerrado de posición y velocidad.

### B. Sistemas de Seguridad Física
1. **Mutex (`xMutexVariables`):** El intercambio de variables de estado de movimiento (`q1`, `q2`, `qd1`, `qd2`) entre el Núcleo 0 y el Núcleo 1 está protegido por un semáforo de exclusión mutua para impedir la corrupción de memoria.
2. **Límite de Seguridad del 90% (Protección del Puente H):** Se restringe la salida de control a un máximo de **$\pm 920$ cuentas de PWM** (sobre un máximo de $1023$ de la resolución de 10 bits) para evitar recalentamiento en los transistores de potencia de los drivers L298N e IBT-2.
3. **Frenado Dinámico Activo:** Cuando ocurre una parada de emergencia (tecla 'X') o al finalizar la trayectoria, el puente H aplica cortocircuito dinámico a los bornes de los motores inyectando el valor máximo de PWM (1023) en ambos canales de dirección (`IN1=HIGH, IN2=HIGH` para L298N; `RPWM=1023, LPWM=1023` para IBT-2). Esto detiene en seco mecánicamente al manipulador y evita que colapse por la gravedad vertical.
4. **Anti-Windup por Clamping:** El término integral se satura dinámicamente de forma analítica para que no exceda una contribución máxima de $\pm 300$ cuentas de PWM, eliminando sobreimpulsos inestables al arrancar el manipulador.
5. **Detector de Desviación Crítica:** Si el error angular instantáneo de cualquiera de los eslabones supera los $20^\circ$, o si el brazo de la base sale del rango físico seguro de $[ -5^\circ, 155^\circ ]$, el firmware apaga el tracking y clava frenos activos inmediatamente.

---

## 10. Estructura del Repositorio y Scripts de MATLAB

El flujo de diseño, verificación y ejecución interactiva se realiza mediante los siguientes componentes:

### A. Scripts Principales en MATLAB (Raíz)
* **[setup_proyecto_2R_v2.m](file:///c:/Users/jesus/OneDrive/Escritorio/2026-1Jesus/Servos/Proyecto_Academico/Codigo/setup_proyecto_2R_v2.m):** Planificador y configurador. Carga constantes físicas, genera el trébol, computa la cinemática inversa codo abajo, diseña las fases de aproximación/retorno quínticas y realiza el escalamiento temporal por curvatura. Exporta los datos a `parametros_proyecto_2R_v3.mat`.
* **[simulacion_dinamica_2R.m](file:///c:/Users/jesus/OneDrive/Escritorio/2026-1Jesus/Servos/Proyecto_Academico/Codigo/simulacion_dinamica_2R.m):** Simulador dinámico del robot 2R a 100 Hz. Integra el lazo cerrado, calcula el torque de feedforward analítico nominal e introduce perturbaciones y cuantización de sensores reales. Exporta el código C++ final de la trayectoria al archivo [trayectoria_trebol.h](file:///c:/Users/jesus/OneDrive/Escritorio/2026-1Jesus/Servos/Proyecto_Academico/Codigo/Codigo_ESP32/src/trayectoria_trebol.h) usando variables tipo `PROGMEM` optimizadas para la memoria Flash del ESP32.
* **[simulacion_visual_2R.m](file:///c:/Users/jesus/OneDrive/Escritorio/2026-1Jesus/Servos/Proyecto_Academico/Codigo/simulacion_visual_2R.m):** Interfaz gráfica premium interactiva (GUI) para inspeccionar la simulación. Incluye botones de Play/Pausa, reinicio, velocidad de reproducción ajustable (0.1x a 5.0x) y un slider temporal (Scrubbing) para inspeccionar cuadro a cuadro posiciones, torques, errores cartesianos e inercia del manipulador.
* **[real_vs_sim.m](file:///c:/Users/jesus/OneDrive/Escritorio/2026-1Jesus/Servos/Proyecto_Academico/Codigo/real_vs_sim.m):** Analizador comparativo. Carga los datos teóricos del archivo de cabecera `.h` y los compara con los datos reales grabados del terminal Serial (`datos_reales.txt`). Calcula las métricas de RMSE cartesiano en milímetros y de error angular.

### B. Análisis Avanzado de Capacidad de los Actuadores
El simulador dinámico realiza un análisis predictivo de saturación e inercia:
1. **Inercia Reflejada Instantánea:** Evalúa el impacto de la reducción en los motores considerando la matriz de inercia y los acoples:
   $$J_{\text{ref}, i}(q) = \frac{M_{ii}(q)}{N_i^2} + J_{\text{motor}} + J_{\text{polea}}$$
2. **Torque Dinámico Límite (Curva Velocidad-Torque):** Modifica el torque disponible del motor restando la fuerza contraelectromotriz debida a la velocidad de giro:
   $$\tau_{\text{disponible}, i}(t) = \max\left(0, \tau_{\text{stall}, i} \cdot \left(1 - \frac{|\omega_{\text{motor}, i}(t)|}{\omega_{\text{no-load}, i}}\right)\right)$$
3. **Carga Operativa de Torque (%):**
   $$\text{Carga Operativa (\%)} = 100 \cdot \frac{|\tau_{\text{cmd}, i}(t)|}{\tau_{\text{disponible}, i}(t)}$$
4. **Índice de Maniobrabilidad Cinemática (Yoshikawa):** Mide la capacidad del manipulador para alterar su velocidad cartesiana. Se calcula a partir del determinante del Jacobiano del manipulador:
   $$w(q) = \sqrt{\det\left(J_m(q) J_m^T(q)\right)} = l_1 l_2 |\sin(q_2)|$$
   Si este índice cae cerca del $0\%$, el manipulador se encuentra en peligro de singularidad incontrolable (replegado o completamente extendido).

---

## 11. Guía de Ejecución y Puesta en Marcha

Para reproducir el comportamiento en simulación y hardware físico, siga el siguiente flujo de trabajo:

1. **Planificación de Trayectoria (MATLAB):** Ejecute el script [setup_proyecto_2R_v2.m](file:///c:/Users/jesus/OneDrive/Escritorio/2026-1Jesus/Servos/Proyecto_Academico/Codigo/setup_proyecto_2R_v2.m) para verificar que el trébol y las aproximaciones se encuentran en la zona segura de trabajo.
2. **Simulación Dinámica y Exportación:** Ejecute [simulacion_dinamica_2R.m](file:///c:/Users/jesus/OneDrive/Escritorio/2026-1Jesus/Servos/Proyecto_Academico/Codigo/simulacion_dinamica_2R.m) para sintonizar las ganancias de lazo cerrado, verificar que los motores no se saturan y escribir el archivo `trayectoria_trebol.h` en la carpeta `src` de la ESP32.
3. **Visualización Gráfica:** Utilice [simulacion_visual_2R.m](file:///c:/Users/jesus/OneDrive/Escritorio/2026-1Jesus/Servos/Proyecto_Academico/Codigo/simulacion_visual_2R.m) para revisar en detalle el comportamiento esperado.
4. **Compilación y Carga de Firmware:** Abra el proyecto localizado en la carpeta [Codigo_ESP32](file:///c:/Users/jesus/OneDrive/Escritorio/2026-1Jesus/Servos/Proyecto_Academico/Codigo/Codigo_ESP32) usando VS Code y PlatformIO. Conecte la placa ESP32 por USB, compile y suba el programa (`main.cpp`).
5. **Calibración y Control Físico:** Abra el monitor serial a 115200 baudios. Use las teclas `Q/A` para mover el Eslabón 1 y `W/S` para el Eslabón 2 de manera manual (JOG) hasta poner el robot en posición horizontal de partida. Use la tecla `H` para resetear a cero los contadores de encoders.
6. **Seguimiento Automático:** Presione la tecla `T` en el monitor serial para arrancar la trayectoria del trébol. Si detecta alguna anomalía, presione la tecla `X` para aplicar el freno dinámico inmediato.
7. **Comparativa Teórico-Real:** Copie los logs de salida del terminal serial, péguelos en el archivo `datos_reales.txt` y corra [real_vs_sim.m](file:///c:/Users/jesus/OneDrive/Escritorio/2026-1Jesus/Servos/Proyecto_Academico/Codigo/real_vs_sim.m) en MATLAB para evaluar el RMSE de seguimiento físico.

---

## 12. Estructura Propuesta de Diapositivas para la Presentación
*(Puedes copiar y pegar este bloque en un LLM o herramienta de diapositivas automáticas como Gamma para generar la presentación de 20 minutos requerida por la materia)*

```markdown
PROMPT DE GENERACIÓN DE PRESENTACIÓN:
Crea una presentación de diapositivas académica y profesional sobre el proyecto "Mecanismo 2R de movimiento controlado en plano vertical" para la materia de Servomecanismos. La presentación debe durar 20 minutos y seguir esta estructura detallada basada en la documentación técnica provista:

- DIAPOSITIVA 1: Portada del Proyecto
  * Título: Control de Trayectoria en Plano Vertical para Manipulador Planar 2R
  * Subtítulo: Proyecto Final de Servomecanismos v2026-1S
  * Integrantes y Afiliación: Universidad Nacional de Colombia (Ingeniería Mecatrónica).
  * Profesor Facilitador: Victor Hugo Grisales Palacio.

- DIAPOSITIVA 2: Introducción y Objetivos
  * Contexto: Diseño, simulación y puesta en marcha física de un robot planar 2R de 2 grados de libertad.
  * Desafío: Seguimiento de trayectoria de trébol de 4 pétalos en plano vertical bajo el efecto directo de la gravedad.
  * Objetivos clave: Movimiento con velocidad constante, transiciones suaves (aproximación y retorno a Home) y modelado dinámico experimental completo.

- DIAPOSITIVA 3: Arquitectura Mecánica y Parámetros
  * Configuración Física: Articulación 1 con acople directo a motorreductor DC en la base. Articulación 2 transmitida remotamente mediante polea y correa síncrona 16:20 para reducir masa del codo.
  * Datos Técnicos Clave: Longitudes (19.5 cm, 26 cm), masas derivadas de CAD, y relaciones de reducción mecánicas elevadas (218:1 y 270:1). Encoders de alta resolución (9052 y 16000 PPR en cuadratura 4X).

- DIAPOSITIVA 4: Cinemática Directa e Inversa (Codo Abajo)
  * Cinemática Directa: Ecuaciones cartesianas de posición del efector final.
  * Cinemática Inversa Analítica: Solución matemática forzada a configuración "codo abajo" (q2 <= 0) para evitar colisiones y singularidades.
  * Zona Segura: Offset de la trayectoria al cuadrante positivo (X > 0, Y > 0) para garantizar que todo el trébol sea alcanzable y seguro.

- DIAPOSITIVA 5: Planificación de Trayectoria y Transiciones Suaves
  * Trébol de 4 Hojas: Ecuación de rosa polar desplazada (r = a + b*cos(4*theta)) con relación a=3b para suavizar la curvatura interna y reducir aceleraciones extremas.
  * Transición con Polinomio Quíntico (Orden 5): Fases de aproximación (Home a Trébol) y retorno (Trébol a Home) garantizando velocidad y aceleración nulas en los extremos.
  * Ajustabilidad: Soporte interactivo en simulación para escala variable (0.8 a 1.25) y rotación (+/- 45 grados).

- DIAPOSITIVA 6: Escalamiento Temporal por Curvatura Local
  * El Problema: El robot redondea los vértices internos del trébol si la velocidad lineal se mantiene constante debido a las aceleraciones infinitas en los giros.
  * La Solución: Cálculo de la curvatura geométrica local y desaceleración dinámica (hasta un 25% de la velocidad nominal) en las zonas de mayor curvatura. Re-escalamiento temporal para mantener la velocidad promedio nominal exacta (de 1 a 10 cm/s).

- DIAPOSITIVA 7: Modelado Dinámico Completo (Euler-Lagrange)
  * Ecuación Matricial de Movimiento: Matrices de Inercia M(q), Coriolis C(q, dq), Gravedad en plano vertical G(q) y fricción articular no lineal F(dq).
  * Fricción Modelada: Viscosa + Coulomb suavizada con tanh para simulación de la planta a paso fijo.
  * Importancia: El modelo dinámico provee la base para el cálculo del torque precalculado (Feedforward).

- DIAPOSITIVA 8: Caracterización Experimental de Actuadores
  * Experimento 1 (Umbral de fricción): Búsqueda gruesa y fina de la zona muerta de PWM. Resultados: M1 = 577 PWM, M2 = 135 PWM.
  * Experimento 2 (Fricción Viscosa): Mínimos cuadrados sobre perfiles estables de velocidad terminal. Coeficientes viscosos en cuentas PWM.
  * Experimento 3 (Gravedad y Mapeo de Torque a PWM): Prueba de la balanza de gravedad física para obtener constantes de conversión de unidades (PWM/Nm). Resultados: K1 = 3300.6, K2 = 2392.4.

- DIAPOSITIVA 9: Arquitectura de Control por Torque Precalculado y Justificación Analítica
  * Lazo Cerrado: Estructura híbrida Feedforward nominal (modelo de Euler-Lagrange) + Realimentación PID + Gravedad activa.
  * Por qué PID supera a P y PD: Justificación analítica de la eliminación del error estático permanente provocado por la gravedad vertical ($e_{ss} = G(q)/K_p$ en lazo P) y la fricción de Coulomb/zona muerta ($|e_{ss}| \le C_i/K_p$ en lazo PD). La acción integral acumula la desviación hasta vencer la fricción, guiando el error a cero.
  * Sintonización y Polos: Demostración mediante Laplace de la estabilidad y respuesta críticamente amortiguada (polos complejos dominantes con $\zeta_d \ge 0.98$ a $\omega_d \approx 45\text{ rad/s}$ y un polo real integrador lento que corrige el error estático sin sobrepicos).
  * Ganancias Finales: Eslabón 1 (Kp=6.338, Kd=0.2817, Ki=5.0) y Eslabón 2 (Kp=2.025, Kd=0.090, Ki=3.0).

- DIAPOSITIVA 10: Modelado en Espacio de Estados y Planta Ampliada
  * Representación de Estado: Vector de estado local x_i = [q_i; qd_i]. Matrices de estado en lazo abierto.
  * Planta Ampliada (Augmented Plant): Inserción del estado integrador x_int = integral(e_i dt) para anulación absoluta de error estático por perturbaciones (gravedad y fricción).
  * Equivalencia con PID: El control por realimentación de estado en la planta ampliada es matemáticamente homólogo a la acción PID.
  * Análisis de Polos y Estabilidad: Demostración de sobreamortiguamiento real (raíces reales y negativas) gracias al coeficiente de amortiguamiento viscoso físico B_i.

- DIAPOSITIVA 11: Firmware Multihilo y Sistemas de Seguridad (ESP32)
  * Estructura FreeRTOS: Core 0 dedicado a lectura de encoders, desacople cinemático de correa (16:20) y filtrado digital pasa-bajas. Core 1 ejecuta el lazo de control PID a 100 Hz (10 ms fijos).
  * Seguridad Activa: Mutexes para evitar condiciones de carrera, anti-windup por clamping (máx 300 PWM), y saturación de seguridad de PWM al 90% (rango +/- 920).
  * Freno Dinámico Activo: Cortocircuito controlado de motores en caso de parada de emergencia ('X') o fin de movimiento para evitar colapso gravitatorio.

- DIAPOSITIVA 12: Flujo de Datos y Visualización MATLAB
  * Ecosistema MATLAB: setup_proyecto_2R_v2 (planificación), simulacion_dinamica_2R (lazo cerrado y exportador de código C++ a memoria FLASH), simulacion_visual_2R (GUI de inspección con scrubbing), y real_vs_sim (RMSE real).
  * Análisis de Capacidad: Inercia reflejada en rotor, torque dinámico límite (disponible en base a curva stall torque-velocidad) e Índice de Maniobrabilidad de Yoshikawa.

- DIAPOSITIVA 13: Resultados, Métricas y Conclusiones
  * Desempeño: RMSE cartesiano menor a pocos milímetros y error angular mínimo en el robot físico.
  * Conclusiones: La integración de compensación de fricción real y torque precalculado (Feedforward) es crítica para mitigar la inercia del sistema y compensar la gravedad vertical.
  * Recomendaciones: Optimización de holguras mecánicas y uso de materiales de menor densidad para disminuir la inercia baricéntrica.
```


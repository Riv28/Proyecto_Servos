function [x_full, y_full, CLOVER_START_INDEX, CLOVER_END_INDEX] = setup_proyecto_2R_v2(n_petalos, v_tray, escala, rot_deg, ciclos, es_infinito)
% Setup corregido: aproximacion cartesiana + timePoints bien concatenado + SIMULACIÓN
% Si no se proveen argumentos, usar valores por defecto
if nargin < 1, n_petalos = 7; end
if nargin < 2, v_tray = 0.05; end
if nargin < 3, escala = 1.25; end
if nargin < 4, rot_deg = 0; end
if nargin < 5, ciclos = 1; end
if nargin < 6, es_infinito = false; end
%% 1. PARAMETROS DEL ROBOT
l1 = 0.195; l2 = 0.26;
m1 = 0.03557; m2 = 0.04445;
lc1 = 0.096997; lc2 = 0.130363;
I1 = m1*l1^2/12; I2 = m2*l2^2/12;
g = 9.81;
% Constantes de conversión de PWM a Nm reales del Experimento 2
% Eje 1: 580 PWM sostiene el torque máximo por gravedad (brazo y eslabón 2 horizontales)
tau_grav_max1 = (m1*lc1 + m2*l1)*g + m2*lc2*g;
K_pwm_to_Nm_1 = tau_grav_max1 / 580;
% Eje 2: 136 PWM sostiene el torque máximo por gravedad del eslabón 2 horizontal
tau_grav_max2 = m2*lc2*g;
K_pwm_to_Nm_2 = tau_grav_max2 / 136;
% Variables de fricción reales en Nm (convertidos usando factores reales)
B1_Nm = 130.1927 * K_pwm_to_Nm_1; % Fricción viscosa
C1_Nm = 577.0 * K_pwm_to_Nm_1;    % Fricción de Coulomb (Umbral M1 = 577)
B2_Nm = 328.2523 * K_pwm_to_Nm_2; % Fricción viscosa
C2_Nm = 135.0 * K_pwm_to_Nm_2;    % Fricción de Coulomb (Umbral M2 = 135)
robot_params.l1 = l1; robot_params.l2 = l2;
robot_params.m1 = m1; robot_params.m2 = m2;
robot_params.lc1 = lc1; robot_params.lc2 = lc2;
robot_params.I1 = I1; robot_params.I2 = I2;
robot_params.g = g;
robot_params.K_pwm_to_Nm_1 = K_pwm_to_Nm_1;
robot_params.K_pwm_to_Nm_2 = K_pwm_to_Nm_2;
robot_params.B1_Nm = B1_Nm;
robot_params.C1_Nm = C1_Nm;
robot_params.B2_Nm = B2_Nm;
robot_params.C2_Nm = C2_Nm;
%% 2. PARAMETROS DEL TREBOL
L_trebol = 0.20;          % MINIMO 20 cm
assert(escala >= 0.75 && escala <= 1.25);
assert(rot_deg >= -45 && rot_deg <= 45);

if es_infinito
    ciclos_calc = 1;
else
    ciclos_calc = ciclos;
end

%% 3. GENERAR TREBOL BASE
N_puntos = 1000 * ciclos_calc;
theta = linspace(0, 2*pi*ciclos_calc, N_puntos);
b = L_trebol / 8;
a = 3 * b;
r = a + b*cos(n_petalos * theta);
x_temp = r .* cos(theta);
y_temp = r .* sin(theta);
% Aplicar escala y rotacion
x_temp = x_temp * escala;
y_temp = y_temp * escala;
rot_rad = rot_deg * pi/180;
R_rot = [cos(rot_rad), -sin(rot_rad); sin(rot_rad), cos(rot_rad)];
pts_rot = R_rot * [x_temp; y_temp];
x_temp = pts_rot(1,:); y_temp = pts_rot(2,:);
% Offset para cuadrante superior derecho
offset_x = 0.18;
offset_y = 0.25;
x_trebol = x_temp + offset_x;
y_trebol = y_temp + offset_y;
%% 4. VERIFICAR ALCANCE Y PISO
r_max = l1 + l2;
r_min = abs(l1 - l2);
distancias = sqrt(x_trebol.^2 + y_trebol.^2);
assert(max(distancias) <= r_max, 'Trebol fuera de alcance');
assert(min(distancias) >= r_min, 'Trebol dentro de alcance minimo');
assert(all(x_trebol > 0), 'X negativo');
assert(all(y_trebol > 0), 'Y negativo');
%% 5. CINEMATICA INVERSA - CODO ABAJO
waypoints_raw = zeros(N_puntos, 2);
validos = true(N_puntos, 1);
for i = 1:N_puntos
    x = x_trebol(i); y = y_trebol(i);
    r2 = x^2 + y^2;
    c2 = (r2 - l1^2 - l2^2) / (2*l1*l2);
    
    if c2 > 1 || c2 < -1
        validos(i) = false; continue;
    end
    
    s2 = -sqrt(max(0, 1 - c2^2));
    q2_i = atan2(s2, c2);
    k1 = l1 + l2*c2; k2 = l2*s2;
    q1_i = atan2(y, x) - atan2(k2, k1);
    q1_i = mod(q1_i, 2*pi);
    
    if q1_i > pi || q1_i < 0 || q2_i > pi || q2_i < -pi
        validos(i) = false; continue;
    end
    
    waypoints_raw(i, :) = [q1_i, q2_i];
end
waypoints_raw = waypoints_raw(validos, :);
x_trebol = x_trebol(validos); y_trebol = y_trebol(validos);
N_puntos = sum(validos);
if N_puntos == 0
    error('Ningun punto valido tras cinematica inversa');
end
%% 6. FASE DE APROXIMACION CARTESIANA
% Punto de inicio del trebol
x_start = x_trebol(1); y_start = y_trebol(1);
% Home: a la izquierda y debajo de la mitad de altura del trebol
y_home = 0.2;
x_home = 0.3;
% Verificar que home es alcanzable
r_home = sqrt(x_home^2 + y_home^2);
assert(r_home <= r_max && r_home >= r_min, 'Home fuera de alcance');
% Calcular IK del home (codo abajo)
c2_h = (r_home^2 - l1^2 - l2^2) / (2*l1*l2);
s2_h = -sqrt(max(0, 1 - c2_h^2));
q2_home = atan2(s2_h, c2_h);
k1_h = l1 + l2*c2_h; k2_h = l2*s2_h;
q1_home = atan2(y_home, x_home) - atan2(k2_h, k1_h);
q1_home = mod(q1_home, 2*pi);
q_home = [q1_home; q2_home];
disp('=== HOME ===');
disp(['x_home = ', num2str(x_home*100, '%.1f'), ' cm | y_home = ', num2str(y_home*100, '%.1f'), ' cm']);
% FASE 0: Transición de Calibración a Home de Simulación (en espacio articular con perfil quintico)
t_trans = 5.0; % Reducido a 5 segundos por su suavidad
N_trans = round(t_trans * 100); % 100 Hz
t_trans_vec = linspace(0, t_trans, N_trans)';

tau_t = t_trans_vec / t_trans;
s = 10*tau_t.^3 - 15*tau_t.^4 + 6*tau_t.^5;
q_trans = [s * q1_home, s * q2_home];

% FASE 1: Aproximación desde home hasta inicio del trebol (en espacio articular con perfil quintico)
t_approach = 3.0; % Reducido a 3 segundos por su suavidad
N_approach = round(t_approach * 100);  % 100 Hz
t_approach_vec = linspace(0, t_approach, N_approach)';

tau_a = t_approach_vec / t_approach;
s_a = 10*tau_a.^3 - 15*tau_a.^4 + 6*tau_a.^5;
q_approach = (1 - s_a) * q_home' + s_a * waypoints_raw(1, :);
x_approach = l1*cos(q_approach(:,1)) + l2*cos(q_approach(:,1)+q_approach(:,2));
y_approach = l1*sin(q_approach(:,1)) + l2*sin(q_approach(:,1)+q_approach(:,2));

% FASE DE RETORNO (Clover -> Home -> Calibración 0,0)
% 1. Retorno de aproximación (de inicio del trébol a Home)
q_approach_ret = (1 - s_a) * waypoints_raw(end, :) + s_a * q_home';

% 2. Retorno de transición (de Home a Calibración 0,0 en espacio articular con perfil quintico)
q_trans_ret = [(1 - s) * q1_home, (1 - s) * q2_home];
% Concatenar: Transición + Aproximación + Trébol + Retorno Aproximación + Retorno Transición
waypoints = [q_trans; q_approach; waypoints_raw; q_approach_ret; q_trans_ret];
N_total = size(waypoints, 1);
% Recalcular trayectoria completa para graficar
x_full = zeros(N_total,1); y_full = zeros(N_total,1);
for i = 1:N_total
    x_full(i) = l1*cos(waypoints(i,1)) + l2*cos(waypoints(i,1)+waypoints(i,2));
    y_full(i) = l1*sin(waypoints(i,1)) + l2*sin(waypoints(i,1)+waypoints(i,2));
end
%% 7. TIEMPO TOTAL CON ESCALAMIENTO DE VELOCIDAD POR CURVATURA
dt_step = 0.01;

% Longitud del trebol
dx_t = gradient(x_trebol); dy_t = gradient(y_trebol);
ds_t = sqrt(dx_t.^2 + dy_t.^2);
L_trebol_real = sum(ds_t);
t_trebol = L_trebol_real / v_tray;

% Calcular curvatura local en cada punto del trébol
ddx_t = gradient(dx_t); ddy_t = gradient(dy_t);
curvature = abs(dx_t .* ddy_t - dy_t .* ddx_t) ./ (ds_t.^3 + 1e-6);

% Escalar la velocidad de forma inversa a la curvatura
% c_factor se diseña para que en la curvatura máxima la velocidad relativa caiga a 1/4.
c_factor = 3 / max(curvature);
v_rel = 1 ./ (1 + c_factor * curvature);

% Incrementos de tiempo locales ds / v
dt_raw = ds_t ./ v_rel;

% Escalar los dt para que la duración total sea exactamente t_trebol
dt_scaled = dt_raw * (t_trebol / sum(dt_raw));

% Reconstruir el vector de tiempo acumulado para el trébol (evitando solapamiento con dt_step)
t_cum = [0, cumsum(dt_scaled(1:end-1))]';
t_cum = t_cum * ((t_trebol - dt_step) / t_cum(end)) + dt_step; 
t_trebol_vec = t_trans + t_approach + t_cum;

% Longitud de la aproximacion
dx_a = gradient(x_approach); dy_a = gradient(y_approach);
ds_a = sqrt(dx_a.^2 + dy_a.^2);
L_approach = sum(ds_a);
t_total = t_trans + t_approach + t_trebol + t_approach + t_trans;

% Concatenar vector de tiempo
t_approach_vec = linspace(t_trans + dt_step, t_trans + t_approach, N_approach)';
t_approach_ret_vec = linspace(t_trans + t_approach + t_trebol + dt_step, t_trans + t_approach + t_trebol + t_approach, N_approach)';
t_trans_ret_vec = linspace(t_trans + t_approach + t_trebol + t_approach + dt_step, t_total, N_trans)';
timePoints = [t_trans_vec; t_approach_vec; t_trebol_vec; t_approach_ret_vec; t_trans_ret_vec];
%% 8. CONDICIONES INICIALES
q0 = waypoints(1,:)'; % Inicia en [0;0]
qd0 = [0; 0];
%% 9. GANANCIAS DEL CONTROLADOR
% Nota: Las ganancias del controlador se sintonizan dinámicamente en simulacion_dinamica_2R.m
waypoints_deg = waypoints * 180/pi;

%% =========================================================================
%% SECCIÓN 10: CÁLCULO DE VELOCIDADES Y TORQUES FEEDFORWARD (EN RADIANES)
%% =========================================================================
disp('Calculando derivadas numéricas y torques dinámicos...');
q1_res = waypoints(:, 1);
q2_res = waypoints(:, 2);

dt = gradient(timePoints);
dt(dt <= 0) = 0.01; 
q1_dot_res = gradient(q1_res) ./ dt;
q2_dot_res = gradient(q2_res) ./ dt;

q1_ddot = gradient(q1_dot_res) ./ dt;
q2_ddot = gradient(q2_dot_res) ./ dt;

tau_ff1_res = zeros(N_total, 1);
tau_ff2_res = zeros(N_total, 1);

for i = 1:N_total
    g1 = q1_res(i); g2 = q2_res(i);
    v1 = q1_dot_res(i); v2 = q2_dot_res(i);
    G1 = (m1*lc1 + m2*l1)*g*cos(g1) + m2*lc2*g*cos(g1 + g2);
    G2 = m2*lc2*g*cos(g1 + g2);
    tau_ff1_res(i) = (I1 + m1*lc1^2 + m2*l1^2)*q1_ddot(i) + G1 + B1_Nm*v1 + C1_Nm*sign(v1);
    tau_ff2_res(i) = (I2 + m2*lc2^2)*q2_ddot(i) + G2 + B2_Nm*v2 + C2_Nm*sign(v2);
end

%% =========================================================================
%% SECCIÓN 11: EXPORTACIÓN AUTOMÁTICA DEL ARCHIVO .H EN RADIANES
%% =========================================================================
CLOVER_START_INDEX = N_trans + N_approach;
CLOVER_END_INDEX = N_trans + N_approach + N_puntos - 1;

nombre_archivo = fullfile('src', 'trayectoria_trebol.h');
fid = fopen(nombre_archivo, 'w');
fprintf(fid, '// Archivo de trayectoria generado automáticamente desde MATLAB\n');
fprintf(fid, '#ifndef TRAYECTORIA_TREBOL_H\n');
fprintf(fid, '#define TRAYECTORIA_TREBOL_H\n\n');
fprintf(fid, '#include <pgmspace.h>\n\n');
fprintf(fid, 'const int NUM_WAYPOINTS = %d;\n\n', N_total);

% Constantes de ciclo infinito para ESP32
fprintf(fid, 'const bool INFINITE_CYCLES = %s;\n', mat2str(es_infinito));
fprintf(fid, 'const int CLOVER_START_INDEX = %d;\n', CLOVER_START_INDEX);
fprintf(fid, 'const int CLOVER_END_INDEX = %d;\n\n', CLOVER_END_INDEX);

fprintf(fid, 'const float qd1[] __attribute__((aligned(4))) PROGMEM = {\n');
fprintf(fid, '    %.6ff,\n', q1_res(1:end-1)); fprintf(fid, '    %.6ff\n};\n\n', q1_res(end));

fprintf(fid, 'const float qd2[] __attribute__((aligned(4))) PROGMEM = {\n');
fprintf(fid, '    %.6ff,\n', q2_res(1:end-1)); fprintf(fid, '    %.6ff\n};\n\n', q2_res(end));

fprintf(fid, 'const float qd_dot1[] __attribute__((aligned(4))) PROGMEM = {\n');
fprintf(fid, '    %.6ff,\n', q1_dot_res(1:end-1)); fprintf(fid, '    %.6ff\n};\n\n', q1_dot_res(end));

fprintf(fid, 'const float qd_dot2[] __attribute__((aligned(4))) PROGMEM = {\n');
fprintf(fid, '    %.6ff,\n', q2_dot_res(1:end-1)); fprintf(fid, '    %.6ff\n};\n\n', q2_dot_res(end));

fprintf(fid, 'const float tau_ff1[] __attribute__((aligned(4))) PROGMEM = {\n');
fprintf(fid, '    %.6ff,\n', tau_ff1_res(1:end-1)); fprintf(fid, '    %.6ff\n};\n\n', tau_ff1_res(end));

fprintf(fid, 'const float tau_ff2[] __attribute__((aligned(4))) PROGMEM = {\n');
fprintf(fid, '    %.6ff,\n', tau_ff2_res(1:end-1)); fprintf(fid, '    %.6ff\n};\n\n', tau_ff2_res(end));

fprintf(fid, '#endif\n');
fclose(fid);

% Copiar automáticamente el archivo generado a la carpeta del código de la ESP32 (si existe)
destino_esp32 = fullfile('Codigo_ESP32', 'src', 'trayectoria_trebol.h');
try
    if exist('Codigo_ESP32', 'dir')
        copyfile(nombre_archivo, destino_esp32);
        fprintf('¡Éxito! Se copió automáticamente a "%s".\n', destino_esp32);
    end
catch
    % Silencioso
end

save('parametros_proyecto_2R_v3.mat', 'robot_params', 'waypoints', 'timePoints', 'waypoints_deg');
disp(['¡Éxito! Se creó "', nombre_archivo, '" listo para tu ESP32.']);
end

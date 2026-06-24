% Setup corregido: aproximacion cartesiana + timePoints bien concatenado

clear; clc; close all;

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
n_petalos = 4;
L_trebol = 0.20;          % MINIMO 20 cm
v_tray = 0.03;
ciclos = 2;
escala = 1.0;
rot_deg = 0;

assert(escala >= 0.8 && escala <= 1.25);
assert(rot_deg >= -45 && rot_deg <= 45);

%% 3. GENERAR TREBOL BASE
N_puntos = 500 * ciclos;
theta = linspace(0, 2*pi*n_petalos*ciclos, N_puntos);

b = L_trebol / 5;
a = 1.5 * b;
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
offset_x = 0.20;
offset_y = 0.30;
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
y_home = 0.2;%(min(y_trebol) + max(y_trebol)) / 4;
x_home = 0.3;%x_start - 0.05;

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

% FASE 0: Transición de Calibración a Home de Simulación (en espacio articular)
t_trans = 3.0;
N_trans = round(t_trans * 50); % 50 Hz
t_trans_vec = linspace(0, t_trans, N_trans)';

% Polinomio cúbico para acelerar y desacelerar suavemente desde velocidad 0 a 0
s = 3 * (t_trans_vec / t_trans).^2 - 2 * (t_trans_vec / t_trans).^3;
q1_trans = 0 + q_home(1) * s;
q2_trans = 0 + q_home(2) * s;
q_trans = [q1_trans, q2_trans];

% Interpolacion CARTESIANA desde home hasta inicio del trebol (Fase de Aproximación)
t_approach = 2.0;
N_approach = round(t_approach * 50);  % 50 Hz

x_approach = linspace(x_home, x_start, N_approach);
y_approach = linspace(y_home, y_start, N_approach);

% Calcular IK para cada punto de aproximacion (codo abajo consistente)
q_approach = zeros(N_approach, 2);
for i = 1:N_approach
    x = x_approach(i); y = y_approach(i);
    r2 = x^2 + y^2;
    c2 = (r2 - l1^2 - l2^2) / (2*l1*l2);
    s2 = -sqrt(max(0, 1 - c2^2));
    q2_i = atan2(s2, c2);
    k1 = l1 + l2*c2; k2 = l2*s2;
    q1_i = atan2(y, x) - atan2(k2, k1);
    q1_i = mod(q1_i, 2*pi);
    q_approach(i, :) = [q1_i, q2_i];
end

% FASE DE RETORNO (Clover -> Home -> Calibración 0,0)
% 1. Retorno de aproximación (de inicio del trébol a Home)
x_approach_ret = linspace(x_start, x_home, N_approach);
y_approach_ret = linspace(y_start, y_home, N_approach);
q_approach_ret = zeros(N_approach, 2);
for i = 1:N_approach
    x = x_approach_ret(i); y = y_approach_ret(i);
    r2 = x^2 + y^2;
    c2 = (r2 - l1^2 - l2^2) / (2*l1*l2);
    s2 = -sqrt(max(0, 1 - c2^2));
    q2_i = atan2(s2, c2);
    k1 = l1 + l2*c2; k2 = l2*s2;
    q1_i = atan2(y, x) - atan2(k2, k1);
    q1_i = mod(q1_i, 2*pi);
    q_approach_ret(i, :) = [q1_i, q2_i];
end

% 2. Retorno de transición (de Home a Calibración 0,0)
s_ret = 3 * (t_trans_vec / t_trans).^2 - 2 * (t_trans_vec / t_trans).^3;
q1_trans_ret = q_home(1) + (0 - q_home(1)) * s_ret;
q2_trans_ret = q_home(2) + (0 - q_home(2)) * s_ret;
q_trans_ret = [q1_trans_ret, q2_trans_ret];

% Concatenar: Transición + Aproximación + Trébol + Retorno Aproximación + Retorno Transición
waypoints = [q_trans; q_approach; waypoints_raw; q_approach_ret; q_trans_ret];
N_total = size(waypoints, 1);

% Recalcular trayectoria completa para graficar
x_full = zeros(N_total,1); y_full = zeros(N_total,1);
for i = 1:N_total
    x_full(i) = l1*cos(waypoints(i,1)) + l2*cos(waypoints(i,1)+waypoints(i,2));
    y_full(i) = l1*sin(waypoints(i,1)) + l2*sin(waypoints(i,1)+waypoints(i,2));
end

%% 7. TIEMPO TOTAL
% Longitud del trebol
dx_t = gradient(x_trebol); dy_t = gradient(y_trebol);
ds_t = sqrt(dx_t.^2 + dy_t.^2);
L_trebol = sum(ds_t);
t_trebol = L_trebol / v_tray;

% Longitud de la aproximacion
dx_a = gradient(x_approach); dy_a = gradient(y_approach);
ds_a = sqrt(dx_a.^2 + dy_a.^2);
L_approach = sum(ds_a);

t_total = t_trans + t_approach + t_trebol + t_approach + t_trans;

% Concatenar vector de tiempo
dt_step = 0.02;
t_approach_vec = linspace(t_trans + dt_step, t_trans + t_approach, N_approach)';
t_trebol_vec = linspace(t_trans + t_approach + dt_step, t_trans + t_approach + t_trebol, N_puntos)';
t_approach_ret_vec = linspace(t_trans + t_approach + t_trebol + dt_step, t_trans + t_approach + t_trebol + t_approach, N_approach)';
t_trans_ret_vec = linspace(t_trans + t_approach + t_trebol + t_approach + dt_step, t_total, N_trans)';

timePoints = [t_trans_vec; t_approach_vec; t_trebol_vec; t_approach_ret_vec; t_trans_ret_vec];

%% 8. CONDICIONES INICIALES
q0 = waypoints(1,:)'; % Inicia en [0;0]
qd0 = [0; 0];

%% 9. GANANCIAS PD
Kp1 = 5.0; Kd1 = 1.0;
Kp2 = 2.0; Kd2 = 1.5;
Kp = diag([Kp1, Kp2]);
Kd = diag([Kd1, Kd2]);


waypoints_deg = waypoints * 180/pi;

%% 11. EXPORTAR
T = table(timePoints, waypoints_deg(:,1), waypoints_deg(:,2), ...
    'VariableNames', {'Tiempo_s', 'q1_deg', 'q2_deg'});
writetable(T, 'waypoints_esp32_v4.csv');

save('parametros_proyecto_2R_v3.mat', 'robot_params', ...
     'waypoints', 'timePoints', 'waypoints_deg', ...
     'n_petalos', 'L_trebol', 'ciclos', 'escala', 'rot_deg', ...
     'q0', 'qd0', 'Kp', 'Kd', 'l1', 'l2', 'm1', 'm2', 'g', ...
     'x_trebol', 'y_trebol', 'v_tray', ...
     'lc1', 'lc2', 'I1', 'I2', 'Kp1', 'Kd1', 'Kp2', 'Kd2', ...
     'q_home', 't_approach', 'x_full', 'y_full');

disp(' ');
disp('=== SETUP V4 CORREGIDO ===');
disp(['Home: x=', num2str(x_home*100,'%.1f'), 'cm, y=', num2str(y_home*100,'%.1f'), 'cm']);
disp(['Tiempo aproximacion: ', num2str(t_approach), ' s']);
disp(['Tiempo trebol: ', num2str(t_trebol), ' s']);
disp(['Tiempo total: ', num2str(t_total), ' s']);
disp(['Waypoints totales: ', num2str(N_total)]);
disp(' ');
disp('RANGOS ARTICULARES (incluye aproximacion):');
disp(['q1: ', num2str(min(waypoints(:,1))*180/pi, '%.1f'), ' a ', num2str(max(waypoints(:,1))*180/pi, '%.1f'), ' deg']);
disp(['q2: ', num2str(min(waypoints(:,2))*180/pi, '%.1f'), ' a ', num2str(max(waypoints(:,2))*180/pi, '%.1f'), ' deg']);

%% 11. VISUALIZACION
figure('Name','Verificacion Robot 2R v4', 'Position', [100 100 1200 400]);

subplot(1,3,1);
plot(x_full, y_full, 'b-', 'LineWidth', 1.5); hold on;
plot(x_full(1), y_full(1), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
plot(x_full(N_approach), y_full(N_approach), 'mo', 'MarkerSize', 10, 'MarkerFaceColor', 'm');
plot(0, 0, 'rs', 'MarkerSize', 12, 'MarkerFaceColor', 'r');
axis equal; grid on;
xlabel('X [m]'); ylabel('Y [m]');
title('Trayectoria completa (aprox + trebol)');
legend('Trayectoria', 'Home', 'Inicio Trebol', 'Robot base');
xlim([-0.1 0.4]); ylim([0 0.4]);

subplot(1,3,2);
plot(timePoints, waypoints(:,1)*180/pi, 'r-', 'LineWidth', 1.2); hold on;
plot(timePoints, waypoints(:,2)*180/pi, 'g-', 'LineWidth', 1.2);
xline(t_approach, 'k--', 'Inicio Trebol');
grid on; xlabel('Tiempo [s]'); ylabel('Angulo [deg]');
title('Perfiles Articulares'); legend('q1', 'q2');

subplot(1,3,3);
q1_0 = waypoints(1,1); q2_0 = waypoints(1,2);
x1 = l1*cos(q1_0); y1 = l1*sin(q1_0);
x2 = x1 + l2*cos(q1_0+q2_0); y2 = y1 + l2*sin(q1_0+q2_0);
plot([0, x1, x2], [0, y1, y2], 'k-o', 'LineWidth', 2, 'MarkerSize', 8); hold on;
plot(x2, y2, 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
plot(x_full, y_full, 'b--', 'LineWidth', 0.5);
axis equal; grid on; xlim([-0.1 0.4]); ylim([0 0.4]);
xlabel('X [m]'); ylabel('Y [m]');
title('Configuracion Inicial (Home)');
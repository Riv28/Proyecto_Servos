% Setup corregido para escribir texto: aproximacion cartesiana + timePoints + SIMULACIÓN
clear; clc; close all;

%% 1. PARAMETROS DEL ROBOT
l1 = 0.195; l2 = 0.26;
m1 = 0.03557; m2 = 0.04445;
lc1 = 0.096997; lc2 = 0.130363;
I1 = m1*l1^2/12; I2 = m2*l2^2/12;
g = 9.81;

% Constantes de conversión de PWM a Nm reales
tau_grav_max1 = (m1*lc1 + m2*l1)*g + m2*lc2*g;
K_pwm_to_Nm_1 = tau_grav_max1 / 580;
tau_grav_max2 = m2*lc2*g;
K_pwm_to_Nm_2 = tau_grav_max2 / 136;

% Variables de fricción reales en Nm
B1_Nm = 130.1927 * K_pwm_to_Nm_1; 
C1_Nm = 577.0 * K_pwm_to_Nm_1;    
B2_Nm = 328.2523 * K_pwm_to_Nm_2; 
C2_Nm = 135.0 * K_pwm_to_Nm_2;    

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

%% 2. PARAMETROS DE TEXTO
v_tray = 0.015; % Velocidad de dibujo nominal (1.5 cm/s)
H_text = 0.038; % Altura de cada línea de texto (3.8 cm)

% Coordenadas del centro de escritura
offset_x = 0.18;
offset_y = 0.24;

line1_str = 'Lo siento,';
line2_str = 'Te amo mucho';

%% 3. GENERAR TRAYECTORIA DE TEXTO
disp('Generando trayectoria de texto...');

% Obtener puntos de control normalizados para cada línea
L1_pts = get_sentence_points(line1_str, 0, 0, 1);
L2_pts = get_sentence_points(line2_str, 0, 0, 1);

% Ancho de cada línea en unidades normalizadas
W1 = L1_pts(end, 1);
W2 = L2_pts(end, 1);

% Centrar y posicionar las líneas en coordenadas del mundo real
% Linea 1 (arriba)
start_x1 = offset_x - (W1 * H_text) / 2;
start_y1 = offset_y + 0.025;
L1_world = get_sentence_points(line1_str, start_x1, start_y1, H_text);

% Linea 2 (abajo)
start_x2 = offset_x - (W2 * H_text) / 2;
start_y2 = offset_y - 0.035;
L2_world = get_sentence_points(line2_str, start_x2, start_y2, H_text);

% Generar transición suave (floritura cursive) de final de L1 a inicio de L2
L1_end = L1_world(end, :);
L2_start = L2_world(1, :);

% Puntos intermedios para la floritura de transición
P_mid = [ (L1_end(1) + L2_start(1))/2 + 0.04, (L1_end(2) + L2_start(2))/2 ];
transition_pts = [
    L1_end;
    L1_end + [0.03, -0.01];
    L1_end + [0.04, -0.03];
    P_mid;
    L2_start - [0.04, -0.03];
    L2_start - [0.03, -0.01];
    L2_start
];

% Concatenar todos los puntos de control
pts_control_total = [L1_world; transition_pts; L2_world];

% Limpiar puntos duplicados consecutivos
dist_consecutive = sqrt(diff(pts_control_total(:, 1)).^2 + diff(pts_control_total(:, 2)).^2);
duplicate_idx = find(dist_consecutive < 1e-5);
pts_control_total(duplicate_idx + 1, :) = [];

% Interpolación de alta densidad mediante pchip (100% estándar de MATLAB)
N_puntos = 2500; % Número de puntos para una trayectoria suave de texto
d = sqrt(diff(pts_control_total(:, 1)).^2 + diff(pts_control_total(:, 2)).^2);
t_cum = [0; cumsum(d)];
t_fine = linspace(0, t_cum(end), N_puntos);

x_texto = pchip(t_cum, pts_control_total(:, 1), t_fine)';
y_texto = pchip(t_cum, pts_control_total(:, 2), t_fine)';

%% 4. VERIFICAR ALCANCE Y PISO
r_max = l1 + l2;
r_min = abs(l1 - l2);
distancias = sqrt(x_texto.^2 + y_texto.^2);
assert(max(distancias) <= r_max, 'Texto fuera del alcance máximo del robot');
assert(min(distancias) >= r_min, 'Texto dentro del alcance mínimo del robot (singularidad central)');
assert(all(x_texto > 0), 'Texto tiene coordenadas X negativas (fuera del semiplano de trabajo)');
assert(all(y_texto > 0), 'Texto tiene coordenadas Y negativas (cerca de la mesa/piso)');

%% 5. CINEMATICA INVERSA - CODO ABAJO
waypoints_raw = zeros(N_puntos, 2);
validos = true(N_puntos, 1);
for i = 1:N_puntos
    x = x_texto(i); y = y_texto(i);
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
x_texto = x_texto(validos); y_texto = y_texto(validos);
N_puntos = sum(validos);
if N_puntos == 0
    error('Ningún punto válido tras cinemática inversa');
end

%% 6. FASE DE APROXIMACION CARTESIANA
x_start = x_texto(1); y_start = y_texto(1);
y_home = 0.2;
x_home = 0.3;

r_home = sqrt(x_home^2 + y_home^2);
assert(r_home <= r_max && r_home >= r_min, 'Home fuera de alcance');

c2_h = (r_home^2 - l1^2 - l2^2) / (2*l1*l2);
s2_h = -sqrt(max(0, 1 - c2_h^2));
q2_home = atan2(s2_h, c2_h);
k1_h = l1 + l2*c2_h; k2_h = l2*s2_h;
q1_home = atan2(y_home, x_home) - atan2(k2_h, k1_h);
q1_home = mod(q1_home, 2*pi);
q_home = [q1_home; q2_home];

disp('=== HOME ===');
disp(['x_home = ', num2str(x_home*100, '%.1f'), ' cm | y_home = ', num2str(y_home*100, '%.1f'), ' cm']);

% FASE 0: Transición de Calibración (0,0) a Home (Perfil Quíntico)
t_trans = 4.0;
N_trans = round(t_trans * 100);
t_trans_vec = linspace(0, t_trans, N_trans)';
tau_t = t_trans_vec / t_trans;
s = 10*tau_t.^3 - 15*tau_t.^4 + 6*tau_t.^5;
q_trans = [s * q1_home, s * q2_home];

% FASE 1: Aproximación desde Home hasta el inicio del texto (Perfil Quíntico)
t_approach = 2.5;
N_approach = round(t_approach * 100);
t_approach_vec = linspace(0, t_approach, N_approach)';
tau_a = t_approach_vec / t_approach;
s_a = 10*tau_a.^3 - 15*tau_a.^4 + 6*tau_a.^5;
q_approach = (1 - s_a) * q_home' + s_a * waypoints_raw(1, :);

% FASE DE RETORNO (Texto -> Home -> Calibración 0,0)
% Retorno 1: De final del texto a Home
q_approach_ret = (1 - s_a) * waypoints_raw(end, :) + s_a * q_home';
% Retorno 2: De Home a Calibración (0,0)
q_trans_ret = [(1 - s) * q1_home, (1 - s) * q2_home];

% Concatenar todas las fases
waypoints = [q_trans; q_approach; waypoints_raw; q_approach_ret; q_trans_ret];
N_total = size(waypoints, 1);

% Recalcular trayectoria cartesiana total
x_full = zeros(N_total,1); y_full = zeros(N_total,1);
for i = 1:N_total
    x_full(i) = l1*cos(waypoints(i,1)) + l2*cos(waypoints(i,1)+waypoints(i,2));
    y_full(i) = l1*sin(waypoints(i,1)) + l2*sin(waypoints(i,1)+waypoints(i,2));
end

%% 7. TIEMPO TOTAL CON ESCALAMIENTO DE VELOCIDAD POR CURVATURA
dt_step = 0.01;

% Calcular longitud del texto
dx_t = gradient(x_texto); dy_t = gradient(y_texto);
ds_t = sqrt(dx_t.^2 + dy_t.^2);
L_texto_real = sum(ds_t);
t_texto = L_texto_real / v_tray;

% Calcular curvatura local
ddx_t = gradient(dx_t); ddy_t = gradient(dy_t);
curvature = abs(dx_t .* ddy_t - dy_t .* ddx_t) ./ (ds_t.^3 + 1e-6);

% Escalar velocidad de forma inversa a la curvatura
c_factor = 2 / (max(curvature) + 1e-3);
v_rel = 1 ./ (1 + c_factor * curvature);

% Incrementos de tiempo locales
dt_raw = ds_t ./ v_rel;
dt_scaled = dt_raw * (t_texto / sum(dt_raw));

% Reconstruir el vector de tiempo acumulado para el texto
t_cum = [0; cumsum(dt_scaled(1:end-1))];
t_cum = t_cum * ((t_texto - dt_step) / t_cum(end)) + dt_step; 
t_texto_vec = t_trans + t_approach + t_cum;

t_total = t_trans + t_approach + t_texto + t_approach + t_trans;

% Concatenar vector de tiempo
t_approach_vec = linspace(t_trans + dt_step, t_trans + t_approach, N_approach)';
t_approach_ret_vec = linspace(t_trans + t_approach + t_texto + dt_step, t_trans + t_approach + t_texto + t_approach, N_approach)';
t_trans_ret_vec = linspace(t_trans + t_approach + t_texto + t_approach + dt_step, t_total, N_trans)';
timePoints = [t_trans_vec; t_approach_vec; t_texto_vec; t_approach_ret_vec; t_trans_ret_vec];

%% 8. GANANCIAS Y LOGS
waypoints_deg = waypoints * 180/pi;

%% 10. VELOCIDADES Y TORQUES FEEDFORWARD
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

%% 11. EXPORTACIÓN AUTOMÁTICA DEL ARCHIVO .H EN RADIANES
nombre_archivo = 'trayectoria_trebol.h'; % Se nombra igual para no alterar main.cpp!
fid = fopen(nombre_archivo, 'w');
fprintf(fid, '// Archivo de trayectoria de texto generado automaticamente desde MATLAB\n');
fprintf(fid, '#ifndef TRAYECTORIA_TREBOL_H\n');
fprintf(fid, '#define TRAYECTORIA_TREBOL_H\n\n');
fprintf(fid, '#include <pgmspace.h>\n\n');
fprintf(fid, 'const int NUM_WAYPOINTS = %d;\n\n', N_total);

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

% Copiar a la carpeta de la ESP32
destino_esp32 = fullfile('Codigo_ESP32', 'src', 'trayectoria_trebol.h');
try
    copyfile(nombre_archivo, destino_esp32);
    fprintf('¡Éxito! Se copió automáticamente a "%s".\n', destino_esp32);
catch
    fprintf('Nota: Recuerda copiar manualmente "%s" a "%s".\n', nombre_archivo, destino_esp32);
end

%% Visualizar trayectoria
figure(1); clf; hold on; axis equal; grid on;
title('Trayectoria para escribir "Lo siento, Te amo mucho"');
xlabel('X [m]'); ylabel('Y [m]');
% Dibujar límites del robot
t_circ = linspace(0, pi, 100);
plot(r_max*cos(t_circ), r_max*sin(t_circ), 'r--', 'LineWidth', 1.5);
plot(r_min*cos(t_circ), r_min*sin(t_circ), 'r--', 'LineWidth', 1.5);
% Graficar trayectoria
plot(x_full, y_full, 'k:', 'LineWidth', 1.5, 'DisplayName', 'Aproximacion y retorno');
plot(x_texto, y_texto, 'b-', 'LineWidth', 2.0, 'DisplayName', 'Texto escrito');
legend('Alcance Max', 'Alcance Min', 'Aproximacion/Retorno', 'Texto');

disp('Proceso finalizado con éxito.');

% --- Helper Functions ---
function pts_out = get_sentence_points(sentence, start_x, start_y, H)
    pts_out = [];
    x_offset = 0;
    for i = 1:length(sentence)
        c = sentence(i);
        pts = get_letter_points(c);
        pts(:, 1) = pts(:, 1) + x_offset;
        pts_out = [pts_out; pts];
        width = pts(end, 1) - x_offset;
        x_offset = x_offset + width;
    end
    pts_out(:, 1) = start_x + pts_out(:, 1) * H;
    pts_out(:, 2) = start_y + pts_out(:, 2) * H;
end

function pts = get_letter_points(c)
    switch c
        case 'L'
            pts = [
                0.35, 0.90;
                0.20, 1.00;
                0.10, 0.80;
                0.15, 0.40;
                0.05, 0.08;
                0.00, 0.00;
                0.15, 0.02;
                0.35, 0.08;
                0.40, 0.10
            ];
        case 'o'
            pts = [
                0.00, 0.10;
                0.15, 0.40;
                0.05, 0.25;
                0.15, 0.10;
                0.25, 0.25;
                0.15, 0.40;
                0.20, 0.42;
                0.30, 0.10
            ];
        case 's'
            pts = [
                0.00, 0.10;
                0.15, 0.45;
                0.22, 0.25;
                0.18, 0.10;
                0.05, 0.12;
                0.18, 0.10;
                0.30, 0.10
            ];
        case 'i'
            pts = [
                0.00, 0.10;
                0.10, 0.40;
                0.10, 0.10;
                0.10, 0.40;
                0.10, 0.55;
                0.10, 0.60;
                0.10, 0.55;
                0.10, 0.40;
                0.20, 0.10
            ];
        case 'e'
            pts = [
                0.00, 0.10;
                0.12, 0.40;
                0.05, 0.30;
                0.08, 0.10;
                0.25, 0.10
            ];
        case 'n'
            pts = [
                0.00, 0.10;
                0.08, 0.40;
                0.15, 0.10;
                0.22, 0.40;
                0.30, 0.10;
                0.35, 0.10
            ];
        case 't'
            pts = [
                0.00, 0.10;
                0.10, 0.75;
                0.10, 0.40;
                0.02, 0.40;
                0.18, 0.40;
                0.10, 0.40;
                0.10, 0.10;
                0.30, 0.10
            ];
        case ','
            pts = [
                0.00, 0.10;
                0.08, 0.10;
                0.08, 0.00;
                0.04, -0.10;
                0.00, -0.15;
                0.08, 0.00;
                0.15, 0.10
            ];
        case ' '
            pts = [
                0.00, 0.10;
                0.30, 0.10
            ];
        case 'T'
            pts = [
                0.05, 0.80;
                0.20, 0.90;
                0.40, 0.80;
                0.30, 0.80;
                0.25, 0.10;
                0.15, 0.05;
                0.10, 0.10;
                0.20, 0.15;
                0.45, 0.10
            ];
        case 'a'
            pts = [
                0.00, 0.10;
                0.15, 0.40;
                0.05, 0.25;
                0.15, 0.10;
                0.25, 0.25;
                0.15, 0.40;
                0.22, 0.40;
                0.22, 0.10;
                0.30, 0.10
            ];
        case 'm'
            pts = [
                0.00, 0.10;
                0.08, 0.40;
                0.15, 0.10;
                0.22, 0.40;
                0.30, 0.10;
                0.38, 0.40;
                0.45, 0.10
            ];
        case 'u'
            pts = [
                0.00, 0.10;
                0.08, 0.40;
                0.08, 0.10;
                0.18, 0.10;
                0.18, 0.40;
                0.18, 0.10;
                0.30, 0.10
            ];
        case 'c'
            pts = [
                0.00, 0.10;
                0.20, 0.40;
                0.10, 0.40;
                0.05, 0.25;
                0.10, 0.10;
                0.25, 0.10
            ];
        case 'h'
            pts = [
                0.00, 0.10;
                0.10, 0.80;
                0.15, 0.85;
                0.08, 0.70;
                0.08, 0.10;
                0.08, 0.35;
                0.18, 0.40;
                0.22, 0.10;
                0.30, 0.10
            ];
        otherwise
            pts = [
                0.00, 0.10;
                0.30, 0.10
            ];
    end
end

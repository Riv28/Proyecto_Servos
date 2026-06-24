%% real_vs_sim.m
% Comparativa de la trayectoria calculada (simulada/referencia) vs datos reales
%
% Este script:
%   1. Lee y parsea qd, qd_dot, y tau_ff del archivo 'trayectoria_trebol.h'.
%   2. Calcula los perfiles de PWM ideales (teóricos) usando los coeficientes reales
%      de fricción, gravedad y conversión de torque a PWM.
%   3. Carga y parsea el log de datos reales grabado desde la ESP32 (soporta el
%      log crudo de Serial Monitor o tablas CSV).
%   4. Compara gráficamente en la misma ventana los ángulos y valores de PWM calculados
%      frente a los medidos por hardware real.
%   5. Grafica el error cartesiano 2D del efector final y calcula métricas de RMSE.

clear; clc; close all;

%% 1. ENCONTRAR E IMPORTAR ARCHIVOS
h_file = 'trayectoria_trebol.h';
mat_file = 'parametros_proyecto_2R_v3.mat';

% Verificar trayectoria_trebol.h
if ~exist(h_file, 'file')
    % Intentar en Codigo_ESP32/src/
    h_file = fullfile('Codigo_ESP32', 'src', 'trayectoria_trebol.h');
    if ~exist(h_file, 'file')
        error('No se pudo encontrar "trayectoria_trebol.h". Ejecuta primero la simulación para generarlo.');
    end
end

% Verificar parametros_proyecto_2R_v3.mat
if exist(mat_file, 'file')
    disp(['Cargando parámetros de hardware desde ', mat_file]);
    load(mat_file);
    % Extraer constantes físicas
    l1 = robot_params.l1;
    l2 = robot_params.l2;
    m1 = robot_params.m1;
    m2 = robot_params.m2;
    lc1 = robot_params.lc1;
    lc2 = robot_params.lc2;
    g = robot_params.g;
    
    % Factores de conversión torque -> PWM
    K_NM_TO_PWM_1 = 1 / robot_params.K_pwm_to_Nm_1;
    K_NM_TO_PWM_2 = 1 / robot_params.K_pwm_to_Nm_2;
    
    % Fricciones nominales en unidades de PWM
    B_pwm1 = robot_params.B1_Nm / robot_params.K_pwm_to_Nm_1;
    C_pwm1 = robot_params.C1_Nm / robot_params.K_pwm_to_Nm_1;
    B_pwm2 = robot_params.B2_Nm / robot_params.K_pwm_to_Nm_2;
    C_pwm2 = robot_params.C2_Nm / robot_params.K_pwm_to_Nm_2;
else
    % Fallback a constantes del hardware real si no hay .mat
    disp('No se encontró el archivo de parámetros .mat. Usando constantes por defecto del hardware:');
    l1 = 0.195; l2 = 0.26;
    m1 = 0.03557; m2 = 0.04445;
    lc1 = 0.096997; lc2 = 0.130363;
    g = 9.81;
    
    K_NM_TO_PWM_1 = 3300.664; % 580 PWM / tau_grav_max1
    K_NM_TO_PWM_2 = 2392.456; % 136 PWM / tau_grav_max2
    
    B_pwm1 = 130.1927;
    C_pwm1 = 577.0;
    B_pwm2 = 328.2523;
    C_pwm2 = 135.0;
end

%% 2. PARSEAR TRAYECTORIA DESDE EL ARCHIVO .H
disp(['Parseando referencias teóricas desde: ', h_file]);
[qd1, qd2, qd_dot1, qd_dot2, tau_ff1, tau_ff2, num_waypoints] = parse_trayectoria_h(h_file);

if isempty(qd1) || num_waypoints == 0
    error('Error crítico al parsear el archivo trayectoria_trebol.h.');
end
disp(['Trayectoria cargada correctamente: ', num2str(num_waypoints), ' waypoints.']);

%% 3. CALCULAR PWM TEÓRICO COMPLETO (FF + G + FRICCIÓN)
% Gravedad teórica sobre la trayectoria
G1_ref = (m1*lc1 + m2*l1)*g * cos(qd1) + m2*lc2*g * cos(qd1 + qd2);
G2_ref = m2*lc2*g * cos(qd1 + qd2);

% Torque de referencia (feedforward + gravedad)
tau1_ref = tau_ff1 + G1_ref;
tau2_ref = tau_ff2 + G2_ref;

% Convertir torque ideal a PWM ideal
pwm1_ideal_ref = tau1_ref * K_NM_TO_PWM_1;
pwm2_ideal_ref = tau2_ref * K_NM_TO_PWM_2;

% Inyectar compensación de fricción de referencia (soft-sign como en ESP32, umbral 0.05 rad/s)
signo_suave = @(val, umbral) (abs(val) > umbral) .* sign(val) + (abs(val) <= umbral) .* (val / umbral);
fric1_ref = B_pwm1 * qd_dot1 + signo_suave(qd_dot1, 0.05) * C_pwm1;
fric2_ref = B_pwm2 * qd_dot2 + signo_suave(qd_dot2, 0.05) * C_pwm2;

% PWM comadado de referencia (Calculado)
pwm1_ref = max(-1023, min(1023, pwm1_ideal_ref + fric1_ref));
pwm2_ref = max(-1023, min(1023, pwm2_ideal_ref + fric2_ref));

% Vector de tiempo de simulación (muestreo a 50 Hz = 0.02 s)
t_ref = (0:num_waypoints-1)' * 0.02;

%% 4. LEER LOG DE DATOS REALES DEL HARDWARE
% Buscar archivo de datos reales
real_file = 'datos_reales.txt'; % nombre por defecto
if ~exist(real_file, 'file')
    real_file = 'datos_reales.csv';
end

if ~exist(real_file, 'file')
    % Intentar buscar otros archivos generados por el usuario
    files = dir('*.txt');
    files = [files; dir('*.csv')];
    found = false;
    for f = 1:length(files)
        fname = files(f).name;
        if ~strcmp(fname, 'waypoints_esp32_v4.csv') && ...
           ~strcmp(fname, 'datos_friccion_eslabon1.csv') && ...
           ~strcmp(fname, 'datos_friccion_eslabon2.csv')
            real_file = fname;
            found = true;
            break;
        end
    end
    
    if ~found
        % Si no se encuentra automáticamente, pedir interacción al usuario
        disp('No se encontró un archivo de datos reales automáticamente en el directorio.');
        [file, path] = uigetfile({'*.csv;*.txt', 'Archivo de datos reales (*.csv, *.txt)'}, ...
                                 'Selecciona el archivo con los logs grabados de la ESP32');
        if isequal(file, 0)
            error('Debe proveer un archivo de logs de la ESP32 para hacer la comparación.');
        end
        real_file = fullfile(path, file);
    end
end

disp(['Procesando datos reales de: ', real_file]);

% Intentar leer el log
fid = fopen(real_file, 'r');
if fid == -1
    error('No se pudo abrir el archivo de datos reales.');
end
content = fread(fid, '*char')';
fclose(fid);

% Parsear usando la expresión regular de la cadena de impresión de la ESP32:
% WP:  9648/10593 | Err1:  -1.39 | Err2: -10.79 | PWM1:   537 | PWM2:  -159 | ANG1 : X | ANG2: Y
pattern = 'WP:\s*(\d+)/(\d+)\s*\|\s*Err1:\s*([-\d.]+)\s*\|\s*Err2:\s*([-\d.]+)\s*\|\s*PWM1:\s*([-\d.]+)\s*\|\s*PWM2:\s*([-\d.]+)\s*\|\s*ANG1\s*:\s*([-\d.]+)\s*\|\s*ANG2\s*:\s*([-\d.]+)';
tokens = regexp(content, pattern, 'tokens');

if ~isempty(tokens)
    disp('Se detectó formato de log Serial de ESP32. Extrayendo datos...');
    n_samples = length(tokens);
    real_mat = zeros(n_samples, 8);
    for idx = 1:n_samples
        real_mat(idx, :) = str2double(tokens{idx});
    end
    % Mapeo de columnas
    wp_real = real_mat(:, 1);
    err1_real = real_mat(:, 3);
    err2_real = real_mat(:, 4);
    pwm1_real = real_mat(:, 5);
    pwm2_real = real_mat(:, 6);
    ang1_real = real_mat(:, 7);
    ang2_real = real_mat(:, 8);
    
    t_real = wp_real * 0.02; % Reconstrucción temporal (50 Hz)
else
    disp('No se encontró formato Serial. Intentando leer como tabla de Excel/CSV estándar...');
    try
        T = readtable(real_file);
        var_names = lower(T.Properties.VariableNames);
        
        % Buscar columnas dinámicamente por nombres comunes
        col_wp = find(contains(var_names, 'wp') | contains(var_names, 'waypoint'));
        col_err1 = find(contains(var_names, 'err1') | contains(var_names, 'error1'));
        col_err2 = find(contains(var_names, 'err2') | contains(var_names, 'error2'));
        col_pwm1 = find(contains(var_names, 'pwm1'));
        col_pwm2 = find(contains(var_names, 'pwm2'));
        col_ang1 = find(contains(var_names, 'ang1') | contains(var_names, 'q1') | contains(var_names, 'real1'));
        col_ang2 = find(contains(var_names, 'ang2') | contains(var_names, 'q2') | contains(var_names, 'real2'));
        col_t = find(contains(var_names, 't') | contains(var_names, 'tiempo') | contains(var_names, 'time'));
        
        n_rows = size(T, 1);
        if length(col_wp) >= 1, wp_real = T{:, col_wp(1)}; else, wp_real = (0:n_rows-1)'; end
        if length(col_err1) >= 1, err1_real = T{:, col_err1(1)}; else, err1_real = zeros(n_rows, 1); end
        if length(col_err2) >= 1, err2_real = T{:, col_err2(1)}; else, err2_real = zeros(n_rows, 1); end
        if length(col_pwm1) >= 1, pwm1_real = T{:, col_pwm1(1)}; else, pwm1_real = zeros(n_rows, 1); end
        if length(col_pwm2) >= 1, pwm2_real = T{:, col_pwm2(1)}; else, pwm2_real = zeros(n_rows, 1); end
        if length(col_ang1) >= 1, ang1_real = T{:, col_ang1(1)}; else, ang1_real = zeros(n_rows, 1); end
        if length(col_ang2) >= 1, ang2_real = T{:, col_ang2(1)}; else, ang2_real = zeros(n_rows, 1); end
        if length(col_t) >= 1, t_real = T{:, col_t(1)}; else, t_real = wp_real * 0.02; end
    catch ME
        error('Formato de archivo no soportado o inválido. Asegúrese de que el archivo contiene los logs de la ESP32. Detalle: %s', ME.message);
    end
end

% Filtrar datos reales para asegurar que estén dentro del rango de la trayectoria
valid_indices = (wp_real >= 0) & (wp_real < num_waypoints);
wp_real = wp_real(valid_indices);
t_real = t_real(valid_indices);
ang1_real = ang1_real(valid_indices);
ang2_real = ang2_real(valid_indices);
pwm1_real = pwm1_real(valid_indices);
pwm2_real = pwm2_real(valid_indices);
err1_real = err1_real(valid_indices);
err2_real = err2_real(valid_indices);

%% 5. CORRELACIÓN Y ANÁLISIS DE ERROR
% Muestrear la trayectoria de referencia teórica en los mismos índices donde se registró la real
ref_indices = wp_real + 1;
qd1_deg_real_wps = qd1(ref_indices) * 180 / pi;
qd2_deg_real_wps = qd2(ref_indices) * 180 / pi;
pwm1_ref_real_wps = pwm1_ref(ref_indices);
pwm2_ref_real_wps = pwm2_ref(ref_indices);

% Errores de seguimiento angular efectivos (Ref - Real)
err_ang1 = qd1_deg_real_wps - ang1_real;
err_ang2 = qd2_deg_real_wps - ang2_real;

% Métricas
rmse_q1 = rms(err_ang1);
rmse_q2 = rms(err_ang2);
max_err_q1 = max(abs(err_ang1));
max_err_q2 = max(abs(err_ang2));

% Error medio absoluto de PWM
mae_pwm1 = mean(abs(pwm1_ref_real_wps - pwm1_real));
mae_pwm2 = mean(abs(pwm2_ref_real_wps - pwm2_real));

% Mostrar tabla de resultados en consola
fprintf('\n========================================================\n');
fprintf('        MÉTRICAS COMPARATIVAS SIMULACIÓN VS REALIDAD\n');
fprintf('========================================================\n');
fprintf('Eslabón 1:\n');
fprintf('  - RMSE Error Angular:     %7.4f deg\n', rmse_q1);
fprintf('  - Error Angular Máximo:   %7.4f deg\n', max_err_q1);
fprintf('  - MAE Desviación PWM:     %7.2f unidades\n', mae_pwm1);
fprintf('Eslabón 2:\n');
fprintf('  - RMSE Error Angular:     %7.4f deg\n', rmse_q2);
fprintf('  - Error Angular Máximo:   %7.4f deg\n', max_err_q2);
fprintf('  - MAE Desviación PWM:     %7.2f unidades\n', mae_pwm2);
fprintf('========================================================\n\n');

%% 6. GRAFICA 1: COMPARATIVA DE ÁNGULOS Y PWM
figure('Name', 'Comparativa Simulación vs Rutina Real (2R Robot)', ...
       'Position', [100, 80, 1200, 850], 'Color', 'w');

% Subplot 1: Ángulo Eslabón 1
subplot(2,2,1);
plot(t_ref, qd1 * 180/pi, 'LineWidth', 2.0, 'Color', [0.1 0.4 0.8]); hold on;
plot(t_real, ang1_real, '--', 'LineWidth', 1.5, 'Color', [0.8 0.1 0.1]);
grid on; box on;
xlabel('Tiempo [s]', 'FontSize', 11);
ylabel('Ángulo q_1 [deg]', 'FontSize', 11);
title('Eslabón 1 - Trayectoria Angular', 'FontSize', 12, 'FontWeight', 'bold');
legend('Teórico (Calculado)', 'Real (Rutina)', 'Location', 'best');
subtitle(['RMSE: ', num2str(rmse_q1, '%.2f'), '° | Máx: ', num2str(max_err_q1, '%.2f'), '°']);

% Subplot 2: Ángulo Eslabón 2
subplot(2,2,2);
plot(t_ref, qd2 * 180/pi, 'LineWidth', 2.0, 'Color', [0.1 0.6 0.3]); hold on;
plot(t_real, ang2_real, '--', 'LineWidth', 1.5, 'Color', [0.8 0.4 0.1]);
grid on; box on;
xlabel('Tiempo [s]', 'FontSize', 11);
ylabel('Ángulo q_2 [deg]', 'FontSize', 11);
title('Eslabón 2 - Trayectoria Angular', 'FontSize', 12, 'FontWeight', 'bold');
legend('Teórico (Calculado)', 'Real (Rutina)', 'Location', 'best');
subtitle(['RMSE: ', num2str(rmse_q2, '%.2f'), '° | Máx: ', num2str(max_err_q2, '%.2f'), '°']);

% Subplot 3: PWM Eslabón 1
subplot(2,2,3);
plot(t_ref, pwm1_ref, 'LineWidth', 1.8, 'Color', [0.1 0.4 0.8]); hold on;
plot(t_real, pwm1_real, '--', 'LineWidth', 1.2, 'Color', [0.8 0.1 0.1]);
yline(1023, 'r:', 'Saturación', 'HandleVisibility', 'off');
yline(-1023, 'r:', 'Saturación', 'HandleVisibility', 'off');
grid on; box on;
xlabel('Tiempo [s]', 'FontSize', 11);
ylabel('Señal de Control PWM (10-bit)', 'FontSize', 11);
title('Eslabón 1 - Acción de Control PWM', 'FontSize', 12, 'FontWeight', 'bold');
legend('Calculado (Feedforward + Fricción)', 'Real Aplicado', 'Location', 'best');
ylim([-1100 1100]);
subtitle(['MAE PWM: ', num2str(mae_pwm1, '%.1f')]);

% Subplot 4: PWM Eslabón 2
subplot(2,2,4);
plot(t_ref, pwm2_ref, 'LineWidth', 1.8, 'Color', [0.1 0.6 0.3]); hold on;
plot(t_real, pwm2_real, '--', 'LineWidth', 1.2, 'Color', [0.8 0.4 0.1]);
yline(1023, 'r:', 'Saturación', 'HandleVisibility', 'off');
yline(-1023, 'r:', 'Saturación', 'HandleVisibility', 'off');
grid on; box on;
xlabel('Tiempo [s]', 'FontSize', 11);
ylabel('Señal de Control PWM (10-bit)', 'FontSize', 11);
title('Eslabón 2 - Acción de Control PWM', 'FontSize', 12, 'FontWeight', 'bold');
legend('Calculado (Feedforward + Fricción)', 'Real Aplicado', 'Location', 'best');
ylim([-1100 1100]);
subtitle(['MAE PWM: ', num2str(mae_pwm2, '%.1f')]);

%% 7. GRAFICA 2: COMPARATIVA CARTESIANA (TRAZADO DEL TRÉBOL)
% Cinemática directa
x_ref = l1*cos(qd1) + l2*cos(qd1 + qd2);
y_ref = l1*sin(qd1) + l2*sin(qd1 + qd2);

x_real = l1*cos(ang1_real*pi/180) + l2*cos((ang1_real + ang2_real)*pi/180);
y_real = l1*sin(ang1_real*pi/180) + l2*sin((ang1_real + ang2_real)*pi/180);

figure('Name', 'Comparativa Cartesiana 2D - Trazado de Trébol', ...
       'Position', [300, 150, 750, 650], 'Color', 'w');
plot(x_ref, y_ref, 'b-', 'LineWidth', 2.0); hold on;
plot(x_real, y_real, 'r--', 'LineWidth', 1.8);
plot(x_ref(1), y_ref(1), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
plot(0, 0, 'ks', 'MarkerSize', 12, 'MarkerFaceColor', 'k');

% Calcular error cartesiano en milímetros
err_cartesiano = sqrt((x_ref(ref_indices) - x_real).^2 + (y_ref(ref_indices) - y_real).^2) * 1000;
rmse_xy = rms(err_cartesiano);
max_err_xy = max(err_cartesiano);

grid on; axis equal; box on;
xlabel('Eje X [m]', 'FontSize', 11);
ylabel('Eje Y [m]', 'FontSize', 11);
title('Trazado del Efector Final en el Plano XY', 'FontSize', 13, 'FontWeight', 'bold');
legend('Deseado (Teórico)', 'Real (Rutina)', 'Inicio (Home)', 'Base Robot', 'Location', 'best');
subtitle(['RMSE Cartesiano: ', num2str(rmse_xy, '%.2f'), ' mm | Máximo: ', num2str(max_err_xy, '%.2f'), ' mm']);
xlim([min(x_ref)-0.05, max(x_ref)+0.05]);
ylim([min(y_ref)-0.05, max(y_ref)+0.05]);

%% === FUNCIONES AUXILIARES DE PARSEO ===
function [qd1, qd2, qd_dot1, qd_dot2, tau_ff1, tau_ff2, num_waypoints] = parse_trayectoria_h(filename)
    % Carga el archivo completo
    fid = fopen(filename, 'r');
    if fid == -1
        error('No se pudo abrir el archivo %s', filename);
    end
    content = fread(fid, '*char')';
    fclose(fid);
    
    % Encontrar NUM_WAYPOINTS
    num_wp_tok = regexp(content, 'const\s+int\s+NUM_WAYPOINTS\s*=\s*(\d+);', 'tokens');
    if isempty(num_wp_tok)
        num_waypoints = 0;
        warning('No se encontró NUM_WAYPOINTS en trayectoria_trebol.h');
    else
        num_waypoints = str2double(num_wp_tok{1}{1});
    end
    
    % Extraer los arreglos
    qd1 = parse_cpp_array(content, 'qd1');
    qd2 = parse_cpp_array(content, 'qd2');
    qd_dot1 = parse_cpp_array(content, 'qd_dot1');
    qd_dot2 = parse_cpp_array(content, 'qd_dot2');
    tau_ff1 = parse_cpp_array(content, 'tau_ff1');
    tau_ff2 = parse_cpp_array(content, 'tau_ff2');
end

function arr = parse_cpp_array(content, name)
    % Expresión regular para capturar los datos entre llaves {} del arreglo especificado
    pattern = [name '\s*\[\s*\]\s*=\s*\{([^}]+)\}'];
    tok = regexp(content, pattern, 'tokens');
    if isempty(tok)
        warning('No se pudo encontrar el arreglo %s en trayectoria_trebol.h', name);
        arr = [];
        return;
    end
    
    arr_str = tok{1}{1};
    % Remover letras 'f' después de números (p.ej., 0.000182f -> 0.000182)
    arr_str = regexprep(arr_str, '(?<=\d)f', '');
    % Quitar posibles puntos y comas residuales
    arr_str = strrep(arr_str, ';', '');
    
    % Parsear con textscan por velocidad
    data = textscan(arr_str, '%f', 'Delimiter', ',');
    arr = data{1};
end

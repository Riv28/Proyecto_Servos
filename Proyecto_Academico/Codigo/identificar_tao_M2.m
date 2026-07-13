% Script de MATLAB: identificar_tao_M2.m
% Carga y procesa el archivo de datos experimental 'experimento_tao.txt'
% para graficar y calcular la constante de tiempo (tau) del motor 2.

clear; clc; close all;

archivo = 'experimento_tao.txt';

if ~exist(archivo, 'file')
    error('El archivo "%s" no existe. Por favor, realiza el experimento en el robot, copia los datos impresos y guárdalos en ese archivo.', archivo);
end

% Leer el archivo línea por línea para filtrar textos y encabezados
fid = fopen(archivo, 'r');
datos_raw = [];
while ~feof(fid)
    linea = fgetl(fid);
    % Intentar extraer dos números flotantes de la línea
    valores = sscanf(linea, '%f,%f');
    if length(valores) == 2
        datos_raw = [datos_raw; valores'];
    end
end
fclose(fid);

if isempty(datos_raw)
    error('No se pudieron extraer datos numéricos de "%s". Asegúrate de que contiene líneas con formato "Tiempo,Velocidad" (ej. 10.000,1.2345)', archivo);
end

% Separar tiempo (ms) y velocidad (rad/s)
t = datos_raw(:, 1) / 1000; % Convertir ms a segundos
w = datos_raw(:, 2);        % Velocidad en rad/s

% 1. Determinar el valor de régimen permanente (velocidad de estado estable)
% Usamos el promedio de las últimas 20 muestras
w_ss = mean(w(end-20:end)); 

% 2. Filtrar la zona del transitorio para el ajuste lineal
% Tomamos valores entre el 5% y el 90% de la velocidad final para evitar transitorios iniciales y saturación final
idx_trans = (w > 0.05 * w_ss) & (w < 0.90 * w_ss);
t_fit = t(idx_trans);
w_fit = w(idx_trans);

% Transformación lineal de la exponencial
y = log(1 - w_fit / w_ss);

% Ajuste lineal por mínimos cuadrados: y = m*t + c
coefs = polyfit(t_fit, y, 1);
m = coefs(1); % Pendiente

% Constante de tiempo experimental (tau)
tau_exp = -1 / m;

% 3. Reporte de resultados en consola
fprintf('\n========================================================\n');
fprintf('        IDENTIFICACIÓN EXPERIMENTAL DEL MOTOR 2\n');
fprintf('========================================================\n');
fprintf('  Velocidad máxima estable (w_ss): %.4f rad/s\n', w_ss);
fprintf('  Constante de tiempo real (tau):  %.5f segundos (%.2f ms)\n', tau_exp, tau_exp * 1000);
fprintf('========================================================\n\n');

% 4. Generar gráfica de la respuesta al escalón
t_teorico = linspace(0, t(end), 1000);
w_teorico = w_ss * (1 - exp(-t_teorico / tau_exp));

figure('Name', 'Identificación de Constante de Tiempo M2', 'Color', 'w', 'NumberTitle', 'off');
plot(t * 1000, w, 'b.', 'MarkerSize', 12, 'DisplayName', 'Datos experimentales (1 ms)'); hold on;
plot(t_teorico * 1000, w_teorico, 'r-', 'LineWidth', 2, ...
     'DisplayName', sprintf('Ajuste primer orden (\\tau = %.2f ms)', tau_exp * 1000));

% Línea del 63.2%
yline(0.632 * w_ss, 'k--', 'LineWidth', 1.2, ...
      'DisplayName', sprintf('63.2%% de \\omega_{ss} (%.3f rad/s)', 0.632 * w_ss));

% Línea vertical del tau
xline(tau_exp * 1000, 'g-.', 'LineWidth', 1.5, ...
      'DisplayName', sprintf('\\tau experimental = %.2f ms', tau_exp * 1000));

grid on;
xlabel('Tiempo [ms]', 'FontSize', 11);
ylabel('Velocidad Angular [rad/s]', 'FontSize', 11);
title('Respuesta al Escalón Experimental - Motor 2', 'FontSize', 13);
legend('Location', 'best', 'FontSize', 10);

%% 
%% CARACTERIZACIÓN DE FRICCIÓN VISCOSA Y COULOMB (ESLABÓN 1 Y 2)
% Diseñado para procesar datos de velocidad terminal en estado estacionario
% para ambos eslabones en un solo script, conservando los datos y gráficas.
clear; clc; close all;

%% =========================================================================
%% 1. CONFIGURACIÓN DEL EXPERIMENTO
%% =========================================================================
% Parámetros comunes
MAX_PWM = 1023.0;             % Resolución de 10 bits de la ESP32
umbral_estado_estable = 0.85; % Filtra aceleración/desaceleración inicial y final

% Configuración individual de cada eslabón
eslabones = [
    struct('id', 1, 'archivo', 'datos_friccion_eslabon1.csv', 'V_bus', 12.0), ...
    struct('id', 2, 'archivo', 'datos_friccion_eslabon2.csv', 'V_bus', 24.0)
];

% Inicialización de la estructura para conservar los datos de cada eslabón
resultados = struct('B_pwm', {}, 'C_pwm', {}, 'B_volt', {}, 'C_volt', {}, ...
                    'vel_ss', {}, 'pwm_ss', {}, 'voltaje_ss', {});

%% =========================================================================
%% 2. CARGA, PROCESAMIENTO Y AJUSTE DE DATOS
%% =========================================================================
for e = 1:length(eslabones)
    eslabon_activo = eslabones(e).id;
    archivo_datos = eslabones(e).archivo;
    V_bus = eslabones(e).V_bus;
    
    fprintf('\n==================================================\n');
    fprintf('PROCESANDO DATOS PARA EL ESLABÓN %d...\n', eslabon_activo);
    fprintf('Cargando datos desde %s...\n', archivo_datos);
    fprintf('==================================================\n');
    
    % Importamos la matriz de datos. 
    % Se asume el orden de columnas del ESP32: [PWM, Vel_deg_s, Vel_rad_s]
    data = readmatrix(archivo_datos);
    
    pwm_raw = data(:, 1);
    vel_rad_raw = data(:, 3);
    
    % Asignamos el signo de giro correcto a la velocidad de acuerdo al signo del PWM
    vel_rad_signed = vel_rad_raw .* sign(pwm_raw);
    
    % Identificamos los valores únicos de PWM inyectados (omitiendo el 0)
    pwms_unicos = unique(pwm_raw);
    pwms_unicos(pwms_unicos == 0) = [];
    
    % Inicializamos vectores para guardar los puntos de estado estacionario
    cant_puntos = length(pwms_unicos);
    pwm_ss = zeros(cant_puntos, 1);
    vel_ss = zeros(cant_puntos, 1);
    
    % Gráfica 1: Validación de Estado Estacionario
    figure('Name', sprintf('Validación del Estado Estacionario - Eslabón %d', eslabon_activo), 'NumberTitle', 'off');
    hold on; grid on;
    
    for i = 1:cant_puntos
        p = pwms_unicos(i);
        
        % Extraemos los datos correspondientes a este nivel de PWM
        indices = (pwm_raw == p);
        vel_nivel = vel_rad_signed(indices);
        tiempo_nivel = (1:length(vel_nivel)) * 0.1; % Muestreo cada 100ms
        
        % Encontramos la zona de velocidad máxima constante (meseta)
        max_vel_abs = max(abs(vel_nivel));
        idx_estable = abs(vel_nivel) >= (umbral_estado_estable * max_vel_abs);
        
        % Calculamos los valores medios en estado estacionario
        pwm_ss(i) = p;
        vel_ss(i) = mean(vel_nivel(idx_estable));
        
        % Graficamos las trayectorias para inspección visual
        plot(tiempo_nivel, vel_nivel, 'LineWidth', 1.5, 'DisplayName', sprintf('PWM: %d', p));
        % Resaltamos con círculos rojos la zona tomada como estado estacionario
        plot(tiempo_nivel(idx_estable), vel_nivel(idx_estable), 'ro', 'HandleVisibility', 'off');
    end
    
    xlabel('Tiempo estimado (s)');
    ylabel('Velocidad angular articulación (rad/s)');
    title(sprintf('Perfiles de Velocidad - Eslabón %d (Círculos rojos = Estado Estacionario)', eslabon_activo));
    legend('show', 'Location', 'best');
    hold off;
    
    %% Ajuste de Mínimos Cuadrados
    % y = X * theta
    y_pwm = pwm_ss;
    X = [vel_ss, sign(vel_ss)];
    
    % Ajuste PWM
    theta_pwm = X \ y_pwm;
    B_pwm = theta_pwm(1); % Coeficiente viscoso equivalente [PWM / (rad/s)]
    C_pwm = theta_pwm(2); % Coeficiente Coulomb equivalente [PWM]
    
    % Ajuste Voltaje
    voltaje_ss = pwm_ss * (V_bus / MAX_PWM);
    y_volt = voltaje_ss;
    
    theta_volt = X \ y_volt;
    B_volt = theta_volt(1); % Coeficiente viscoso físico [V / (rad/s)]
    C_volt = theta_volt(2); % Coeficiente Coulomb físico [V]
    
    % Guardamos los resultados de este eslabón para conservarlos en el workspace
    resultados(eslabon_activo).B_pwm = B_pwm;
    resultados(eslabon_activo).C_pwm = C_pwm;
    resultados(eslabon_activo).B_volt = B_volt;
    resultados(eslabon_activo).C_volt = C_volt;
    resultados(eslabon_activo).vel_ss = vel_ss;
    resultados(eslabon_activo).pwm_ss = pwm_ss;
    resultados(eslabon_activo).voltaje_ss = voltaje_ss;
    
    %% Presentación de resultados en consola
    fprintf('A. En unidades de PWM del microcontrolador:\n');
    fprintf('   - Coef. Fricción Viscosa (B_pwm): %10.4f PWM / (rad/s)\n', B_pwm);
    fprintf('   - Torque de Coulomb (C_pwm)    : %10.4f PWM\n\n', C_pwm);
    fprintf('B. En unidades físicas de Voltaje (Fuente de %.1fV):\n', V_bus);
    fprintf('   - Coef. Fricción Viscosa (B_volt): %10.4f V / (rad/s)\n', B_volt);
    fprintf('   - Voltaje de Coulomb (C_volt)    : %10.4f V\n', C_volt);
    fprintf('==================================================\n');
    
    %% Gráfica 2: Curva de Fricción Resultante
    figure('Name', sprintf('Curva de Fricción Resultante - Eslabón %d', eslabon_activo), 'NumberTitle', 'off');
    hold on; grid on;
    
    % Creamos un vector continuo de velocidad para graficar el modelo ajustado
    vel_fit = linspace(min(vel_ss)*1.1, max(vel_ss)*1.1, 500)';
    pwm_fit = B_pwm * vel_fit + C_pwm * sign(vel_fit);
    volt_fit = B_volt * vel_fit + C_volt * sign(vel_fit);
    
    % Graficar en términos de Voltaje (eje izquierdo)
    yyaxis left
    plot(vel_ss, voltaje_ss, 'b*', 'MarkerSize', 10, 'LineWidth', 2);
    plot(vel_fit, volt_fit, 'b--', 'LineWidth', 2);
    ylabel('Esfuerzo del motor (Voltaje [V])');
    ax = gca;
    ax.YColor = 'b';
    
    % Graficar en términos de PWM (eje derecho)
    yyaxis right
    plot(vel_ss, pwm_ss, 'r*', 'MarkerSize', 10, 'LineWidth', 2, 'HandleVisibility', 'off');
    plot(vel_fit, pwm_fit, 'r--', 'LineWidth', 2, 'HandleVisibility', 'off');
    ylabel('Esfuerzo del motor (PWM [10-bits])');
    ax = gca;
    ax.YColor = 'r';
    
    xlabel('Velocidad angular del Eslabón \omega (rad/s)');
    title(sprintf('Caracterización de Fricción - Eslabón %d', eslabon_activo));
    legend('Puntos Experimentales (Est. Estacionario)', 'Modelo Ajustado (Mínimos Cuadrados)', 'Location', 'northwest');
    
    hold off;
end

fprintf('\nProcesamiento finalizado. Los datos de ambos eslabones se guardaron en la variable struct "resultados".\n');

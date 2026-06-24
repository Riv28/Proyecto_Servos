%% 
%% simulacion_dinamica_2R_v5.m
% Simulacion de dinamica 2R con control PD + gravedad
% Requiere: setup_proyecto_2R_v3.m ejecutado primero
%
% CORRECCIONES CRITICAS RESPECTO A v4:
%   1. tau_max convertido de kgf*cm a Nm:
%         30 kgf*cm = 2.94 Nm  |  60 kgf*cm = 5.88 Nm
%   2. Eliminado el termino de velocidad DUPLICADO en la ley de control.
%      El PD estandar  Kp*e + Kd*(dq_ref - qd) + G  YA INCLUYE el
%      feedforward de velocidad (al expandir: Kd*dq_ref - Kd*qd).
%      En v4 se sumaba Kd*dq_ref extra, generando el doble de torque.
%   3. wn ajustado para no saturar con los limites reales del hardware.
%   4. Eliminados todos los debugs.

clear; clc; close all;

%% 1. CARGAR PARAMETROS DEL SETUP
try
    load('parametros_proyecto_2R_v3.mat');
catch
    error('Primero ejecuta setup_proyecto_2R_v3.m para generar los parametros.');
end

%% 2. PARAMETROS DEL HARDWARE Y LAZO DE CONTROL
Ts_control = 1/50;          % Periodo de muestreo del control [s] (50 Hz)

% ============================================================
% ATENCION: tau_max esta en kgf*cm en la hoja de datos del servo.
% Conversion: 1 kgf*cm = 0.0980665 Nm
% ============================================================
tau_max_kgfcm = [30.0; 60.0];           % Datos de placa del motor
tau_max = tau_max_kgfcm * 0.0980665;    % [2.942; 5.884] Nm

% Friccion inyectada de la planta real (cargada de robot_params)
B1_Nm = robot_params.B1_Nm;
C1_Nm = robot_params.C1_Nm;
B2_Nm = robot_params.B2_Nm;
C2_Nm = robot_params.C2_Nm;

Fv = [B1_Nm; B2_Nm];          % Friccion viscosa [Nm*s/rad]
Fc = [C1_Nm; C2_Nm];          % Friccion de Coulomb [Nm]
eps_fric = 0.02;            % Zona muerta para evitar chattering

% Resolucion de encoders incrementales (cuentas por revolucion en eje de salida)
CPR1 = 8800;
CPR2 = 16000;
q_quant1 = 2*pi / CPR1;
q_quant2 = 2*pi / CPR2;

%% 3. FUNCIONES DE DINAMICA
M = @(q) [m1*lc1^2 + m2*(l1^2 + lc2^2 + 2*l1*lc2*cos(q(2))) + I1 + I2, ...
          m2*(lc2^2 + l1*lc2*cos(q(2))) + I2;
          m2*(lc2^2 + l1*lc2*cos(q(2))) + I2, ...
          m2*lc2^2 + I2];

C = @(q, qd) [-m2*l1*lc2*sin(q(2))*qd(2), ...
              -m2*l1*lc2*sin(q(2))*(qd(1)+qd(2));
               m2*l1*lc2*sin(q(2))*qd(1), 0];

G = @(q) [(m1*lc1 + m2*l1)*g*cos(q(1)) + m2*lc2*g*cos(q(1)+q(2));
          m2*lc2*g*cos(q(1)+q(2))];

Fric = @(qd) Fv.*qd + Fc.*tanh(qd/eps_fric);

%% 4. INTERPOLACION DE REFERENCIAS
waypoints_interp = @(t) [interp1(timePoints, waypoints(:,1), t, 'pchip', 'extrap');
                         interp1(timePoints, waypoints(:,2), t, 'pchip', 'extrap')];

% Malla fina para derivadas numericas estables
N_fino = max(2000, 5*length(timePoints));
t_fino = linspace(timePoints(1), timePoints(end), N_fino)';

q1_fino = interp1(timePoints, waypoints(:,1), t_fino, 'pchip');
q2_fino = interp1(timePoints, waypoints(:,2), t_fino, 'pchip');

dt_fino = t_fino(2) - t_fino(1);
dq1_fino = gradient(q1_fino, dt_fino);
dq2_fino = gradient(q2_fino, dt_fino);

% Suavizado Savitzky-Golay (ventana ~20 ms)
win = max(5, round(0.02/dt_fino));
if mod(win,2) == 0, win = win + 1; end
dq1_fino = sgolayfilt(dq1_fino, 2, win);
dq2_fino = sgolayfilt(dq2_fino, 2, win);

dq_ref_interp = @(t) [interp1(t_fino, dq1_fino, t, 'pchip', 'extrap');
                      interp1(t_fino, dq2_fino, t, 'pchip', 'extrap')];

%% 5. GANANCIAS PD (SINTONIZADAS PARA kgf*cm REALES)
% ============================================================
% SINTONIZACION con limites reales:
%   tau1_max = 2.94 Nm,  tau2_max = 5.88 Nm
%   G1_max   = 1.45 Nm,  G2_max   = 0.37 Nm
%   Margen para PD en tau1: ~1.5 Nm
%   Margen para PD en tau2: ~5.5 Nm
%
% Con la ley de control CORRECTA (sin duplicar velocidad):
%   tau1_est ≈ wn*0.0096 + 1.45  [Nm]
%   Para wn=20.9 (periodo=0.3s): tau1_est ≈ 1.65 Nm  (OK, sin saturar)
%   Para wn=31.4 (periodo=0.2s): tau1_est ≈ 1.75 Nm  (OK, sin saturar)
%
% Se elige wn=20.9 (periodo 0.3s) como punto conservador-optimo que da
% buen seguimiento sin acercarse al limite de 2.94 Nm.
% =======================================================% Inercia nominal (q2 = -90 deg, cos(q2)=0)
M11_nom = m1*lc1^2 + m2*(l1^2 + lc2^2) + I1 + I2;
M22_nom = m2*lc2^2 + I2;

wn = 20.0; % Frecuencia natural inicial para la sintonización
rmse_q1 = 999;
rmse_q2 = 999;
max_iter = 100;
iter = 0;

odeOpts = odeset('RelTol', 1e-4, 'AbsTol', 1e-6);

disp('=== SINTONIZACIÓN AUTOMÁTICA DE GANANCIAS ===');
while (rmse_q1 > 1.0 || rmse_q2 > 1.0) && iter < max_iter
    iter = iter + 1;
    
    % Ganancias basadas en la frecuencia natural actual
    Kp1 = wn^2 * M11_nom;
    Kd1 = 2*wn * M11_nom;
    Kp2 = wn^2 * M22_nom;
    Kd2 = 2*wn * M22_nom;
    
    Kp = diag([Kp1, Kp2]);
    Kd = diag([Kd1, Kd2]);
    
    % Ley de control con Compensación de Fricción (PD + FF + G + Fric_comp)
    control_law = @(q_meas, qd_meas, t) ...
        Kp*(waypoints_interp(t) - q_meas) + Kd*(dq_ref_interp(t) - qd_meas) + G(q_meas) + Fric(dq_ref_interp(t));
        
    % Planta real
    planta = @(q, qd, tau) M(q) \ (tau - C(q, qd)*qd - G(q) - Fric(qd));
    
    % Simulación con lazo discreto
    t_total_sim = timePoints(end);
    N_steps = floor(t_total_sim / Ts_control);
    
    t_log       = zeros(N_steps+1, 1);
    q_log       = zeros(N_steps+1, 2);
    qd_log      = zeros(N_steps+1, 2);
    tau_cmd_log = zeros(N_steps+1, 2);
    tau_sat_log = zeros(N_steps+1, 2);
    
    q_k  = q0;
    qd_k = qd0;
    t_k  = 0;
    
    t_log(1) = t_k; q_log(1,:) = q_k'; qd_log(1,:) = qd_k';
    tau_cmd_log(1,:) = [0, 0]; tau_sat_log(1,:) = [0, 0];
    
    for k = 1:N_steps
        % Medición con cuantización de encoder
        q_meas = [round(q_k(1)/q_quant1)*q_quant1;
                  round(q_k(2)/q_quant2)*q_quant2];
        qd_meas = qd_k;
        
        % Ley de control
        tau_cmd = control_law(q_meas, qd_meas, t_k);
        
        % Saturación de torque
        tau_applied = max(-tau_max, min(tau_max, tau_cmd));
        
        % Integración con ode45
        odefun = @(t, x) [x(3:4); planta(x(1:2), x(3:4), tau_applied)];
        [~, x_ode] = ode45(odefun, [t_k, t_k + Ts_control], [q_k; qd_k], odeOpts);
        
        x_next = x_ode(end, :)';
        q_k  = x_next(1:2);
        qd_k = x_next(3:4);
        t_k  = t_k + Ts_control;
        
        t_log(k+1) = t_k;
        q_log(k+1,:) = q_k';
        qd_log(k+1,:) = qd_k';
        tau_cmd_log(k+1,:) = tau_cmd';
        tau_sat_log(k+1,:) = tau_applied';
    end
    
    % Cálculo de error de seguimiento para verificación
    q_ref_sim = interp1(timePoints, waypoints, t_log, 'pchip', 'extrap');
    err_q = q_ref_sim - q_log;
    
    rmse_q1 = rms(err_q(:,1)) * 180/pi;
    rmse_q2 = rms(err_q(:,2)) * 180/pi;
    
    fprintf('Iter %2d: wn = %5.1f rad/s | RMSE: q1 = %7.4f deg, q2 = %7.4f deg\n', ...
            iter, wn, rmse_q1, rmse_q2);
            
    % Si no cumple con el requisito (< 1 grado de RMSE), se aumenta wn
    if (rmse_q1 > 1.0 || rmse_q2 > 1.0) && wn < 150.0
        wn = wn + 1.0;
    else
        break;
    end
end

disp('=== SINTONIZACIÓN COMPLETADA ===');
disp('=== GANANCIAS GANADAS Y PARÁMETROS ===');
disp(['Kp1 = ', num2str(Kp1, '%.4f'), ', Kd1 = ', num2str(Kd1, '%.4f')]);
disp(['Kp2 = ', num2str(Kp2, '%.4f'), ', Kd2 = ', num2str(Kd2, '%.4f')]);
disp(['wn  = ', num2str(wn, '%.2f'), ' rad/s (periodo ~', num2str(2*pi/wn, '%.2f'), ' s)']);
disp(' ');

t_sim   = t_log;
q_sim   = q_log;
qd_sim  = qd_log;
tau_cmd = tau_cmd_log;
tau_sat = tau_sat_log;
N = length(t_sim);

%% 9. CINEMATICA DIRECTA
x_ee = l1*cos(q_sim(:,1)) + l2*cos(q_sim(:,1)+q_sim(:,2));
y_ee = l1*sin(q_sim(:,1)) + l2*sin(q_sim(:,1)+q_sim(:,2));

%% 10. REFERENCIA PARA COMPARAR
q_ref_sim = interp1(timePoints, waypoints, t_sim, 'pchip', 'extrap');
x_ref = l1*cos(q_ref_sim(:,1)) + l2*cos(q_ref_sim(:,1)+q_ref_sim(:,2));
y_ref = l1*sin(q_ref_sim(:,1)) + l2*sin(q_ref_sim(:,1)+q_ref_sim(:,2));

%% 11. GRAFICAS
figure('Name','Resultados Simulacion 2R v5 - PD+Gravedad (kgf*cm corregido)', ...
       'Position', [50 50 1400 900], 'Color', 'w');

subplot(3,3,1);
plot(x_trebol, y_trebol, 'b--', 'LineWidth', 1); hold on;
plot(x_ee, y_ee, 'r-', 'LineWidth', 1.2);
plot(x_ee(1), y_ee(1), 'mo', 'MarkerSize', 8, 'MarkerFaceColor', 'm');
axis equal; grid on;
xlabel('X [m]'); ylabel('Y [m]');
title('Trayectoria del Efector Final');
legend('Referencia','Real','Inicio (home)','Location','best');

subplot(3,3,2);
err_xy_mm = sqrt((x_ref - x_ee).^2 + (y_ref - y_ee).^2) * 1000;
plot(t_sim, err_xy_mm, 'k-', 'LineWidth', 1.2);
grid on; xlabel('Tiempo [s]'); ylabel('Error XY [mm]');
title('Error de posicion del EE');

subplot(3,3,4);
plot(t_sim, q_ref_sim(:,1)*180/pi, 'b--', 'LineWidth', 1); hold on;
plot(t_sim, q_sim(:,1)*180/pi, 'r-', 'LineWidth', 1.2);
grid on; xlabel('Tiempo [s]'); ylabel('q1 [deg]');
title('Articulacion 1'); legend('Ref','Real');

subplot(3,3,5);
plot(t_sim, q_ref_sim(:,2)*180/pi, 'b--', 'LineWidth', 1); hold on;
plot(t_sim, q_sim(:,2)*180/pi, 'r-', 'LineWidth', 1.2);
grid on; xlabel('Tiempo [s]'); ylabel('q2 [deg]');
title('Articulacion 2'); legend('Ref','Real');

subplot(3,3,6);
plot(t_sim, (q_ref_sim(:,1) - q_sim(:,1))*180/pi, 'r-', 'LineWidth', 1.2); hold on;
plot(t_sim, (q_ref_sim(:,2) - q_sim(:,2))*180/pi, 'g-', 'LineWidth', 1.2);
grid on; xlabel('Tiempo [s]'); ylabel('Error [deg]');
title('Error de seguimiento angular'); legend('q1','q2');

subplot(3,3,7);
plot(t_sim, tau_cmd(:,1), 'r--', 'LineWidth', 0.8); hold on;
plot(t_sim, tau_cmd(:,2), 'g--', 'LineWidth', 0.8);
plot(t_sim, tau_sat(:,1), 'r-', 'LineWidth', 1.4);
plot(t_sim, tau_sat(:,2), 'g-', 'LineWidth', 1.4);
yline(tau_max(1), 'r:'); yline(-tau_max(1), 'r:');
yline(tau_max(2), 'g:'); yline(-tau_max(2), 'g:');
grid on; xlabel('Tiempo [s]'); ylabel('Torque [Nm]');
title('Torques (-- comandado, - aplicado/saturado)');
legend('tau1 cmd','tau2 cmd','tau1 aplicado','tau2 aplicado','Location','best');

subplot(3,3,8);
plot(t_sim, qd_sim(:,1)*180/pi, 'r-', 'LineWidth', 1.2); hold on;
plot(t_sim, qd_sim(:,2)*180/pi, 'g-', 'LineWidth', 1.2);
grid on; xlabel('Tiempo [s]'); ylabel('Velocidad [deg/s]');
title('Velocidades articulares'); legend('qd1','qd2');

subplot(3,3,9);
i_final = length(t_sim);
q1f = q_sim(i_final,1); q2f = q_sim(i_final,2);
x1f = l1*cos(q1f); y1f = l1*sin(q1f);
x2f = x1f + l2*cos(q1f+q2f); y2f = y1f + l2*sin(q1f+q2f);
plot([0, x1f, x2f], [0, y1f, y2f], 'k-o', 'LineWidth', 2, 'MarkerSize', 8); hold on;
plot(x2f, y2f, 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
plot(x_trebol, y_trebol, 'b--', 'LineWidth', 0.5);
axis equal; grid on; xlim([-0.1 0.3]); ylim([-0.1 0.3]);
xlabel('X [m]'); ylabel('Y [m]');
title(['Posicion final (t=', num2str(t_sim(end), '%.1f'), 's)']);

%% 12. METRICAS
err_q = q_ref_sim - q_sim;

disp(' ');
disp('=== METRICAS DE SEGUIMIENTO ===');
disp(['Ts_control: ', num2str(Ts_control*1000), ' ms (', num2str(1/Ts_control), ' Hz)']);
disp(['RMSE q1: ', num2str(rms(err_q(:,1))*180/pi, '%.4f'), ' deg']);
disp(['RMSE q2: ', num2str(rms(err_q(:,2))*180/pi, '%.4f'), ' deg']);
disp(['Max error q1: ', num2str(max(abs(err_q(:,1)))*180/pi, '%.4f'), ' deg']);
disp(['Max error q2: ', num2str(max(abs(err_q(:,2)))*180/pi, '%.4f'), ' deg']);
disp(['RMSE XY: ', num2str(rms(err_xy_mm), '%.4f'), ' mm']);
disp(['Max error XY: ', num2str(max(err_xy_mm), '%.4f'), ' mm']);

n_sat1 = sum(abs(tau_cmd(:,1)) > tau_max(1));
n_sat2 = sum(abs(tau_cmd(:,2)) > tau_max(2));
disp(' ');
disp('=== SATURACION ===');
disp(['Muestras saturando tau1: ', num2str(n_sat1), ' de ', num2str(N), ...
      ' (', num2str(100*n_sat1/N, '%.1f'), '%)']);
disp(['Muestras saturando tau2: ', num2str(n_sat2), ' de ', num2str(N), ...
      ' (', num2str(100*n_sat2/N, '%.1f'), '%)']);

if n_sat1 > 0 || n_sat2 > 0
    disp(' ');
    disp('ADVERTENCIA: saturacion detectada. Reduce wn (aumenta el factor');
    disp('de Ts_control en la linea: wn = 2*pi/(factor*Ts_control)');
end

%% 13. GUARDAR RESULTADOS
save('resultados_simulacion_v5.mat', 't_sim', 'q_sim', 'qd_sim', ...
     'tau_cmd', 'tau_sat', 'x_ee', 'y_ee', 'err_xy_mm', 'err_q', 'Kp', 'Kd', 'tau_max');
disp(' ');
disp('Resultados guardados en: resultados_simulacion_v5.mat');

%% 14. GENERADOR AUTOMÁTICO DE CÓDIGO C++ (trayectoria_trebol.h)
t_ds = t_sim;
NUM_WAYPOINTS = length(t_ds);

qd1_ds = q_ref_sim(:, 1);
qd2_ds = q_ref_sim(:, 2);

% Evaluar las velocidades de referencia directamente en la trayectoria interpolada
qd_dot1_ds = zeros(NUM_WAYPOINTS, 1);
qd_dot2_ds = zeros(NUM_WAYPOINTS, 1);
for k = 1:NUM_WAYPOINTS
    qd_ref_k = dq_ref_interp(t_ds(k));
    qd_dot1_ds(k) = qd_ref_k(1);
    qd_dot2_ds(k) = qd_ref_k(2);
end

% Filtrar las velocidades usando Savitzky-Golay
qd_dot1_ds = sgolayfilt(qd_dot1_ds, 3, 21);
qd_dot2_ds = sgolayfilt(qd_dot2_ds, 3, 21);

% Calcular aceleraciones de referencia en t_ds para el cálculo de tau_ff
qd_ddot1_ds = gradient(qd_dot1_ds, Ts_control);
qd_ddot2_ds = gradient(qd_dot2_ds, Ts_control);

% Filtrar las aceleraciones usando Savitzky-Golay
qd_ddot1_ds = sgolayfilt(qd_ddot1_ds, 3, 21);
qd_ddot2_ds = sgolayfilt(qd_ddot2_ds, 3, 21);

tau_ff1_ds = zeros(NUM_WAYPOINTS, 1);
tau_ff2_ds = zeros(NUM_WAYPOINTS, 1);

for k = 1:NUM_WAYPOINTS
    q_ref_k = [qd1_ds(k); qd2_ds(k)];
    qd_ref_k = [qd_dot1_ds(k); qd_dot2_ds(k)];
    qdd_ref_k = [qd_ddot1_ds(k); qd_ddot2_ds(k)];
    
    % Torque dinámico ideal (M*qdd + C*qd + G)
    tau_ideal = M(q_ref_k)*qdd_ref_k + C(q_ref_k, qd_ref_k)*qd_ref_k + G(q_ref_k);
    
    tau_ff1_ds(k) = tau_ideal(1);
    tau_ff2_ds(k) = tau_ideal(2);
end

% Escribir en trayectoria_trebol.h en el directorio actual
fid = fopen('trayectoria_trebol.h', 'w');
if fid ~= -1
    write_header(fid, NUM_WAYPOINTS, qd1_ds, qd2_ds, qd_dot1_ds, qd_dot2_ds, tau_ff1_ds, tau_ff2_ds);
    fclose(fid);
end

% Escribir en trayectoria_trebol.h en el directorio Codigo_ESP32/src
fid_esp = fopen('Codigo_ESP32/src/trayectoria_trebol.h', 'w');
if fid_esp ~= -1
    write_header(fid_esp, NUM_WAYPOINTS, qd1_ds, qd2_ds, qd_dot1_ds, qd_dot2_ds, tau_ff1_ds, tau_ff2_ds);
    fclose(fid_esp);
end

disp('Archivos trayectoria_trebol.h generados exitosamente.');

function write_header(fid, NUM_WAYPOINTS, qd1, qd2, qd_dot1, qd_dot2, tau_ff1, tau_ff2)
    fprintf(fid, '// Archivo de trayectoria generado automáticamente desde MATLAB\n');
    fprintf(fid, '#ifndef TRAYECTORIA_TREBOL_H\n');
    fprintf(fid, '#define TRAYECTORIA_TREBOL_H\n\n');
    fprintf(fid, '#include <pgmspace.h>\n\n');
    fprintf(fid, 'const int NUM_WAYPOINTS = %d;\n\n', NUM_WAYPOINTS);
    
    % qd1
    fprintf(fid, 'const float PROGMEM qd1[] = {\n');
    for k = 1:NUM_WAYPOINTS
        if k == NUM_WAYPOINTS
            fprintf(fid, '    %.6ff\n', qd1(k));
        else
            fprintf(fid, '    %.6ff,\n', qd1(k));
        end
    end
    fprintf(fid, '};\n\n');
    
    % qd2
    fprintf(fid, 'const float PROGMEM qd2[] = {\n');
    for k = 1:NUM_WAYPOINTS
        if k == NUM_WAYPOINTS
            fprintf(fid, '    %.6ff\n', qd2(k));
        else
            fprintf(fid, '    %.6ff,\n', qd2(k));
        end
    end
    fprintf(fid, '};\n\n');
    
    % qd_dot1
    fprintf(fid, 'const float PROGMEM qd_dot1[] = {\n');
    for k = 1:NUM_WAYPOINTS
        if k == NUM_WAYPOINTS
            fprintf(fid, '    %.6ff\n', qd_dot1(k));
        else
            fprintf(fid, '    %.6ff,\n', qd_dot1(k));
        end
    end
    fprintf(fid, '};\n\n');
    
    % qd_dot2
    fprintf(fid, 'const float PROGMEM qd_dot2[] = {\n');
    for k = 1:NUM_WAYPOINTS
        if k == NUM_WAYPOINTS
            fprintf(fid, '    %.6ff\n', qd_dot2(k));
        else
            fprintf(fid, '    %.6ff,\n', qd_dot2(k));
        end
    end
    fprintf(fid, '};\n\n');
    
    % tau_ff1
    fprintf(fid, 'const float PROGMEM tau_ff1[] = {\n');
    for k = 1:NUM_WAYPOINTS
        if k == NUM_WAYPOINTS
            fprintf(fid, '    %.6ff\n', tau_ff1(k));
        else
            fprintf(fid, '    %.6ff,\n', tau_ff1(k));
        end
    end
    fprintf(fid, '};\n\n');
    
    % tau_ff2
    fprintf(fid, 'const float PROGMEM tau_ff2[] = {\n');
    for k = 1:NUM_WAYPOINTS
        if k == NUM_WAYPOINTS
            fprintf(fid, '    %.6ff\n', tau_ff2(k));
        else
            fprintf(fid, '    %.6ff,\n', tau_ff2(k));
        end
    end
    fprintf(fid, '};\n\n');
    
    fprintf(fid, '#endif // TRAYECTORIA_TREBOL_H\n');
end
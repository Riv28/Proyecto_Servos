%% 
function simulacion_visual_2R()
    %% simulacion_visual_2R.m
    % REPRODUCTOR INTERACTIVO Y ANÁLISIS DE SIMULACIÓN DEL ROBOT 2R
    %
    % Este script:
    %   1. Carga los parámetros físicos del robot y los resultados de simulación.
    %   2. Crea una interfaz gráfica premium con controles de reproducción:
    %      - Botón Play/Pausa
    %      - Botón de Reinicio (Replay)
    %      - Barra de velocidad de reproducción (0.1x a 5.0x)
    %      - Barra de tiempo interactiva (Time Scrubbing) para arrastrar a cualquier frame.
    %   3. Anima el brazo robot en el espacio cartesiano y grafica las trayectorias articulares.
    %
    % Autores: Antigravity & DeepMind Team

    clearvars; clc; close all;

    %% =========================================================================
    % 1. CARGA DE PARÁMETROS Y RESULTADOS
    % =========================================================================
    mat_file = 'parametros_proyecto_2R_v3.mat';
    results_file = 'resultados_simulacion_v5.mat';

    if ~exist(results_file, 'file')
        error('No se encontró "%s". Ejecuta primero "simulacion_dinamica_2R.m".', results_file);
    end

    % Pre-inicializar variables para evitar errores del analizador estático al cargar dinámicamente
    t_sim = []; q_sim = []; qd_sim = []; tau_cmd = []; tau_sat = []; x_ee = []; y_ee = [];
    err_xy_mm = []; err_q = []; Kp = []; Kd = []; tau_max = [];
    robot_params = struct(); waypoints = []; timePoints = []; waypoints_deg = [];

    disp(['Cargando resultados de simulación desde ', results_file]);
    load(results_file); % Carga t_sim, q_sim, qd_sim, tau_cmd, tau_sat, x_ee, y_ee, err_xy_mm, err_q, Kp, Kd, tau_max
    
    if exist(mat_file, 'file')
        disp(['Cargando parámetros de setup desde ', mat_file]);
        load(mat_file); % Carga robot_params, waypoints, timePoints, waypoints_deg
        l1 = robot_params.l1;
        l2 = robot_params.l2;
    else
        disp('No se encontró el archivo de parámetros .mat. Usando valores por defecto.');
        l1 = 0.195; 
        l2 = 0.26;
        waypoints = q_sim; % Fallback de referencia
        timePoints = t_sim;
    end

    % Interpolar la referencia de waypoints para que coincida con la malla de tiempo de simulación
    q_ref = interp1(timePoints, waypoints, t_sim, 'pchip', 'extrap');

    % Coordenadas de los eslabones en referencia (Deseado)
    x1_ref = l1 * cos(q_ref(:, 1));
    y1_ref = l1 * sin(q_ref(:, 1));
    x2_ref = x1_ref + l2 * cos(q_ref(:, 1) + q_ref(:, 2));
    y2_ref = y1_ref + l2 * sin(q_ref(:, 1) + q_ref(:, 2));

    % Coordenadas de los eslabones reales (Simulado)
    x1_sim = l1 * cos(q_sim(:, 1));
    y1_sim = l1 * sin(q_sim(:, 1));
    % x_ee y y_ee ya están cargados en resultados_simulacion_v5.mat

    % Variables de estado de la simulación
    isPlaying = true;
    frameFloat = 1.0;
    currentFrame = 1;
    playbackSpeed = 1.0;
    numFrames = length(t_sim);

    %% =========================================================================
    % 2. PREPARACIÓN DE LA INTERFAZ GRÁFICA (GUI)
    % =========================================================================
    hFig = figure('Name', 'Visualizador de Simulación Interactivo - Robot 2R', ...
                  'NumberTitle', 'off', ...
                  'Position', [80, 80, 1300, 780], ...
                  'Color', [0.15 0.15 0.18]); % Fondo oscuro premium

    % --- Subplot 1: Plano Cartesiano XY ---
    axXY = subplot(1, 2, 1, 'Parent', hFig);
    hold(axXY, 'on'); grid(axXY, 'on'); box(axXY, 'on');
    set(axXY, 'Position', [0.05, 0.18, 0.42, 0.75]);
    axXY.Color = [0.18 0.18 0.22];
    axXY.GridColor = [0.4 0.4 0.4];
    axXY.GridAlpha = 0.3;
    axXY.XColor = [0.8 0.8 0.8];
    axXY.YColor = [0.8 0.8 0.8];
    xlabel(axXY, 'Eje X [m]', 'FontSize', 11, 'Color', 'w');
    ylabel(axXY, 'Eje Y [m]', 'FontSize', 11, 'Color', 'w');
    title(axXY, 'Movimiento del Brazo en Plano XY', 'FontSize', 13, 'FontWeight', 'bold', 'Color', 'w');
    axis(axXY, 'equal');

    % Límites del espacio de trabajo
    theta_ws = linspace(0, 2*pi, 200);
    r_max = l1 + l2;
    r_min = abs(l1 - l2);
    plot(axXY, r_max*cos(theta_ws), r_max*sin(theta_ws), ':', 'Color', [0.5 0.5 0.5], 'LineWidth', 1, 'DisplayName', 'Alcance Máximo');
    plot(axXY, r_min*cos(theta_ws), r_min*sin(theta_ws), ':', 'Color', [0.5 0.3 0.3], 'LineWidth', 1, 'DisplayName', 'Alcance Mínimo');

    % Dibujar base fija
    plot(axXY, 0, 0, 'ks', 'MarkerSize', 12, 'MarkerFaceColor', [0.3 0.3 0.3], 'MarkerEdgeColor', 'w', 'DisplayName', 'Base');

    % Inicializar elementos gráficos
    hLinkRef = plot(axXY, [0, 0, 0], [0, 0, 0], '-o', 'Color', [0.4 0.6 0.8], 'LineWidth', 3, 'MarkerSize', 7, 'MarkerFaceColor', [0.4 0.6 0.8], 'DisplayName', 'Referencia');
    hLinkSim = plot(axXY, [0, 0, 0], [0, 0, 0], '-o', 'Color', [1.0 0.4 0.1], 'LineWidth', 4, 'MarkerSize', 8, 'MarkerFaceColor', [1.0 0.6 0.2], 'DisplayName', 'Simulado');
    hPathRef = plot(axXY, x2_ref, y2_ref, 'Color', [0.3 0.6 0.8], 'LineWidth', 1.2, 'LineStyle', '--', 'DisplayName', 'Trayectoria Ref');
    hPathSimTrace = plot(axXY, NaN, NaN, 'Color', [1.0 0.2 0.2], 'LineWidth', 1.8, 'DisplayName', 'Trayectoria Realizada');

    legend(axXY, 'TextColor', 'w', 'Color', [0.18 0.18 0.22], 'EdgeColor', [0.3 0.3 0.3], 'Location', 'best');
    xlim(axXY, [-0.15, r_max + 0.05]);
    ylim(axXY, [-0.15, r_max + 0.05]);

    % --- Subplots 2 y 3: Ángulos vs Tiempo ---
    axAng = subplot(2, 2, 2, 'Parent', hFig);
    hold(axAng, 'on'); grid(axAng, 'on'); box(axAng, 'on');
    set(axAng, 'Position', [0.53, 0.55, 0.42, 0.38]);
    axAng.Color = [0.18 0.18 0.22];
    axAng.GridColor = [0.4 0.4 0.4];
    axAng.XColor = [0.8 0.8 0.8];
    axAng.YColor = [0.8 0.8 0.8];
    ylabel(axAng, 'q_1 [deg]', 'FontSize', 10, 'Color', 'w');
    title(axAng, 'Seguimiento Articular', 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'w');

    plot(axAng, t_sim, q_ref(:,1)*180/pi, 'Color', [0.2 0.5 0.8], 'LineWidth', 1.2, 'LineStyle', '--');
    hAng1Sim = plot(axAng, t_sim, q_sim(:,1)*180/pi, 'Color', [1.0 0.5 0.1], 'LineWidth', 1.5);
    hTimeBar1 = xline(axAng, 0, 'Color', 'w', 'LineWidth', 1.2);
    legend(axAng, {'q_1 Ref', 'q_1 Sim'}, 'TextColor', 'w', 'Color', [0.18 0.18 0.22], 'EdgeColor', 'none', 'Location', 'best');

    axAng2 = subplot(2, 2, 4, 'Parent', hFig);
    hold(axAng2, 'on'); grid(axAng2, 'on'); box(axAng2, 'on');
    set(axAng2, 'Position', [0.53, 0.18, 0.42, 0.32]);
    axAng2.Color = [0.18 0.18 0.22];
    axAng2.GridColor = [0.4 0.4 0.4];
    axAng2.XColor = [0.8 0.8 0.8];
    axAng2.YColor = [0.8 0.8 0.8];
    xlabel(axAng2, 'Tiempo [s]', 'FontSize', 10, 'Color', 'w');
    ylabel(axAng2, 'q_2 [deg]', 'FontSize', 10, 'Color', 'w');

    plot(axAng2, t_sim, q_ref(:,2)*180/pi, 'Color', [0.2 0.7 0.4], 'LineWidth', 1.2, 'LineStyle', '--');
    hAng2Sim = plot(axAng2, t_sim, q_sim(:,2)*180/pi, 'Color', [0.9 0.2 0.6], 'LineWidth', 1.5);
    hTimeBar2 = xline(axAng2, 0, 'Color', 'w', 'LineWidth', 1.2);
    legend(axAng2, {'q_2 Ref', 'q_2 Sim'}, 'TextColor', 'w', 'Color', [0.18 0.18 0.22], 'EdgeColor', 'none', 'Location', 'best');

    % --- Caja de Texto de Métricas ---
    hTextBox = annotation(hFig, 'textbox', [0.05, 0.01, 0.42, 0.10], ...
        'String', '', ...
        'Color', 'w', ...
        'BackgroundColor', [0.2 0.2 0.25], ...
        'EdgeColor', [0.4 0.4 0.4], ...
        'FontSize', 9, ...
        'FontName', 'FixedWidth', ...
        'FitBoxToText', 'off');

    %% =========================================================================
    % 3. CREACIÓN DE CONTROLES DE LA INTERFAZ (UI PANEL)
    % =========================================================================
    hPanel = uipanel('Parent', hFig, ...
                     'Position', [0, 0, 1, 0.12], ...
                     'BackgroundColor', [0.18 0.18 0.22], ...
                     'BorderType', 'line', ...
                     'HighlightColor', [0.3 0.3 0.3]);

    % Botón Play/Pausa
    hPlay = uicontrol('Parent', hPanel, 'Style', 'pushbutton', ...
                      'String', 'Pausar', ...
                      'Units', 'normalized', ...
                      'Position', [0.02, 0.2, 0.08, 0.55], ...
                      'BackgroundColor', [0.25 0.3 0.4], ...
                      'ForegroundColor', 'w', ...
                      'FontWeight', 'bold', ...
                      'Callback', @playCallback);

    % Botón Replay
    hReplay = uicontrol('Parent', hPanel, 'Style', 'pushbutton', ...
                        'String', 'Reiniciar', ...
                        'Units', 'normalized', ...
                        'Position', [0.11, 0.2, 0.08, 0.55], ...
                        'BackgroundColor', [0.3 0.3 0.3], ...
                        'ForegroundColor', 'w', ...
                        'Callback', @replayCallback);

    % Slider de Velocidad
    hSpeedLabel = uicontrol('Parent', hPanel, 'Style', 'text', ...
                            'String', 'Velocidad: 1.0x', ...
                            'Units', 'normalized', ...
                            'Position', [0.21, 0.60, 0.12, 0.30], ...
                            'BackgroundColor', [0.18 0.18 0.22], ...
                            'ForegroundColor', 'w', ...
                            'HorizontalAlignment', 'center');

    hSpeed = uicontrol('Parent', hPanel, 'Style', 'slider', ...
                       'Min', 0.1, 'Max', 5.0, 'Value', 1.0, ...
                       'Units', 'normalized', ...
                       'Position', [0.21, 0.20, 0.12, 0.35], ...
                       'Callback', @speedCallback);

    % Slider de Tiempo
    hTimeLabel = uicontrol('Parent', hPanel, 'Style', 'text', ...
                           'String', 'Tiempo: 0.00s / 0.00s', ...
                           'Units', 'normalized', ...
                           'Position', [0.36, 0.60, 0.62, 0.30], ...
                           'BackgroundColor', [0.18 0.18 0.22], ...
                           'ForegroundColor', 'w', ...
                           'HorizontalAlignment', 'left');

    hTimeSlider = uicontrol('Parent', hPanel, 'Style', 'slider', ...
                            'Min', 1, 'Max', numFrames, 'Value', 1, ...
                            'Units', 'normalized', ...
                            'Position', [0.36, 0.20, 0.62, 0.35], ...
                            'Callback', @timeSliderCallback);

    %% =========================================================================
    % 4. BUCLE DE LA ANIMACIÓN
    % =========================================================================
    disp('Iniciando animación interactiva.');
    
    fps = 50; 
    period = 1/fps;

    while ishandle(hFig)
        if isPlaying
            % Dibujar el frame actual
            drawFrame(currentFrame);
            
            % Avanzar frame de acuerdo con el paso de velocidad
            frameFloat = frameFloat + playbackSpeed;
            currentFrame = round(frameFloat);
            
            if currentFrame > numFrames
                frameFloat = 1.0;
                currentFrame = 1;
            end
            
            % Actualizar el slider de tiempo sin disparar su callback
            set(hTimeSlider, 'Value', currentFrame);
            
            pause(period);
        else
            % Si está en pausa, solo dormimos brevemente para liberar procesador
            pause(0.05);
        end
    end
    
    disp('Reproductor de simulación cerrado.');

    %% =========================================================================
    % 5. FUNCIONES DE RETORNO (CALLBACKS) Y AUXILIARES
    % =========================================================================
    
    function playCallback(src, ~)
        isPlaying = ~isPlaying;
        if isPlaying
            set(src, 'String', 'Pausar', 'BackgroundColor', [0.25 0.3 0.4]);
        else
            set(src, 'String', 'Reanudar', 'BackgroundColor', [0.3 0.4 0.3]);
        end
    end

    function replayCallback(~, ~)
        frameFloat = 1.0;
        currentFrame = 1;
        isPlaying = true;
        set(hPlay, 'String', 'Pausar', 'BackgroundColor', [0.25 0.3 0.4]);
    end

    function speedCallback(src, ~)
        playbackSpeed = get(src, 'Value');
        set(hSpeedLabel, 'String', sprintf('Velocidad: %.1fx', playbackSpeed));
    end

    function timeSliderCallback(src, ~)
        % Mover frame al valor del slider
        currentFrame = round(get(src, 'Value'));
        frameFloat = currentFrame;
        
        % Si está en pausa, redibujar de forma inmediata para "scrubbing"
        if ~isPlaying
            drawFrame(currentFrame);
        end
    end

    function drawFrame(k)
        if k < 1 || k > numFrames, return; end
        
        % Actualizar posiciones físicas de los eslabones en el gráfico XY
        set(hLinkRef, 'XData', [0, x1_ref(k), x2_ref(k)], ...
                      'YData', [0, y1_ref(k), y2_ref(k)]);
        
        set(hLinkSim, 'XData', [0, x1_sim(k), x_ee(k)], ...
                      'YData', [0, y1_sim(k), y_ee(k)]);
        
        % Actualizar la traza de trayectoria realizada hasta el frame k
        set(hPathSimTrace, 'XData', x_ee(1:k), 'YData', y_ee(1:k));
        
        % Mover barras indicadoras de tiempo en gráficos angulares
        set(hTimeBar1, 'Value', t_sim(k));
        set(hTimeBar2, 'Value', t_sim(k));
        
        % Actualizar texto de progreso
        set(hTimeLabel, 'String', sprintf('Tiempo: %.2fs / %.2fs  (Frame: %d / %d)', ...
                         t_sim(k), t_sim(end), k, numFrames));
                     
        % Actualizar caja de texto con métricas instantáneas
        info_str = {
            sprintf('  REPRODUCTOR DE SIMULACIÓN INTERACTIVO (MECANISMO 2R)'), ...
            sprintf('  -------------------------------------------------------------'), ...
            sprintf('  Tiempo:   %6.2f s / %.2f s  (Frame: %d/%d)', t_sim(k), t_sim(end), k, numFrames), ...
            sprintf('  q1 Ref:   %6.2f°  |  q1 Sim:   %6.2f°  |  Err1:  %6.2f°', q_ref(k,1)*180/pi, q_sim(k,1)*180/pi, err_q(k,1)*180/pi), ...
            sprintf('  q2 Ref:   %6.2f°  |  q2 Sim:   %6.2f°  |  Err2:  %6.2f°', q_ref(k,2)*180/pi, q_sim(k,2)*180/pi, err_q(k,2)*180/pi), ...
            sprintf('  Efector:  (%.3f, %.3f) m', x_ee(k), y_ee(k)), ...
            sprintf('  Error XY: %6.1f mm', err_xy_mm(k)), ...
            sprintf('  Torque 1: %6.3f Nm  |  Torque 2: %6.3f Nm  |  (Saturado en pwm)', tau_sat(k,1), tau_sat(k,2)), ...
            sprintf('  -------------------------------------------------------------'), ...
            sprintf('  * Arrastra el slider de tiempo para pausar y moverte a frames específicos.')
        };
        set(hTextBox, 'String', info_str);
    end

end

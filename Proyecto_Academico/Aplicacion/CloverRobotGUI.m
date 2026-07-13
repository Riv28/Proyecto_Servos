classdef CloverRobotGUI < handle
    % CLOVERROBOTGUI - Interfaz Gráfica para el control del Robot 2R con ESP32.
    % Permite configurar la trayectoria del trébol, cargarla vía PlatformIO,
    % controlar el robot (Inicio, Parada, Home) y visualizar la trayectoria en vivo.
    
    properties
        Figure
        
        % Componentes de la Interfaz
        PetalsSpinner
        SpeedEdit
        ScaleEdit
        RotationEdit
        CyclesEdit
        InfiniteCheckbox
        PortDropdown
        RefreshButton
        ConnectButton
        CalcButton
        UploadButton
        StartButton
        AbortButton
        HomeButton
        ClearButton
        StatusLabel
        LogTextArea
        Axes
        
        % Handles de Gráficos
        IdealPlotLine
        RealPlotLine
        ArmLine
        
        % Objeto Serial
        SerialObj
        
        % Datos de Trayectoria
        IdealX
        IdealY
        ActualX
        ActualY
        
        % Parámetros físicos del robot
        l1 = 0.195;
        l2 = 0.26;
    end
    
    methods
        function app = CloverRobotGUI()
            % Constructor - Inicializa la interfaz gráfica
            app.buildGUI();
            app.refreshPorts();
            app.clearGUI();
        end
        
        function buildGUI(app)
            % Crear la ventana principal con tema oscuro premium
            app.Figure = uifigure('Name', 'Control de Trébol - Robot 2R', ...
                'Position', [100, 100, 1100, 650], ...
                'Color', [0.12 0.12 0.14]);
            
            % Layout principal en cuadrícula (1 fila, 2 columnas)
            mainLayout = uigridlayout(app.Figure, [1, 2]);
            mainLayout.ColumnWidth = {340, '1x'};
            mainLayout.Padding = [15, 15, 15, 15];
            mainLayout.ColumnSpacing = 15;
            
            % --- PANEL IZQUIERDO (CONTROLES Y CONFIGURACIÓN) ---
            controlPanel = uipanel(mainLayout, ...
                'Title', 'CONFIGURACIÓN Y ACCIONES', ...
                'BackgroundColor', [0.18 0.18 0.22], ...
                'ForegroundColor', [0.95 0.95 0.95], ...
                'FontWeight', 'bold', ...
                'FontSize', 12);
            
            controlGrid = uigridlayout(controlPanel, [13, 2]);
            controlGrid.RowHeight = {25, 25, 25, 25, 25, 25, 30, 35, 40, 40, 40, 30, '1x'};
            controlGrid.Padding = [10, 10, 10, 10];
            controlGrid.RowSpacing = 8;
            controlGrid.ColumnSpacing = 10;
            
            % 1. Número de pétalos (3 a 7)
            uilabel(controlGrid, 'Text', 'Número de pétalos (3-7):', 'FontColor', [0.9 0.9 0.9]);
            app.PetalsSpinner = uieditfield(controlGrid, 'numeric', 'Limits', [3, 7], 'Value', 7, ...
                'Format', '%d', 'RoundFractionalValues', 'on', ...
                'BackgroundColor', [0.25 0.25 0.3], 'FontColor', [1 1 1]);
            
            % 2. Velocidad de dibujado (0.01 a 0.1 m/s)
            uilabel(controlGrid, 'Text', 'Velocidad (0.01-0.1 m/s):', 'FontColor', [0.9 0.9 0.9]);
            app.SpeedEdit = uieditfield(controlGrid, 'numeric', 'Limits', [0.01, 0.1], 'Value', 0.05, ...
                'Format', '%.3f', 'BackgroundColor', [0.25 0.25 0.3], 'FontColor', [1 1 1]);
            
            % 3. Escala (0.75 a 1.25)
            uilabel(controlGrid, 'Text', 'Escala (0.75-1.25):', 'FontColor', [0.9 0.9 0.9]);
            app.ScaleEdit = uieditfield(controlGrid, 'numeric', 'Limits', [0.75, 1.25], 'Value', 1.0, ...
                'Format', '%.2f', 'BackgroundColor', [0.25 0.25 0.3], 'FontColor', [1 1 1]);
            
            % 4. Ángulo de rotación (-45 a +45 grados)
            uilabel(controlGrid, 'Text', 'Rotación (-45 a 45°):', 'FontColor', [0.9 0.9 0.9]);
            app.RotationEdit = uieditfield(controlGrid, 'numeric', 'Limits', [-45, 45], 'Value', 0, ...
                'Format', '%d', 'BackgroundColor', [0.25 0.25 0.3], 'FontColor', [1 1 1]);
            
            % 5. Número de ciclos (1 a 1000)
            uilabel(controlGrid, 'Text', 'Número de ciclos:', 'FontColor', [0.9 0.9 0.9]);
            app.CyclesEdit = uieditfield(controlGrid, 'numeric', 'Limits', [1, 1000], 'Value', 1, ...
                'Format', '%d', 'BackgroundColor', [0.25 0.25 0.3], 'FontColor', [1 1 1]);
            
            % 6. Checkbox de Ciclos Infinitos
            app.InfiniteCheckbox = uicheckbox(controlGrid, 'Text', 'Ciclo Infinito (repetir trébol)', ...
                'FontColor', [0.9 0.9 0.9], 'Value', false, ...
                'ValueChangedFcn', @(cb, event) app.toggleInfinite(cb.Value));
            app.InfiniteCheckbox.Layout.Row = 6;
            app.InfiniteCheckbox.Layout.Column = [1, 2];
            
            % 7. Puerto Serial (COM)
            app.PortDropdown = uidropdown(controlGrid, 'BackgroundColor', [0.25 0.25 0.3], 'FontColor', [1 1 1]);
            app.PortDropdown.Layout.Row = 7;
            app.PortDropdown.Layout.Column = 1;
            
            app.RefreshButton = uibutton(controlGrid, 'Text', 'Actualizar', ...
                'ButtonPushedFcn', @(btn, event) app.refreshPorts(), ...
                'BackgroundColor', [0.3 0.3 0.35], 'FontColor', [1 1 1]);
            app.RefreshButton.Layout.Row = 7;
            app.RefreshButton.Layout.Column = 2;
            
            % 8. Botón Conectar/Desconectar
            app.ConnectButton = uibutton(controlGrid, 'Text', 'Conectar Serial', ...
                'ButtonPushedFcn', @(btn, event) app.toggleConnection(), ...
                'BackgroundColor', [0.2 0.5 0.3], 'FontColor', [1 1 1], ...
                'FontWeight', 'bold');
            app.ConnectButton.Layout.Row = 8;
            app.ConnectButton.Layout.Column = [1, 2];
            
            % 9. Acciones de Trayectoria: Calcular y Subir
            app.CalcButton = uibutton(controlGrid, 'Text', 'Calcular Trayectoria', ...
                'ButtonPushedFcn', @(btn, event) app.calculateTrajectory(), ...
                'BackgroundColor', [0.2 0.4 0.6], 'FontColor', [1 1 1]);
            app.CalcButton.Layout.Row = 9;
            app.CalcButton.Layout.Column = 1;
            
            app.UploadButton = uibutton(controlGrid, 'Text', 'Subir a ESP32 (PIO)', ...
                'ButtonPushedFcn', @(btn, event) app.uploadFirmware(), ...
                'BackgroundColor', [0.5 0.25 0.1], 'FontColor', [1 1 1]);
            app.UploadButton.Layout.Row = 9;
            app.UploadButton.Layout.Column = 2;
            
            % 10. Control del Robot: Iniciar y Abortar
            app.StartButton = uibutton(controlGrid, 'Text', 'Iniciar Dibujo (T)', ...
                'ButtonPushedFcn', @(btn, event) app.sendSerialCommand('T'), ...
                'BackgroundColor', [0.15 0.45 0.25], 'FontColor', [1 1 1], 'FontWeight', 'bold');
            app.StartButton.Layout.Row = 10;
            app.StartButton.Layout.Column = 1;
            
            app.AbortButton = uibutton(controlGrid, 'Text', 'ABORTAR (X)', ...
                'ButtonPushedFcn', @(btn, event) app.sendSerialCommand('X'), ...
                'BackgroundColor', [0.7 0.15 0.15], 'FontColor', [1 1 1], 'FontWeight', 'bold');
            app.AbortButton.Layout.Row = 10;
            app.AbortButton.Layout.Column = 2;
            
            % 11. Control del Robot: Home y Limpiar
            app.HomeButton = uibutton(controlGrid, 'Text', 'Ir a Home (G)', ...
                'ButtonPushedFcn', @(btn, event) app.sendSerialCommand('G'), ...
                'BackgroundColor', [0.4 0.4 0.15], 'FontColor', [1 1 1]);
            app.HomeButton.Layout.Row = 11;
            app.HomeButton.Layout.Column = 1;
            
            app.ClearButton = uibutton(controlGrid, 'Text', 'Limpiar Interfaz', ...
                'ButtonPushedFcn', @(btn, event) app.clearGUI(), ...
                'BackgroundColor', [0.35 0.35 0.4], 'FontColor', [1 1 1]);
            app.ClearButton.Layout.Row = 11;
            app.ClearButton.Layout.Column = 2;
            
            % 12. Etiqueta de Estado
            app.StatusLabel = uilabel(controlGrid, 'Text', 'Estado: Desconectado', ...
                'FontWeight', 'bold', 'FontSize', 11, 'FontColor', [0.9 0.9 0.4]);
            app.StatusLabel.Layout.Row = 12;
            app.StatusLabel.Layout.Column = [1, 2];
            
            % --- PANEL DERECHO (VISUALIZACIÓN Y LOGS) ---
            % Contenedor sin bordes para alojar el grid layout del lado derecho
            rightContainer = uipanel(mainLayout, ...
                'BorderType', 'none', ...
                'BackgroundColor', [0.12 0.12 0.14]);
            
            rightPanel = uigridlayout(rightContainer, [2, 1]);
            rightPanel.RowHeight = {'1x', 160};
            rightPanel.RowSpacing = 15;
            rightPanel.Padding = [0, 0, 0, 0];
            
            % 1. Gráfico (Axes) con estilo oscuro
            app.Axes = uiaxes(rightPanel, ...
                'BackgroundColor', [0.15 0.15 0.18], ...
                'XColor', [0.8 0.8 0.8], 'YColor', [0.8 0.8 0.8], ...
                'GridColor', [0.5 0.5 0.5], 'GridAlpha', 0.3);
            app.Axes.Title.String = 'Trayectoria y Estado del Robot 2R';
            app.Axes.Title.Color = [0.95 0.95 0.95];
            app.Axes.XLabel.String = 'X (metros)';
            app.Axes.YLabel.String = 'Y (metros)';
            axis(app.Axes, 'equal');
            grid(app.Axes, 'on');
            hold(app.Axes, 'on');
            
            % Límites físicos
            app.Axes.XLim = [-0.1, 0.5];
            app.Axes.YLim = [-0.1, 0.5];
            
            % Graficar alcances máximos y mínimos
            theta_reach = linspace(0, pi/2, 100);
            r_max = app.l1 + app.l2;
            r_min = app.l2 - app.l1;
            plot(app.Axes, r_max*cos(theta_reach), r_max*sin(theta_reach), '--', 'Color', [0.4 0.4 0.45], 'LineWidth', 1);
            plot(app.Axes, r_min*cos(theta_reach), r_min*sin(theta_reach), '--', 'Color', [0.4 0.4 0.45], 'LineWidth', 1);
            text(app.Axes, 0.32, 0.32, 'Límite Alcance', 'Color', [0.5 0.5 0.55], 'FontSize', 9);
            
            % 2. Log de Consola
            app.LogTextArea = uitextarea(rightPanel, ...
                'BackgroundColor', [0.08 0.08 0.1], ...
                'FontColor', [0.4 0.9 0.4], ...
                'FontName', 'Courier New', ...
                'FontSize', 9, ...
                'Editable', 'off');
        end
        
        function toggleInfinite(app, isChecked)
            % Activa o desactiva el campo de edición de ciclos
            if isChecked
                app.CyclesEdit.Enable = 'off';
            else
                app.CyclesEdit.Enable = 'on';
            end
        end
        
        function refreshPorts(app)
            % Buscar puertos seriales disponibles en el sistema
            ports = serialportlist("available");
            if isempty(ports)
                app.PortDropdown.Items = {'No detectados'};
                app.PortDropdown.Enable = 'off';
                app.ConnectButton.Enable = 'off';
            else
                app.PortDropdown.Items = cellstr(ports);
                app.PortDropdown.Enable = 'on';
                app.ConnectButton.Enable = 'on';
            end
        end
        
        function toggleConnection(app)
            % Conecta o desconecta del puerto serial seleccionado
            if isempty(app.SerialObj)
                selectedPort = app.PortDropdown.Value;
                try
                    app.StatusLabel.Text = ['Conectando a ' selectedPort '...'];
                    app.StatusLabel.FontColor = [0.9 0.9 0.4];
                    drawnow;
                    
                    % Abrir puerto a 115200 baudios
                    app.SerialObj = serialport(selectedPort, 115200, 'Timeout', 5);
                    
                    % Configurar callback por salto de línea
                    configureCallback(app.SerialObj, "lf", @app.readSerialData);
                    
                    app.ConnectButton.Text = 'Desconectar Serial';
                    app.ConnectButton.BackgroundColor = [0.7 0.25 0.25];
                    app.StatusLabel.Text = ['Conectado a ' selectedPort];
                    app.StatusLabel.FontColor = [0.4 0.9 0.4];
                    app.LogTextArea.Value = [{'--- Puerto abierto con éxito ---'}; app.LogTextArea.Value];
                catch ME
                    app.StatusLabel.Text = 'Error de conexión';
                    app.StatusLabel.FontColor = [0.9 0.2 0.2];
                    app.LogTextArea.Value = [[{'ERROR: '}; {ME.message}]; app.LogTextArea.Value];
                    app.SerialObj = [];
                end
            else
                % Cerrar puerto
                try
                    configureCallback(app.SerialObj, "off");
                    delete(app.SerialObj);
                catch
                end
                app.SerialObj = [];
                app.ConnectButton.Text = 'Conectar Serial';
                app.ConnectButton.BackgroundColor = [0.2 0.5 0.3];
                app.StatusLabel.Text = 'Estado: Desconectado';
                app.StatusLabel.FontColor = [0.9 0.9 0.4];
                app.LogTextArea.Value = [{'--- Puerto cerrado ---'}; app.LogTextArea.Value];
            end
        end
        
        function calculateTrajectory(app)
            % Obtener parámetros desde la UI
            petals = app.PetalsSpinner.Value;
            speed = app.SpeedEdit.Value;
            scale = app.ScaleEdit.Value;
            rotation = app.RotationEdit.Value;
            cycles = app.CyclesEdit.Value;
            isInfinite = app.InfiniteCheckbox.Value;
            
            app.StatusLabel.Text = 'Calculando trayectoria matemática...';
            drawnow;
            
            try
                % Llamar a la función adaptada
                [x_ideal, y_ideal, ~, ~] = setup_proyecto_2R_v2(petals, speed, scale, rotation, cycles, isInfinite);
                
                app.IdealX = x_ideal;
                app.IdealY = y_ideal;
                
                % Dibujar trayectoria ideal
                if isempty(app.IdealPlotLine) || ~isvalid(app.IdealPlotLine)
                    app.IdealPlotLine = plot(app.Axes, x_ideal, y_ideal, 'c--', 'LineWidth', 1.5, 'DisplayName', 'Ideal');
                else
                    set(app.IdealPlotLine, 'XData', x_ideal, 'YData', y_ideal);
                end
                
                app.StatusLabel.Text = 'Trayectoria calculada y graficada!';
                app.StatusLabel.FontColor = [0.4 0.8 0.9];
            catch ME
                app.StatusLabel.Text = 'Error en el cálculo matemático';
                app.StatusLabel.FontColor = [0.9 0.2 0.2];
                app.LogTextArea.Value = [[{'ERROR EN CÁLCULO: '}; {ME.message}]; app.LogTextArea.Value];
            end
        end
        
        function uploadFirmware(app)
            % 1. Guardar y regenerar trayectoria_trebol.h llamando a la generación
            app.calculateTrajectory();
            if isempty(app.IdealX)
                uialert(app.Figure, 'No se pudo generar la trayectoria para la subida.', 'Error de Cálculo');
                return;
            end
            
            % 2. Cerrar puerto serial si está abierto (PlatformIO necesita el puerto libre)
            serialAbierto = ~isempty(app.SerialObj);
            puertoAnterior = '';
            if serialAbierto
                puertoAnterior = app.PortDropdown.Value;
                app.toggleConnection(); % Cierra
            end
            
            % Cambiar cursor e interfaz a estado ocupado
            set(app.Figure, 'Pointer', 'watch');
            app.StatusLabel.Text = 'Compilando y subiendo firmware a ESP32...';
            app.StatusLabel.FontColor = [0.9 0.6 0.2];
            drawnow;
            
            % Asegurar que estamos en el directorio de la aplicación para ejecutar pio run
            appDir = fileparts(mfilename('fullpath'));
            currentDir = pwd;
            cd(appDir);
            
            try
                % Ejecutar PlatformIO Core usando la ruta absoluta descubierta
                pioPath = 'C:\Users\jesus\.platformio\penv\Scripts\pio.exe';
                cmd = sprintf('"%s" run -t upload 2>&1', pioPath);
                
                app.LogTextArea.Value = [{'--- Iniciando PlataformIO Upload ---'}; app.LogTextArea.Value];
                drawnow;
                
                [status, cmdout] = system(cmd);
                
                % Agregar salida del compilador a la consola de la GUI
                logLines = splitlines(cmdout);
                app.LogTextArea.Value = [logLines; app.LogTextArea.Value];
                
                if status == 0
                    app.StatusLabel.Text = '¡Carga completada exitosamente!';
                    app.StatusLabel.FontColor = [0.3 0.9 0.3];
                else
                    app.StatusLabel.Text = 'Fallo en la carga del Firmware. Ver log.';
                    app.StatusLabel.FontColor = [0.9 0.2 0.2];
                end
            catch ME
                app.StatusLabel.Text = 'Error ejecutando PlatformIO';
                app.StatusLabel.FontColor = [0.9 0.2 0.2];
                app.LogTextArea.Value = [[{'ERROR DE COMPILACIÓN: '}; {ME.message}]; app.LogTextArea.Value];
            end
            
            % Restaurar directorio anterior
            cd(currentDir);
            set(app.Figure, 'Pointer', 'arrow');
            
            % Intentar reconectar el puerto serial automáticamente
            if serialAbierto
                app.PortDropdown.Value = puertoAnterior;
                app.toggleConnection(); % Abre
            end
        end
        
        function sendSerialCommand(app, cmd)
            % Envía un comando por Serial
            if isempty(app.SerialObj)
                uialert(app.Figure, 'Por favor, conecta el puerto serial antes de enviar comandos.', 'Desconectado');
                return;
            end
            
            try
                writeline(app.SerialObj, cmd);
                
                if cmd == 'T'
                    app.StatusLabel.Text = 'Dibujo iniciado (T)';
                    app.StatusLabel.FontColor = [0.4 0.9 0.4];
                    % Limpiar el gráfico del robot anterior para empezar a pintar el nuevo
                    app.ActualX = [];
                    app.ActualY = [];
                    if ~isempty(app.RealPlotLine) && isvalid(app.RealPlotLine)
                        set(app.RealPlotLine, 'XData', NaN, 'YData', NaN);
                    end
                elseif cmd == 'X'
                    app.StatusLabel.Text = 'Movimiento Abortado por el Usuario (X)';
                    app.StatusLabel.FontColor = [0.9 0.2 0.2];
                elseif cmd == 'G'
                    app.StatusLabel.Text = 'Retornando suavemente a Home (G)...';
                    app.StatusLabel.FontColor = [0.9 0.9 0.3];
                end
            catch ME
                app.StatusLabel.Text = 'Error al enviar comando';
                app.StatusLabel.FontColor = [0.9 0.2 0.2];
                app.LogTextArea.Value = [[{'ERROR SERIAL: '}; {ME.message}]; app.LogTextArea.Value];
            end
        end
        
        function readSerialData(app, src, ~)
            % Callback del puerto serial ejecutado al recibir un salto de línea
            try
                line = readline(src);
                % Filtrar retornos de carro y espacios extras
                line = strtrim(line);
                
                % Agregar al visor de log
                app.LogTextArea.Value = [app.LogTextArea.Value; {line}];
                
                % Limitar tamaño del log para evitar degradar rendimiento
                if length(app.LogTextArea.Value) > 150
                    app.LogTextArea.Value = app.LogTextArea.Value(end-149:end);
                end
                scroll(app.LogTextArea, "bottom");
                
                % Parsear si la línea contiene datos del robot ("DATA:index,total,q1,q2,q1_ref,q2_ref")
                if startsWith(line, "DATA:")
                    tokens = sscanf(line, "DATA:%d,%d,%f,%f,%f,%f");
                    if length(tokens) == 6
                        idx = tokens(1);
                        total_wps = tokens(2);
                        q1 = tokens(3);
                        q2 = tokens(4);
                        
                        % Calcular coordenadas cartesianas mediante Cinemática Directa (CD)
                        x_real = app.l1*cos(q1) + app.l2*cos(q1 + q2);
                        y_real = app.l1*sin(q1) + app.l2*sin(q1 + q2);
                        
                        % Almacenar coordenadas reales
                        app.ActualX = [app.ActualX, x_real];
                        app.ActualY = [app.ActualY, y_real];
                        
                        % Actualizar línea de trayectoria real
                        if isempty(app.RealPlotLine) || ~isvalid(app.RealPlotLine)
                            app.RealPlotLine = plot(app.Axes, app.ActualX, app.ActualY, 'r-', 'LineWidth', 2, 'DisplayName', 'Real');
                        else
                            set(app.RealPlotLine, 'XData', app.ActualX, 'YData', app.ActualY);
                        end
                        
                        % Actualizar el dibujo físico de los eslabones en vivo
                        x_elbow = app.l1*cos(q1);
                        y_elbow = app.l1*sin(q1);
                        if isempty(app.ArmLine) || ~isvalid(app.ArmLine)
                            app.ArmLine = plot(app.Axes, [0, x_elbow, x_real], [0, y_elbow, y_real], ...
                                'o-', 'LineWidth', 4, 'MarkerSize', 8, ...
                                'MarkerFaceColor', [0.8 0.8 0.8], 'Color', [0.3 0.8 0.3], 'DisplayName', 'Eslabones');
                        else
                            set(app.ArmLine, 'XData', [0, x_elbow, x_real], 'YData', [0, y_elbow, y_real]);
                        end
                        
                        % Actualizar la etiqueta de estado según la fase
                        if idx == -1
                            % Estamos retornando a home
                            home_step = total_wps;
                            pct = round((home_step * 100) / 400); % HOME_STEPS = 400
                            app.StatusLabel.Text = sprintf('Retornando a Home... %d%%', min(pct, 100));
                            app.StatusLabel.FontColor = [0.9 0.9 0.3];
                        else
                            pct = round((idx * 100) / total_wps);
                            app.StatusLabel.Text = sprintf('Dibujando Trébol... %d%% (WP %d/%d)', min(pct, 100), idx, total_wps);
                            app.StatusLabel.FontColor = [0.4 0.9 0.4];
                        end
                        drawnow limitrate;
                    end
                end
            catch ME
                % Silencioso para evitar inundar de errores el callback
                disp(['Error en callback de puerto serial: ' ME.message]);
            end
        end
        
        function clearGUI(app)
            % Limpia los datos de las trayectorias e interfaz
            app.ActualX = [];
            app.ActualY = [];
            app.IdealX = [];
            app.IdealY = [];
            
            % Resetear líneas
            if ~isempty(app.IdealPlotLine) && isvalid(app.IdealPlotLine)
                set(app.IdealPlotLine, 'XData', NaN, 'YData', NaN);
            end
            if ~isempty(app.RealPlotLine) && isvalid(app.RealPlotLine)
                set(app.RealPlotLine, 'XData', NaN, 'YData', NaN);
            end
            
            % Resetear dibujo del brazo a posición horizontal (0,0)
            x_elbow = app.l1;
            x_ee = app.l1 + app.l2;
            if isempty(app.ArmLine) || ~isvalid(app.ArmLine)
                app.ArmLine = plot(app.Axes, [0, x_elbow, x_ee], [0, 0, 0], ...
                    'o-', 'LineWidth', 4, 'MarkerSize', 8, ...
                    'MarkerFaceColor', [0.8 0.8 0.8], 'Color', [0.3 0.8 0.3], 'DisplayName', 'Eslabones');
            else
                set(app.ArmLine, 'XData', [0, x_elbow, x_ee], 'YData', [0, 0, 0]);
            end
            
            app.LogTextArea.Value = {'--- Consola limpia ---'};
            app.StatusLabel.Text = 'Interfaz Limpia';
            app.StatusLabel.FontColor = [0.8 0.8 0.8];
        end
    end
end


classdef app1 < matlab.apps.AppBase

    % Public UI components
    properties (Access = public)
        UIFigure matlab.ui.Figure
        MainTabGroup matlab.ui.container.TabGroup
        DashboardTab matlab.ui.container.Tab
        AutoErrorTab matlab.ui.container.Tab

        % Connection panel
        ConnectionPanel matlab.ui.container.Panel
        IPLabel matlab.ui.control.Label
        IPEditField matlab.ui.control.EditField
        PortLabel matlab.ui.control.Label
        PortEditField matlab.ui.control.NumericEditField
        ConnectButton matlab.ui.control.Button
        DisconnectButton matlab.ui.control.Button
        ConnectionStatusLabel matlab.ui.control.Label
        CameraLampButton matlab.ui.control.Button
        CameraLampStatusLabel matlab.ui.control.Label

        % Robot status panel
        StatusPanel matlab.ui.container.Panel
        RobotStateLabel matlab.ui.control.Label
        LineStatusLabel matlab.ui.control.Label
        LineLamp matlab.ui.control.Lamp

        % Telemetry panel
        TelemetryPanel matlab.ui.container.Panel
        VelocityLabel matlab.ui.control.Label
        VelocityValue matlab.ui.control.NumericEditField
        MassLabel matlab.ui.control.Label
        MassValue matlab.ui.control.NumericEditField
        ErrorLabel matlab.ui.control.Label
        ErrorValue matlab.ui.control.NumericEditField
        WSensorADCLabel matlab.ui.control.Label
        WSensorADCValue matlab.ui.control.EditField

        % Telemetry plot panel
        TelemetryPlotPanel matlab.ui.container.Panel
        VelocityAxes matlab.ui.control.UIAxes
        MassAxes matlab.ui.control.UIAxes
        LineErrorAxes matlab.ui.control.UIAxes
        AutoErrorAxes matlab.ui.control.UIAxes

        % Live Pixy2 line vector
        LineVectorPanel matlab.ui.container.Panel
        LineVectorAxes matlab.ui.control.UIAxes
        LineVectorStatusLabel matlab.ui.control.Label
        LineVectorCoordinatesLabel matlab.ui.control.Label

        % Control panel
        ControlPanel matlab.ui.container.Panel
        StartButton matlab.ui.control.Button
        ManualVelocityLabel matlab.ui.control.Label
        ManualVelocityField matlab.ui.control.NumericEditField
        ManualAngleLabel matlab.ui.control.Label
        ManualAngleField matlab.ui.control.NumericEditField
        ManualButton matlab.ui.control.Button
        ResetButton matlab.ui.control.Button

        % Temporary Lyapunov controller tuning
        TuningPanel matlab.ui.container.Panel
        K2Label matlab.ui.control.Label
        K2Field matlab.ui.control.NumericEditField
        K3Label matlab.ui.control.Label
        K3Field matlab.ui.control.NumericEditField
        ApplyGainsButton matlab.ui.control.Button
        GainsStatusLabel matlab.ui.control.Label

        % Firmware OTA panel
        OTAPanel matlab.ui.container.Panel
        FirmwareBrowseButton matlab.ui.control.Button
        FirmwarePathField matlab.ui.control.EditField
        FirmwareSizeLabel matlab.ui.control.Label
        FirmwareUploadButton matlab.ui.control.Button
        FirmwareStatusLabel matlab.ui.control.Label
        OTAProgressTrack matlab.ui.container.Panel
        OTAProgressFill matlab.ui.container.Panel
        OTAProgressLabel matlab.ui.control.Label

        % Log panel
        LogPanel matlab.ui.container.Panel
        LogTextArea matlab.ui.control.TextArea
    end

    % Private properties
    properties (Access = private)

        TcpClient = []
        IsConnected = false
        CameraLampState = -1
        ControllerGainsSynced = false
        PendingControllerGains = []
        ControllerGainsSentAt = []
        ControllerGainsAckTimeout = 5
    
        % Telemetry watchdog
        LastTelemetryTime = []
        LastFeedbackLogTime = []
        ConnectionWatchdog = []
    
        TelemetryTimeout = 1.5

        SelectedFirmwarePath = ''

        TelemetryStartTime = []
        TelemetryTimeHistory = []
        VelocityHistory = []
        MassHistory = []
        AutoErrorStartTime = []
        AutoErrorTimeHistory = []
        AutoErrorHistory = []
        IsAutoErrorRecording = false
        VelocityPlotLine = []
        MassPlotLine = []
        LineErrorPlotLine = []
        AutoErrorPlotLine = []
        LineVectorArrow = []
        LineVectorStartMarker = []
        LineVectorXLimits = [-120 120]
        LineVectorYLimits = [-100 100]
        MaxTelemetryHistory = 300
    
    end
    % UI creation
    methods (Access = private)
        function handleConnectionLost(app, message)

            if ~app.IsConnected
                return;
            end
        
            if app.IsAutoErrorRecording
                app.IsAutoErrorRecording = false;
                title(app.LineErrorAxes, ...
                    'AUTO RUN LINE ERROR - CONNECTION LOST');
                title(app.AutoErrorAxes, ...
                    'FULL AUTO RUN LINE ERROR - CONNECTION LOST');
            end
            app.IsConnected = false;
            app.LastTelemetryTime = [];
            app.LastFeedbackLogTime = [];
        
            % Stop watchdog
            if ~isempty(app.ConnectionWatchdog)
                stop(app.ConnectionWatchdog);
                delete(app.ConnectionWatchdog);
                app.ConnectionWatchdog = [];
            end
        
            % Disable TCP callback
            if ~isempty(app.TcpClient)
                try
                    configureCallback(app.TcpClient, "off");
                catch
                end
        
                app.TcpClient = [];
            end
        
            % Update connection interface
            app.ConnectionStatusLabel.Text = ...
                'Connection: LOST';
        
            app.ConnectionStatusLabel.FontColor = ...
                [0.85 0.1 0.1];
        
            app.ConnectButton.Enable = 'on';
            app.DisconnectButton.Enable = 'off';
            app.StartButton.Enable = 'off';
            app.ManualButton.Enable = 'off';
            app.ResetButton.Enable = 'off';
            resetCameraLamp(app);
            resetControllerGains(app);
        
            % Update robot display
            app.RobotStateLabel.Text = 'NO DATA';
            app.WSensorADCValue.Value = '--';
            app.RobotStateLabel.FontColor = [0.85 0.1 0.1];
        
            app.LineLamp.Color = [0.6 0.6 0.6];
            app.LineStatusLabel.Text = 'Line: UNKNOWN';
            clearLineVectorPlot(app, 'Vector: NO CONNECTION');
        
            addLog(app, message);
        
        end

        function connectionWatchdog(app)

            if ~app.IsConnected || isempty(app.LastTelemetryTime)
                return;
            end
        
            elapsedTime = seconds( ...
                datetime('now') - app.LastTelemetryTime);
        
            if elapsedTime > app.TelemetryTimeout
        
                handleConnectionLost(app, ...
                    'Telemetry timeout. ESP32 may be disconnected.');
        
            end
        
        end

        function result = isFiniteScalar(app, value)
            result = isnumeric(value) && isscalar(value) && ...
                ~isnan(value) && ~isinf(value);
        end

        function receiveTelemetry(app, src)

            try
                % Read one complete JSON line
                jsonLine = readline(src);
            catch ME
                handleConnectionLost(app, ...
                    ['TCP receive failed: ' ME.message]);
                return;
            end

            try
                % Decode JSON
                data = jsondecode(char(jsonLine));
            catch ME
                addLog(app, ['Invalid telemetry JSON: ' ME.message]);
                return;
            end

            try
                % Check message type
                if ~isfield(data, 'type') || ...
                        ~strcmp(data.type, 'telemetry')
                    return;
                end

                % Update last valid telemetry reception time
                app.LastTelemetryTime = datetime('now');
        
                % Update velocity
                if isfield(data, 'velocity_mps')
                    app.VelocityValue.Value = data.velocity_mps;
                end
        
                logFeedbackDiagnostics(app, data);
                updateCameraLamp(app, data);
                updateControllerGains(app, data);

                % Update payload mass
                if isfield(data, 'payload_mass_kg')
                    app.MassValue.Value = data.payload_mass_kg;
                end
        
                % Update raw weight-sensor ADC in every robot state.
                app.WSensorADCValue.Value = '--';
                if isfield(data, 'wsensor_adc') && ...
                        isFiniteScalar(app, data.wsensor_adc) && ...
                        data.wsensor_adc >= 0 && data.wsensor_adc <= 4095 && ...
                        data.wsensor_adc == fix(data.wsensor_adc)
                    app.WSensorADCValue.Value = sprintf('%d', data.wsensor_adc);
                end

                % Update line error
                if isfield(data, 'line_error_mm')
                    app.ErrorValue.Value = data.line_error_mm;
                end
        
                % Update line detection
                if isfield(data, 'line_detected')
        
                    if data.line_detected
                        app.LineLamp.Color = [0 0.8 0];
                        app.LineStatusLabel.Text = 'Line: DETECTED';
                    else
                        app.LineLamp.Color = [0.8 0.1 0.1];
                        app.LineStatusLabel.Text = 'Line: NOT DETECTED';
                    end
        
                end
        
                % Update robot state
                if isfield(data, 'state')
        
                    robotState = char(data.state);
        
                    app.RobotStateLabel.Text = robotState;
        
                    switch robotState
        
                        case 'IDLE'
                            app.RobotStateLabel.FontColor = [0.2 0.55 0.3];
        
                        case 'RUNNING'
                            app.RobotStateLabel.FontColor = [0.1 0.4 0.85];

                        case 'MANUAL'
                            app.RobotStateLabel.FontColor = [0.55 0.2 0.75];
        
                        case 'MEASURING'
                            app.RobotStateLabel.FontColor = [0.85 0.55 0.1];
        
                        case 'DONE'
                            app.RobotStateLabel.FontColor = [0.1 0.6 0.2];
        
                        case 'PAUSED'
                            app.RobotStateLabel.FontColor = [0.85 0.55 0.1];
        
                        case 'ERROR'
                            app.RobotStateLabel.FontColor = [0.85 0.1 0.1];
        
                        otherwise
                            app.RobotStateLabel.FontColor = [0 0 0];
        
                    end
        
                end

                updateAutoRunErrorPlot(app, data);
                updateLineVectorPlot(app, data);
                updateTelemetryPlot(app, data);
            
            catch ME
                addLog(app, ['Telemetry error: ' ME.message]);
            end
        
        end
        function logFeedbackDiagnostics(app, data)
            fields = {'motor_speed_rpm', 'displacement_mm', 'velocity_mps'};
            for index = 1:numel(fields)
                if ~isfield(data, fields{index}) || ...
                        ~isFiniteScalar(app, data.(fields{index}))
                    return;
                end
            end
            nowTime = app.LastTelemetryTime;
            if ~isempty(app.LastFeedbackLogTime) && ...
                    seconds(nowTime - app.LastFeedbackLogTime) < 1
                return;
            end
            app.LastFeedbackLogTime = nowTime;
            addLog(app, sprintf( ...
                'SPI feedback: motor=%d rpm, distance=%u mm, velocity=%.3f m/s', ...
                data.motor_speed_rpm, data.displacement_mm, data.velocity_mps));
        end

        function resetCameraLamp(app)
            app.CameraLampState = -1;
            app.CameraLampButton.Enable = 'off';
            app.CameraLampButton.Text = 'TURN LAMP ON';
            app.CameraLampButton.BackgroundColor = [0.85 0.85 0.85];
            app.CameraLampStatusLabel.Text = 'Pixy lamp: UNKNOWN';
        end

        function updateCameraLamp(app, data)
            if ~isfield(data, 'camera_lamp_on') || ...
                    ~isFiniteScalar(app, data.camera_lamp_on) || ...
                    ~ismember(data.camera_lamp_on, [-1 0 1])
                return;
            end
            app.CameraLampState = data.camera_lamp_on;
            if app.IsConnected
                app.CameraLampButton.Enable = 'on';
            end
            if app.CameraLampState == 1
                app.CameraLampButton.Text = 'TURN LAMP OFF';
                app.CameraLampButton.BackgroundColor = [1 0.8 0.25];
                app.CameraLampStatusLabel.Text = 'Pixy lamp: ON';
            else
                app.CameraLampButton.Text = 'TURN LAMP ON';
                app.CameraLampButton.BackgroundColor = [0.85 0.85 0.85];
                if app.CameraLampState == 0
                    app.CameraLampStatusLabel.Text = 'Pixy lamp: OFF';
                else
                    app.CameraLampStatusLabel.Text = 'Pixy lamp: UNKNOWN';
                end
            end
        end

        function cameraLampButtonPushed(app)
            if ~app.IsConnected || isempty(app.TcpClient)
                addLog(app, 'Error: TCP is not connected.');
                return;
            end
            try
                on = double(app.CameraLampState ~= 1);
                command = jsonencode(struct('cmd', 'LAMP', 'on', on));
                writeline(app.TcpClient, command);
                stateText = 'OFF';
                if on == 1
                    stateText = 'ON';
                end
                addLog(app, ['Pixy lamp command sent: ' stateText '.']);
            catch ME
                handleConnectionLost(app, ['Lamp send failed: ' ME.message]);
            end
        end

        function resetControllerGains(app)
            app.ControllerGainsSynced = false;
            app.PendingControllerGains = [];
            app.ControllerGainsSentAt = [];
            app.ApplyGainsButton.Enable = 'off';
            app.GainsStatusLabel.Text = 'Active gains: UNKNOWN';
            app.GainsStatusLabel.FontColor = [0.35 0.35 0.4];
        end

        function updateControllerGains(app, data)
            if ~isfield(data, 'controller_k2') || ~isfield(data, 'controller_k3') || ...
                    ~isFiniteScalar(app, data.controller_k2) || ...
                    ~isFiniteScalar(app, data.controller_k3) || ...
                    data.controller_k2 < 0 || data.controller_k3 < 0 || ...
                    ~isFiniteScalar(app, single(data.controller_k2)) || ...
                    ~isFiniteScalar(app, single(data.controller_k3))
                app.ApplyGainsButton.Enable = 'off';
                app.GainsStatusLabel.Text = 'Gains unavailable: update ESP32 firmware.';
                return;
            end
            active = double(single([data.controller_k2 data.controller_k3]));
            if ~app.ControllerGainsSynced
                app.K2Field.Value = active(1);
                app.K3Field.Value = active(2);
                app.ControllerGainsSynced = true;
            end
            if app.IsConnected
                app.ApplyGainsButton.Enable = 'on';
            end
            activeText = sprintf('K2=%.6g, K3=%.6g', active(1), active(2));
            if ~isempty(app.PendingControllerGains)
                if all(single(active) == single(app.PendingControllerGains))
                    app.PendingControllerGains = [];
                    app.GainsStatusLabel.Text = ['Applied: ' activeText];
                    app.GainsStatusLabel.FontColor = [0.1 0.6 0.2];
                    addLog(app, ['Controller gains applied: ' activeText]);
                elseif seconds(datetime('now') - app.ControllerGainsSentAt) > app.ControllerGainsAckTimeout
                    app.PendingControllerGains = [];
                    app.GainsStatusLabel.Text = ['Not confirmed; active ' activeText];
                    app.GainsStatusLabel.FontColor = [0.8 0.35 0.1];
                    addLog(app, ['Tuning not confirmed; ESP32 reports ' activeText]);
                end
            else
                app.GainsStatusLabel.Text = ['Active: ' activeText];
                app.GainsStatusLabel.FontColor = [0.35 0.35 0.4];
            end
        end

        function applyGainsButtonPushed(app)
            if ~app.IsConnected || isempty(app.TcpClient) || ~app.ControllerGainsSynced
                addLog(app, 'Controller tuning: connect and wait for gain telemetry.');
                return;
            end
            k2 = app.K2Field.Value;
            k3 = app.K3Field.Value;
            if ~isFiniteScalar(app, k2) || ~isFiniteScalar(app, k3) || ...
                    k2 < 0 || k3 < 0 || ...
                    k2 > double(realmax('single')) || k3 > double(realmax('single'))
                addLog(app, 'K2 and K3 must be finite, nonnegative controller gains.');
                return;
            end
            try
                writeline(app.TcpClient, jsonencode(struct('cmd', 'TUNE', 'k2', k2, 'k3', k3)));
                app.PendingControllerGains = [k2 k3];
                app.ControllerGainsSentAt = datetime('now');
                app.GainsStatusLabel.Text = 'Waiting for ESP32 to apply gains...';
                app.GainsStatusLabel.FontColor = [0.1 0.4 0.85];
                addLog(app, sprintf('Tuning sent: K2=%.6g, K3=%.6g.', k2, k3));
            catch ME
                handleConnectionLost(app, ['Tuning send failed: ' ME.message]);
            end
        end

        function createComponents(app)

            % Main window
            app.UIFigure = uifigure('Visible', 'off');
            app.UIFigure.Position = [100 20 1280 920];
            app.UIFigure.Name = 'Line Following Robot Monitor';
            app.UIFigure.Color = [0.94 0.95 0.97];

            app.MainTabGroup = uitabgroup(app.UIFigure);
            app.MainTabGroup.Position = [0 0 1280 920];
            app.DashboardTab = uitab(app.MainTabGroup, ...
                'Title', 'DASHBOARD');
            app.AutoErrorTab = uitab(app.MainTabGroup, ...
                'Title', 'AUTO ERROR (FULL RUN)');

            %% Main title
            titleLabel = uilabel(app.DashboardTab);
            titleLabel.Position = [20 835 1240 35];
            titleLabel.Text = 'LINE FOLLOWING ROBOT';
            titleLabel.FontSize = 24;
            titleLabel.FontWeight = 'bold';
            titleLabel.HorizontalAlignment = 'center';

            subtitleLabel = uilabel(app.DashboardTab);
            subtitleLabel.Position = [20 810 1240 22];
            subtitleLabel.Text = 'ESP32 Wi-Fi Monitoring and Control System';
            subtitleLabel.FontSize = 12;
            subtitleLabel.FontColor = [0.35 0.35 0.4];
            subtitleLabel.HorizontalAlignment = 'center';

            %% 1. Connection panel
            app.ConnectionPanel = uipanel(app.DashboardTab);
            app.ConnectionPanel.Title = 'CONNECTION';
            app.ConnectionPanel.FontWeight = 'bold';
            app.ConnectionPanel.Position = [20 685 860 110];

            app.IPLabel = uilabel(app.ConnectionPanel);
            app.IPLabel.Position = [20 48 60 22];
            app.IPLabel.Text = 'IP Address';

            app.IPEditField = uieditfield(app.ConnectionPanel, 'text');
            app.IPEditField.Position = [90 48 170 25];
            app.IPEditField.Value = '192.168.4.1';

            app.PortLabel = uilabel(app.ConnectionPanel);
            app.PortLabel.Position = [285 48 45 22];
            app.PortLabel.Text = 'Port';

            app.PortEditField = uieditfield(app.ConnectionPanel, 'numeric');
            app.PortEditField.Position = [335 48 80 25];
            app.PortEditField.Value = 5000;

            app.ConnectButton = uibutton(app.ConnectionPanel, 'push');
            app.ConnectButton.Position = [440 45 110 30];
            app.ConnectButton.Text = 'CONNECT';
            app.ConnectButton.BackgroundColor = [0.2 0.55 0.85];
            app.ConnectButton.FontColor = [1 1 1];
            app.ConnectButton.ButtonPushedFcn = ...
                @(src,event) connectButtonPushed(app);

            app.DisconnectButton = uibutton(app.ConnectionPanel, 'push');
            app.DisconnectButton.Position = [565 45 110 30];
            app.DisconnectButton.Text = 'DISCONNECT';
            app.DisconnectButton.BackgroundColor = [0.8 0.25 0.25];
            app.DisconnectButton.FontColor = [1 1 1];
            app.DisconnectButton.Enable = 'off';
            app.DisconnectButton.ButtonPushedFcn = ...
                @(src,event) disconnectButtonPushed(app);

            app.ConnectionStatusLabel = uilabel(app.ConnectionPanel);
            app.ConnectionStatusLabel.Position = [20 12 600 22];
            app.ConnectionStatusLabel.Text = 'Connection: DISCONNECTED';
            app.ConnectionStatusLabel.FontWeight = 'bold';
            app.ConnectionStatusLabel.FontColor = [0.8 0.15 0.15];

            app.CameraLampButton = uibutton(app.ConnectionPanel, 'push');
            app.CameraLampButton.Position = [695 45 145 30];
            app.CameraLampButton.Text = 'TURN LAMP ON';
            app.CameraLampButton.Enable = 'off';
            app.CameraLampButton.BackgroundColor = [0.85 0.85 0.85];
            app.CameraLampButton.ButtonPushedFcn = ...
                @(src,event) cameraLampButtonPushed(app);

            app.CameraLampStatusLabel = uilabel(app.ConnectionPanel);
            app.CameraLampStatusLabel.Position = [640 12 200 22];
            app.CameraLampStatusLabel.Text = 'Pixy lamp: UNKNOWN';
            app.CameraLampStatusLabel.HorizontalAlignment = 'right';

            %% 2. Robot status panel
            app.StatusPanel = uipanel(app.DashboardTab);
            app.StatusPanel.Title = 'ROBOT STATUS';
            app.StatusPanel.FontWeight = 'bold';
            app.StatusPanel.Position = [20 540 270 125];

            app.RobotStateLabel = uilabel(app.StatusPanel);
            app.RobotStateLabel.Position = [15 55 240 35];
            app.RobotStateLabel.Text = 'IDLE';
            app.RobotStateLabel.FontSize = 25;
            app.RobotStateLabel.FontWeight = 'bold';
            app.RobotStateLabel.FontColor = [0.2 0.55 0.3];
            app.RobotStateLabel.HorizontalAlignment = 'center';

            app.LineStatusLabel = uilabel(app.StatusPanel);
            app.LineStatusLabel.Position = [20 18 130 22];
            app.LineStatusLabel.Text = 'Line: NOT DETECTED';

            app.LineLamp = uilamp(app.StatusPanel);
            app.LineLamp.Position = [205 18 20 20];
            app.LineLamp.Color = [0.6 0.6 0.6];

            %% 3. Telemetry panel
            app.TelemetryPanel = uipanel(app.DashboardTab);
            app.TelemetryPanel.Title = 'ROBOT TELEMETRY';
            app.TelemetryPanel.FontWeight = 'bold';
            app.TelemetryPanel.Position = [310 540 570 125];

            app.VelocityLabel = uilabel(app.TelemetryPanel);
            app.VelocityLabel.Position = [20 65 130 22];
            app.VelocityLabel.Text = 'Velocity (m/s)';

            app.VelocityValue = uieditfield(app.TelemetryPanel, 'numeric');
            app.VelocityValue.Position = [150 62 120 28];
            app.VelocityValue.Value = 0;
            app.VelocityValue.Editable = 'off';

            app.MassLabel = uilabel(app.TelemetryPanel);
            app.MassLabel.Position = [300 65 130 22];
            app.MassLabel.Text = 'Payload mass (kg)';

            app.MassValue = uieditfield(app.TelemetryPanel, 'numeric');
            app.MassValue.Position = [430 62 120 28];
            app.MassValue.Value = 0;
            app.MassValue.Editable = 'off';

            app.ErrorLabel = uilabel(app.TelemetryPanel);
            app.ErrorLabel.Position = [20 20 130 22];
            app.ErrorLabel.Text = 'Line error (mm)';

            app.ErrorValue = uieditfield(app.TelemetryPanel, 'numeric');
            app.ErrorValue.Position = [150 17 120 28];
            app.ErrorValue.Value = 0;
            app.ErrorValue.Editable = 'off';

            app.WSensorADCLabel = uilabel(app.TelemetryPanel);
            app.WSensorADCLabel.Position = [300 20 130 22];
            app.WSensorADCLabel.Text = 'WSensor ADC';

            app.WSensorADCValue = uieditfield(app.TelemetryPanel, 'text');
            app.WSensorADCValue.Position = [430 17 120 28];
            app.WSensorADCValue.Value = '--';
            app.WSensorADCValue.Editable = 'off';

            %% 4. Telemetry plot panel
            app.TelemetryPlotPanel = uipanel(app.DashboardTab);
            app.TelemetryPlotPanel.Title = ...
                'TELEMETRY HISTORY AND FULL AUTO RUN ERROR';
            app.TelemetryPlotPanel.FontWeight = 'bold';
            app.TelemetryPlotPanel.Position = [20 390 860 140];

            app.VelocityAxes = uiaxes(app.TelemetryPlotPanel);
            app.VelocityAxes.Position = [15 5 265 105];
            title(app.VelocityAxes, 'Velocity');
            xlabel(app.VelocityAxes, 'Time (s)');
            ylabel(app.VelocityAxes, 'm/s');
            grid(app.VelocityAxes, 'on');
            app.VelocityPlotLine = plot(app.VelocityAxes, NaN, NaN, ...
                'Color', [0.1 0.4 0.85], 'LineWidth', 1.5);
            xlim(app.VelocityAxes, [0 10]);

            app.MassAxes = uiaxes(app.TelemetryPlotPanel);
            app.MassAxes.Position = [297 5 265 105];
            title(app.MassAxes, 'Payload Mass');
            xlabel(app.MassAxes, 'Time (s)');
            ylabel(app.MassAxes, 'kg');
            grid(app.MassAxes, 'on');
            app.MassPlotLine = plot(app.MassAxes, NaN, NaN, ...
                'Color', [0.15 0.65 0.3], 'LineWidth', 1.5);
            xlim(app.MassAxes, [0 10]);

            app.LineErrorAxes = uiaxes(app.TelemetryPlotPanel);
            app.LineErrorAxes.Position = [579 5 265 105];
            title(app.LineErrorAxes, 'AUTO RUN LINE ERROR');
            xlabel(app.LineErrorAxes, 'Time since START (s)');
            ylabel(app.LineErrorAxes, 'mm');
            grid(app.LineErrorAxes, 'on');
            app.LineErrorPlotLine = plot(app.LineErrorAxes, NaN, NaN, ...
                'Color', [0.85 0.4 0.1], 'LineWidth', 1.5);
            xlim(app.LineErrorAxes, [0 10]);

            app.AutoErrorAxes = uiaxes(app.AutoErrorTab);
            app.AutoErrorAxes.Position = [55 55 1170 780];
            app.AutoErrorAxes.FontSize = 14;
            app.AutoErrorAxes.LineWidth = 1.2;
            title(app.AutoErrorAxes, 'FULL AUTO RUN LINE ERROR', ...
                'FontSize', 20);
            xlabel(app.AutoErrorAxes, 'Time since START (s)', ...
                'FontSize', 16);
            ylabel(app.AutoErrorAxes, 'Line error (mm)', ...
                'FontSize', 16);
            grid(app.AutoErrorAxes, 'on');
            app.AutoErrorPlotLine = plot(app.AutoErrorAxes, NaN, NaN, ...
                'Color', [0.85 0.4 0.1], 'LineWidth', 2.5);
            xlim(app.AutoErrorAxes, [0 10]);

            %% Live line vector after the firmware's pixel2mm conversion
            app.LineVectorPanel = uipanel(app.DashboardTab);
            app.LineVectorPanel.Title = 'LINE VECTOR (mm)';
            app.LineVectorPanel.FontWeight = 'bold';
            app.LineVectorPanel.Position = [900 390 360 405];

            app.LineVectorAxes = uiaxes(app.LineVectorPanel);
            app.LineVectorAxes.Position = [15 100 330 265];
            hold(app.LineVectorAxes, 'on');
            xline(app.LineVectorAxes, 0, '--', ...
                'Color', [0.7 0.7 0.7], 'HandleVisibility', 'off');
            yline(app.LineVectorAxes, 0, '--', ...
                'Color', [0.7 0.7 0.7], 'HandleVisibility', 'off');
            app.LineVectorArrow = quiver(app.LineVectorAxes, ...
                NaN, NaN, NaN, NaN, 0, ...
                'Color', [0.1 0.4 0.85], 'LineWidth', 2, ...
                'MaxHeadSize', 0.4);
            app.LineVectorStartMarker = plot(app.LineVectorAxes, ...
                NaN, NaN, 'o', 'MarkerSize', 6, ...
                'MarkerFaceColor', [0.15 0.65 0.3], ...
                'MarkerEdgeColor', [0.15 0.65 0.3]);
            hold(app.LineVectorAxes, 'off');
            title(app.LineVectorAxes, 'Line vector after pixel2mm');
            xlabel(app.LineVectorAxes, 'X (mm)');
            ylabel(app.LineVectorAxes, 'Y (mm)');
            app.LineVectorAxes.YDir = 'normal';
            app.LineVectorAxes.DataAspectRatio = [1 1 1];
            xlim(app.LineVectorAxes, app.LineVectorXLimits);
            ylim(app.LineVectorAxes, app.LineVectorYLimits);
            grid(app.LineVectorAxes, 'on');

            app.LineVectorStatusLabel = uilabel(app.LineVectorPanel);
            app.LineVectorStatusLabel.Position = [20 65 320 25];
            app.LineVectorStatusLabel.Text = 'Vector: NO DATA';
            app.LineVectorStatusLabel.FontWeight = 'bold';
            app.LineVectorStatusLabel.FontColor = [0.5 0.5 0.5];
            app.LineVectorCoordinatesLabel = uilabel(app.LineVectorPanel);
            app.LineVectorCoordinatesLabel.Position = [20 10 320 45];
            app.LineVectorCoordinatesLabel.Text = sprintf( ...
                'P0 (tail): --\nP1 (arrow head): --');

            %% 5. Control panel
            app.ControlPanel = uipanel(app.DashboardTab);
            app.ControlPanel.Title = 'ROBOT CONTROL';
            app.ControlPanel.FontWeight = 'bold';
            app.ControlPanel.Position = [20 295 860 85];

            app.StartButton = uibutton(app.ControlPanel, 'push');
            app.StartButton.Position = [15 22 135 38];
            app.StartButton.Text = 'START AUTO';
            app.StartButton.FontSize = 15;
            app.StartButton.FontWeight = 'bold';
            app.StartButton.BackgroundColor = [0.15 0.65 0.3];
            app.StartButton.FontColor = [1 1 1];
            app.StartButton.Enable = 'off';
            app.StartButton.ButtonPushedFcn = ...
                @(src,event) startButtonPushed(app);

            app.ManualVelocityLabel = uilabel(app.ControlPanel);
            app.ManualVelocityLabel.Position = [165 31 90 22];
            app.ManualVelocityLabel.Text = 'Velocity (m/s)';

            app.ManualVelocityField = uieditfield( ...
                app.ControlPanel, 'numeric');
            app.ManualVelocityField.Position = [255 27 80 28];
            app.ManualVelocityField.Limits = [0 1.2];
            app.ManualVelocityField.Value = 0;

            app.ManualAngleLabel = uilabel(app.ControlPanel);
            app.ManualAngleLabel.Position = [350 31 95 22];
            app.ManualAngleLabel.Text = 'Turn angle (deg)';

            app.ManualAngleField = uieditfield( ...
                app.ControlPanel, 'numeric');
            app.ManualAngleField.Position = [445 27 80 28];
            app.ManualAngleField.Limits = [-90 90];
            app.ManualAngleField.Value = 0;

            app.ManualButton = uibutton(app.ControlPanel, 'push');
            app.ManualButton.Position = [550 22 160 38];
            app.ManualButton.Text = 'SET MANUAL';
            app.ManualButton.FontWeight = 'bold';
            app.ManualButton.BackgroundColor = [0.55 0.2 0.75];
            app.ManualButton.FontColor = [1 1 1];
            app.ManualButton.Enable = 'off';
            app.ManualButton.ButtonPushedFcn = ...
                @(src,event) manualButtonPushed(app);

            app.ResetButton = uibutton(app.ControlPanel, 'push');
            app.ResetButton.Position = [730 22 110 38];
            app.ResetButton.Text = 'RESET';
            app.ResetButton.FontWeight = 'bold';
            app.ResetButton.BackgroundColor = [0.8 0.2 0.2];
            app.ResetButton.FontColor = [1 1 1];
            app.ResetButton.Enable = 'off';
            app.ResetButton.ButtonPushedFcn = ...
                @(src,event) resetButtonPushed(app);

            % Temporary controller gains fit below the line-vector plot.
            app.TuningPanel = uipanel(app.DashboardTab);
            app.TuningPanel.Title = 'CONTROLLER TUNING (TEMPORARY)';
            app.TuningPanel.FontWeight = 'bold';
            app.TuningPanel.Position = [900 195 360 185];
            app.K2Label = uilabel(app.TuningPanel);
            app.K2Label.Position = [15 120 100 22];
            app.K2Label.Text = 'K2 (lateral)';
            app.K2Field = uieditfield(app.TuningPanel, 'numeric');
            app.K2Field.Position = [120 118 100 28];
            app.K2Field.Limits = [0 double(realmax('single'))];
            app.K2Field.ValueDisplayFormat = '%.6g';
            app.K2Field.Value = 70;
            app.K3Label = uilabel(app.TuningPanel);
            app.K3Label.Position = [15 85 100 22];
            app.K3Label.Text = 'K3 (heading)';
            app.K3Field = uieditfield(app.TuningPanel, 'numeric');
            app.K3Field.Position = [120 83 100 28];
            app.K3Field.Limits = [0 double(realmax('single'))];
            app.K3Field.ValueDisplayFormat = '%.6g';
            app.K3Field.Value = 0.2;
            app.ApplyGainsButton = uibutton(app.TuningPanel, 'push');
            app.ApplyGainsButton.Position = [230 83 115 63];
            app.ApplyGainsButton.Text = 'APPLY K2/K3';
            app.ApplyGainsButton.FontWeight = 'bold';
            app.ApplyGainsButton.Enable = 'off';
            app.ApplyGainsButton.ButtonPushedFcn = ...
                @(src,event) applyGainsButtonPushed(app);
            app.GainsStatusLabel = uilabel(app.TuningPanel);
            app.GainsStatusLabel.Position = [15 43 330 22];
            app.GainsStatusLabel.Text = 'Active gains: UNKNOWN';
            app.GainsStatusLabel.FontSize = 11;
            tuningNote = uilabel(app.TuningPanel);
            tuningNote.Position = [15 12 330 20];
            tuningNote.Text = 'Temporary: resets when ESP32 restarts.';
            tuningNote.FontColor = [0.35 0.35 0.4];

            %% 6. Firmware OTA panel
            app.OTAPanel = uipanel(app.DashboardTab);
            app.OTAPanel.Title = 'FIRMWARE OTA';
            app.OTAPanel.FontWeight = 'bold';
            app.OTAPanel.Position = [20 175 860 105];

            app.FirmwareBrowseButton = uibutton(app.OTAPanel, 'push');
            app.FirmwareBrowseButton.Position = [15 55 95 28];
            app.FirmwareBrowseButton.Text = 'BROWSE';
            app.FirmwareBrowseButton.ButtonPushedFcn = ...
                @(src,event) browseFirmwareButtonPushed(app);

            app.FirmwarePathField = uieditfield(app.OTAPanel, 'text');
            app.FirmwarePathField.Position = [120 56 410 25];
            app.FirmwarePathField.Value = 'No firmware selected';
            app.FirmwarePathField.Editable = 'off';

            app.FirmwareSizeLabel = uilabel(app.OTAPanel);
            app.FirmwareSizeLabel.Position = [540 56 145 25];
            app.FirmwareSizeLabel.Text = 'Size: --';

            app.FirmwareUploadButton = uibutton(app.OTAPanel, 'push');
            app.FirmwareUploadButton.Position = [700 53 140 32];
            app.FirmwareUploadButton.Text = 'UPLOAD FIRMWARE';
            app.FirmwareUploadButton.FontWeight = 'bold';
            app.FirmwareUploadButton.BackgroundColor = [0.2 0.55 0.85];
            app.FirmwareUploadButton.FontColor = [1 1 1];
            app.FirmwareUploadButton.Enable = 'off';
            app.FirmwareUploadButton.ButtonPushedFcn = ...
                @(src,event) uploadFirmwareButtonPushed(app);

            app.FirmwareStatusLabel = uilabel(app.OTAPanel);
            app.FirmwareStatusLabel.Position = [15 29 830 20];
            app.FirmwareStatusLabel.Text = 'Status: Select a .bin firmware file.';
            app.FirmwareStatusLabel.FontColor = [0.35 0.35 0.4];

            app.OTAProgressTrack = uipanel(app.OTAPanel);
            app.OTAProgressTrack.Position = [15 8 690 12];
            app.OTAProgressTrack.BorderType = 'line';
            app.OTAProgressTrack.BackgroundColor = [0.88 0.89 0.91];

            app.OTAProgressFill = uipanel(app.OTAProgressTrack);
            app.OTAProgressFill.Position = [1 1 1 10];
            app.OTAProgressFill.BorderType = 'none';
            app.OTAProgressFill.BackgroundColor = [0.15 0.65 0.3];

            app.OTAProgressLabel = uilabel(app.OTAPanel);
            app.OTAProgressLabel.Position = [715 3 125 20];
            app.OTAProgressLabel.Text = 'Upload: 0%';
            app.OTAProgressLabel.HorizontalAlignment = 'right';

            %% 7. Log panel
            app.LogPanel = uipanel(app.DashboardTab);
            app.LogPanel.Title = 'COMMUNICATION LOG';
            app.LogPanel.FontWeight = 'bold';
            app.LogPanel.Position = [20 20 860 145];

            app.LogTextArea = uitextarea(app.LogPanel);
            app.LogTextArea.Position = [10 10 840 100];
            app.LogTextArea.Value = {'Application initialized.'};
            app.LogTextArea.Editable = 'off';

            % Show window
            app.UIFigure.Visible = 'on';

        end

        function restoreFirmwareSelection(app)

            preferenceGroup = 'app1';
            preferenceName = 'LastFirmwarePath';
            if ~ispref(preferenceGroup, preferenceName)
                return;
            end

            firmwarePath = getpref(preferenceGroup, preferenceName);
            if isempty(firmwarePath)
                return;
            end

            app.SelectedFirmwarePath = firmwarePath;
            app.FirmwarePathField.Value = firmwarePath;

            fileInfo = dir(firmwarePath);
            if isempty(fileInfo) || fileInfo.bytes == 0
                app.FirmwareSizeLabel.Text = 'Size: --';
                app.FirmwareUploadButton.Enable = 'off';
                app.FirmwareStatusLabel.Text = ...
                    'Status: Previous firmware file is unavailable. Browse to select another.';
                app.FirmwareStatusLabel.FontColor = [0.85 0.55 0.1];
                return;
            end

            app.FirmwareSizeLabel.Text = sprintf( ...
                'Size: %.2f MB', fileInfo.bytes / 1024^2);
            app.FirmwareSizeLabel.Tooltip = ...
                sprintf('%d bytes', fileInfo.bytes);
            app.FirmwareUploadButton.Enable = 'on';
            app.FirmwareStatusLabel.Text = ...
                'Status: Previous firmware selection restored.';
            app.FirmwareStatusLabel.FontColor = [0.1 0.6 0.2];

        end

        function resetTelemetryPlot(app)

            app.WSensorADCValue.Value = '--';

            app.TelemetryStartTime = [];
            app.TelemetryTimeHistory = [];
            app.VelocityHistory = [];
            app.MassHistory = [];
            app.AutoErrorStartTime = [];
            app.AutoErrorTimeHistory = [];
            app.AutoErrorHistory = [];
            app.IsAutoErrorRecording = false;

            set(app.VelocityPlotLine, 'XData', NaN, 'YData', NaN);
            set(app.MassPlotLine, 'XData', NaN, 'YData', NaN);
            set(app.LineErrorPlotLine, 'XData', NaN, 'YData', NaN);
            set(app.AutoErrorPlotLine, 'XData', NaN, 'YData', NaN);
            xlim(app.VelocityAxes, [0 10]);
            xlim(app.MassAxes, [0 10]);
            xlim(app.LineErrorAxes, [0 10]);
            xlim(app.AutoErrorAxes, [0 10]);
            title(app.LineErrorAxes, 'AUTO RUN LINE ERROR');
            title(app.AutoErrorAxes, 'FULL AUTO RUN LINE ERROR');
            clearLineVectorPlot(app, 'Vector: NO DATA');

        end

        function updateAutoRunErrorPlot(app, data)

            if ~app.IsAutoErrorRecording
                return;
            end

            elapsedSeconds = seconds( ...
                datetime('now') - app.AutoErrorStartTime);
            if isfield(data, 'line_error_mm') && ...
                    isFiniteScalar(app, data.line_error_mm)
                app.AutoErrorTimeHistory(end + 1) = elapsedSeconds;
                app.AutoErrorHistory(end + 1) = ...
                    double(data.line_error_mm);
                set(app.LineErrorPlotLine, ...
                    'XData', app.AutoErrorTimeHistory, ...
                    'YData', app.AutoErrorHistory);
                set(app.AutoErrorPlotLine, ...
                    'XData', app.AutoErrorTimeHistory, ...
                    'YData', app.AutoErrorHistory);
            end
            xlim(app.LineErrorAxes, [0 max(10, elapsedSeconds)]);
            xlim(app.AutoErrorAxes, [0 max(10, elapsedSeconds)]);

            if isfield(data, 'state') && ...
                    (ischar(data.state) || ...
                    (isstring(data.state) && isscalar(data.state)))
                robotState = upper(char(data.state));
                if strcmp(robotState, 'ERROR') || strcmp(robotState, 'DONE')
                    app.IsAutoErrorRecording = false;
                    title(app.LineErrorAxes, ...
                        ['AUTO RUN LINE ERROR - ' robotState]);
                    title(app.AutoErrorAxes, ...
                        ['FULL AUTO RUN LINE ERROR - ' robotState]);
                end
            end

        end

        function clearLineVectorPlot(app, statusText)

            set(app.LineVectorArrow, 'XData', NaN, 'YData', NaN, ...
                'UData', NaN, 'VData', NaN);
            set(app.LineVectorStartMarker, 'XData', NaN, 'YData', NaN);
            xlim(app.LineVectorAxes, app.LineVectorXLimits);
            ylim(app.LineVectorAxes, app.LineVectorYLimits);
            app.LineVectorStatusLabel.Text = statusText;
            app.LineVectorStatusLabel.FontColor = [0.5 0.5 0.5];
            app.LineVectorCoordinatesLabel.Text = sprintf( ...
                'P0 (tail): --\nP1 (arrow head): --');

        end

        function updateLineVectorPlot(app, data)

            if ~isfield(data, 'line_vector') || ...
                    ~isstruct(data.line_vector) || ...
                    ~isscalar(data.line_vector)
                clearLineVectorPlot(app, 'Vector: UNAVAILABLE');
                return;
            end

            vector = data.line_vector;
            if ~isfield(vector, 'valid') || ...
                    ~islogical(vector.valid) || ~isscalar(vector.valid)
                clearLineVectorPlot(app, 'Vector: INVALID DATA');
                return;
            end
            if ~vector.valid
                clearLineVectorPlot(app, 'Vector: NOT DETECTED');
                return;
            end

            if ~isfield(vector, 'units') || ~ischar(vector.units) || ...
                    ~strcmp(vector.units, 'mm')
                clearLineVectorPlot(app, 'Vector: MM DATA UNAVAILABLE');
                return;
            end

            fields = {'x0', 'y0', 'x1', 'y1'};
            coordinates = zeros(1, 4);
            for index = 1:numel(fields)
                if ~isfield(vector, fields{index}) || ...
                        ~isFiniteScalar(app, vector.(fields{index}))
                    clearLineVectorPlot(app, 'Vector: INVALID DATA');
                    return;
                end
                coordinates(index) = double(vector.(fields{index}));
            end

            % Preserve signed fractional coordinates; expand the view if needed.
            xValues = coordinates([1 3]);
            yValues = coordinates([2 4]);
            xlim(app.LineVectorAxes, [ ...
                min([app.LineVectorXLimits(1), xValues - 10]), ...
                max([app.LineVectorXLimits(2), xValues + 10])]);
            ylim(app.LineVectorAxes, [ ...
                min([app.LineVectorYLimits(1), yValues - 10]), ...
                max([app.LineVectorYLimits(2), yValues + 10])]);

            set(app.LineVectorArrow, ...
                'XData', coordinates(1), 'YData', coordinates(2), ...
                'UData', coordinates(3) - coordinates(1), ...
                'VData', coordinates(4) - coordinates(2));
            set(app.LineVectorStartMarker, ...
                'XData', coordinates(1), 'YData', coordinates(2));
            app.LineVectorStatusLabel.Text = 'Vector: DETECTED';
            if isfield(vector, 'index') && isFiniteScalar(app, vector.index)
                app.LineVectorStatusLabel.Text = sprintf( ...
                    'Vector: DETECTED (index %d)', vector.index);
            end
            app.LineVectorStatusLabel.FontColor = [0.15 0.65 0.3];
            app.LineVectorCoordinatesLabel.Text = sprintf( ...
                'P0 (tail): (%.2f, %.2f) mm\nP1 (arrow head): (%.2f, %.2f) mm', ...
                coordinates(1), coordinates(2), coordinates(3), coordinates(4));

        end

        function updateTelemetryPlot(app, data)

            telemetryFields = { ...
                'velocity_mps', 'payload_mass_kg'};
            telemetryValues = NaN(1, numel(telemetryFields));

            for index = 1:numel(telemetryFields)
                fieldName = telemetryFields{index};
                if isfield(data, fieldName)
                    fieldValue = data.(fieldName);
                    if isFiniteScalar(app, fieldValue)
                        telemetryValues(index) = double(fieldValue);
                    end
                end
            end

            if ~any(~isnan(telemetryValues) & ~isinf(telemetryValues))
                return;
            end

            sampleTime = datetime('now');
            if isempty(app.TelemetryStartTime)
                app.TelemetryStartTime = sampleTime;
            end
            elapsedSeconds = seconds(sampleTime - app.TelemetryStartTime);

            app.TelemetryTimeHistory(end + 1) = elapsedSeconds;
            app.VelocityHistory(end + 1) = telemetryValues(1);
            app.MassHistory(end + 1) = telemetryValues(2);

            if numel(app.TelemetryTimeHistory) > app.MaxTelemetryHistory
                app.TelemetryTimeHistory(1) = [];
                app.VelocityHistory(1) = [];
                app.MassHistory(1) = [];
            end

            set(app.VelocityPlotLine, ...
                'XData', app.TelemetryTimeHistory, ...
                'YData', app.VelocityHistory);
            set(app.MassPlotLine, ...
                'XData', app.TelemetryTimeHistory, ...
                'YData', app.MassHistory);

            latestTime = app.TelemetryTimeHistory(end);
            timeLimits = [max(0, latestTime - 60), max(10, latestTime)];
            xlim(app.VelocityAxes, timeLimits);
            xlim(app.MassAxes, timeLimits);
            drawnow limitrate;

        end

        %% Connect button callback
        function connectButtonPushed(app)

            if app.IsConnected
                return;
            end
        
            ipAddress = app.IPEditField.Value;
            port = app.PortEditField.Value;
            resetCameraLamp(app);
            resetControllerGains(app);
        
            try
                % Create TCP client
                app.TcpClient = tcpclient(ipAddress, port, ...
                    "Timeout", 3);
        
                resetTelemetryPlot(app);

                % Configure LF as message terminator
                configureTerminator(app.TcpClient, "LF");
        
                % Register telemetry callback
                configureCallback(app.TcpClient, "terminator", ...
                    @(src, event) receiveTelemetry(app, src));
        
                % Initialize telemetry timestamp
                app.LastTelemetryTime = datetime('now');
        
                % Create connection watchdog
                app.ConnectionWatchdog = timer( ...
                    'ExecutionMode', 'fixedSpacing', ...
                    'Period', 0.25, ...
                    'BusyMode', 'drop', ...
                    'TimerFcn', @(~,~) connectionWatchdog(app));
        
                start(app.ConnectionWatchdog);
        
                % Update connection interface
                app.IsConnected = true;
        
                app.ConnectionStatusLabel.Text = ...
                    'Connection: CONNECTED';
        
                app.ConnectionStatusLabel.FontColor = ...
                    [0.1 0.6 0.2];
        
                app.ConnectButton.Enable = 'off';
                app.DisconnectButton.Enable = 'on';
                app.StartButton.Enable = 'on';
                app.ManualButton.Enable = 'on';
                app.ResetButton.Enable = 'on';
        
                addLog(app, 'TCP connection established.');
                addLog(app, 'Waiting for telemetry...');
        
            catch ME
        
                app.IsConnected = false;
        
                if ~isempty(app.ConnectionWatchdog)
                    stop(app.ConnectionWatchdog);
                    delete(app.ConnectionWatchdog);
                    app.ConnectionWatchdog = [];
                end
        
                app.TcpClient = [];
        
                addLog(app, ['Connection error: ' ME.message]);
        
            end
        
        end

        %% Disconnect button callback
        function disconnectButtonPushed(app)
        
            if ~isempty(app.ConnectionWatchdog)
                stop(app.ConnectionWatchdog);
                delete(app.ConnectionWatchdog);
                app.ConnectionWatchdog = [];
            end
        
            if ~isempty(app.TcpClient)
        
                try
                    configureCallback(app.TcpClient, "off");
                catch
                end
        
                app.TcpClient = [];
        
            end
        
            if app.IsAutoErrorRecording
                app.IsAutoErrorRecording = false;
                title(app.LineErrorAxes, ...
                    'AUTO RUN LINE ERROR - DISCONNECTED');
                title(app.AutoErrorAxes, ...
                    'FULL AUTO RUN LINE ERROR - DISCONNECTED');
            end
            app.IsConnected = false;
            app.LastTelemetryTime = [];
            app.LastFeedbackLogTime = [];
        
            app.ConnectionStatusLabel.Text = ...
                'Connection: DISCONNECTED';
        
            app.ConnectionStatusLabel.FontColor = ...
                [0.8 0.15 0.15];
        
            app.ConnectButton.Enable = 'on';
            app.DisconnectButton.Enable = 'off';
            app.StartButton.Enable = 'off';
            app.ManualButton.Enable = 'off';
            app.ResetButton.Enable = 'off';
            resetCameraLamp(app);
            resetControllerGains(app);
        
            app.RobotStateLabel.Text = 'DISCONNECTED';
            app.WSensorADCValue.Value = '--';
            app.LineStatusLabel.Text = 'Line: UNKNOWN';
            app.LineLamp.Color = [0.6 0.6 0.6];
            clearLineVectorPlot(app, 'Vector: NO CONNECTION');
        
            addLog(app, 'TCP disconnected.');
        
        end
        %% Start button callback
        function startButtonPushed(app)

            if ~app.IsConnected || isempty(app.TcpClient)
                addLog(app, 'Error: TCP is not connected.');
                return;
            end
        
            try
                app.AutoErrorStartTime = datetime('now');
                app.AutoErrorTimeHistory = [];
                app.AutoErrorHistory = [];
                app.IsAutoErrorRecording = true;
                set(app.LineErrorPlotLine, 'XData', NaN, 'YData', NaN);
                set(app.AutoErrorPlotLine, 'XData', NaN, 'YData', NaN);
                xlim(app.LineErrorAxes, [0 10]);
                xlim(app.AutoErrorAxes, [0 10]);
                title(app.LineErrorAxes, 'AUTO RUN LINE ERROR - RUNNING');
                title(app.AutoErrorAxes, ...
                    'FULL AUTO RUN LINE ERROR - RUNNING');

                % Send START command
                writeline(app.TcpClient, '{"cmd":"START"}');
        
                addLog(app, 'START command sent to ESP32.');
        
            catch ME
                app.IsAutoErrorRecording = false;
                title(app.LineErrorAxes, ...
                    'AUTO RUN LINE ERROR - START FAILED');
                title(app.AutoErrorAxes, ...
                    'FULL AUTO RUN LINE ERROR - START FAILED');
                handleConnectionLost(app, ['START send failed: ' ME.message]);
            end
        
        end

        function manualButtonPushed(app)

            if ~app.IsConnected || isempty(app.TcpClient)
                addLog(app, 'Error: TCP is not connected.');
                return;
            end

            velocity = app.ManualVelocityField.Value;
            angle = app.ManualAngleField.Value;
            if ~isFiniteScalar(app, velocity) || ...
                    velocity < 0 || velocity > 1.2 || ...
                    ~isFiniteScalar(app, angle) || angle < -90 || angle > 90
                addLog(app, ...
                    'Manual command rejected: velocity must be 0-1.2 m/s and angle -90 to 90 degrees.');
                return;
            end

            try
                command = jsonencode(struct( ...
                    'cmd', 'MANUAL', ...
                    'velocity_mps', velocity, ...
                    'angle_deg', angle));
                writeline(app.TcpClient, command);
                addLog(app, sprintf( ...
                    'MANUAL command sent: %.3f m/s, %.1f degrees.', ...
                    velocity, angle));
            catch ME
                handleConnectionLost(app, ...
                    ['MANUAL send failed: ' ME.message]);
            end

        end

        function resetButtonPushed(app)

            if ~app.IsConnected || isempty(app.TcpClient)
                addLog(app, 'Error: TCP is not connected.');
                return;
            end

            try
                writeline(app.TcpClient, '{"cmd":"RESET"}');
                clearLineVectorPlot(app, 'Vector: NO DATA');
                addLog(app, 'RESET command sent to ESP32.');
            catch ME
                handleConnectionLost(app, ['RESET send failed: ' ME.message]);
            end

        end

        %% Firmware OTA callbacks
        function browseFirmwareButtonPushed(app)

            initialFolder = pwd;
            preferenceGroup = 'app1';
            preferenceName = 'LastFirmwarePath';
            if ispref(preferenceGroup, preferenceName)
                previousPath = getpref(preferenceGroup, preferenceName);
                previousFolder = fileparts(previousPath);
                if isfolder(previousFolder)
                    initialFolder = previousFolder;
                end
            end

            [fileName, folderName] = uigetfile( ...
                {'*.bin', 'Firmware binary (*.bin)'}, ...
                'Select ESP32 firmware', initialFolder);

            if isequal(fileName, 0)
                return;
            end

            firmwarePath = fullfile(folderName, fileName);
            fileInfo = dir(firmwarePath);

            if isempty(fileInfo) || fileInfo.bytes == 0
                app.SelectedFirmwarePath = '';
                app.FirmwarePathField.Value = 'No firmware selected';
                app.FirmwareSizeLabel.Text = 'Size: --';
                app.FirmwareUploadButton.Enable = 'off';
                app.FirmwareStatusLabel.Text = ...
                    'Status: Selected firmware is missing or empty.';
                app.FirmwareStatusLabel.FontColor = [0.85 0.1 0.1];
                addLog(app, 'Firmware selection error: file is missing or empty.');
                return;
            end

            app.SelectedFirmwarePath = firmwarePath;
            try
                setpref(preferenceGroup, preferenceName, firmwarePath);
            catch ME
                addLog(app, ['Could not save firmware path preference: ' ...
                    ME.message]);
            end

            app.FirmwarePathField.Value = firmwarePath;
            app.FirmwareSizeLabel.Text = sprintf( ...
                'Size: %.2f MB', fileInfo.bytes / 1024^2);
            app.FirmwareSizeLabel.Tooltip = ...
                sprintf('%d bytes', fileInfo.bytes);
            app.FirmwareUploadButton.Enable = 'on';
            app.FirmwareStatusLabel.Text = 'Status: Firmware ready to upload.';
            app.FirmwareStatusLabel.FontColor = [0.1 0.6 0.2];
            updateFirmwareProgress(app, 0, 1);

            addLog(app, sprintf('Firmware selected: %s (%d bytes).', ...
                firmwarePath, fileInfo.bytes));

        end

        function uploadFirmwareButtonPushed(app)

            if isempty(app.SelectedFirmwarePath)
                addLog(app, 'Firmware OTA error: select a .bin file first.');
                return;
            end

            fileInfo = dir(app.SelectedFirmwarePath);
            if isempty(fileInfo) || fileInfo.bytes == 0
                app.FirmwareStatusLabel.Text = ...
                    'Status: Firmware file is missing or empty.';
                app.FirmwareStatusLabel.FontColor = [0.85 0.1 0.1];
                addLog(app, 'Firmware OTA error: selected file is missing or empty.');
                return;
            end

            targetIP = strtrim(char(app.IPEditField.Value));
            endpoint = sprintf('http://%s/update', targetIP);

            app.FirmwareBrowseButton.Enable = 'off';
            app.FirmwareUploadButton.Enable = 'off';
            app.FirmwareStatusLabel.Text = ...
                sprintf('Status: Uploading to %s ...', endpoint);
            app.FirmwareStatusLabel.FontColor = [0.1 0.4 0.85];
            updateFirmwareProgress(app, 0, fileInfo.bytes);
            addLog(app, sprintf( ...
                'Firmware OTA started: %s (%d bytes) -> %s', ...
                app.SelectedFirmwarePath, fileInfo.bytes, endpoint));

            try
                responseBody = postFirmware(app, endpoint, ...
                    app.SelectedFirmwarePath, fileInfo.bytes);

                if ~strcmp(strtrim(responseBody), 'OTA_SUCCESS')
                    error('ESP32 returned an unexpected OTA response: %s', ...
                        responseBody);
                end

                updateFirmwareProgress(app, fileInfo.bytes, fileInfo.bytes);
                app.FirmwareStatusLabel.Text = ...
                    'Status: Update successful. ESP32 is restarting.';
                app.FirmwareStatusLabel.FontColor = [0.1 0.6 0.2];
                addLog(app, ...
                    'Firmware OTA successful (HTTP response: OTA_SUCCESS). ESP32 is restarting.');

            catch ME
                app.FirmwareStatusLabel.Text = ...
                    ['Status: Upload failed - ' ME.message];
                app.FirmwareStatusLabel.FontColor = [0.85 0.1 0.1];
                addLog(app, ['Firmware OTA failed: ' ME.message]);
            end

            app.FirmwareBrowseButton.Enable = 'on';
            app.FirmwareUploadButton.Enable = 'on';

        end

        function responseBody = postFirmware(app, endpoint, firmwarePath, fileSize)

            fileID = fopen(firmwarePath, 'rb');
            if fileID < 0
                error('Cannot open firmware file: %s', firmwarePath);
            end
            fileCleanup = onCleanup(@() fclose(fileID));

            url = java.net.URL(endpoint);
            connection = url.openConnection();
            connectionCleanup = onCleanup(@() connection.disconnect());
            connection.setRequestMethod('POST');
            connection.setDoOutput(true);
            connection.setConnectTimeout(5000);
            connection.setReadTimeout(30000);
            connection.setRequestProperty( ...
                'Content-Type', 'application/octet-stream');
            connection.setFixedLengthStreamingMode(int64(fileSize));

            outputStream = connection.getOutputStream();
            outputCleanup = onCleanup(@() outputStream.close());

            bytesSent = 0;
            while bytesSent < fileSize
                firmwareChunk = fread(fileID, 4096, '*uint8');
                if isempty(firmwareChunk)
                    error('Firmware file ended before the expected size.');
                end

                javaChunk = typecast(firmwareChunk(:), 'int8');
                outputStream.write(javaChunk, int32(0), ...
                    int32(numel(firmwareChunk)));
                bytesSent = bytesSent + numel(firmwareChunk);
                updateFirmwareProgress(app, bytesSent, fileSize);
            end

            clear outputCleanup;

            app.FirmwareStatusLabel.Text = ...
                'Status: Upload complete; waiting for ESP32 validation...';
            drawnow limitrate;
            responseCode = connection.getResponseCode();
            if responseCode >= 400
                responseStream = connection.getErrorStream();
            else
                responseStream = connection.getInputStream();
            end

            responseBody = '';
            if ~isempty(responseStream)
                responseCleanup = onCleanup(@() responseStream.close());
                responseBytes = zeros(1, 0, 'uint8');
                while true
                    responseByte = responseStream.read();
                    if responseByte < 0
                        break;
                    end
                    responseBytes(end + 1) = uint8(responseByte); %#ok<AGROW>
                end
                responseBody = char(responseBytes);
                clear responseCleanup;
            end

            if responseCode ~= 200
                error('ESP32 returned HTTP %d: %s', ...
                    responseCode, strtrim(responseBody));
            end

            clear fileCleanup connectionCleanup;

        end

        function updateFirmwareProgress(app, bytesSent, totalBytes)

            if totalBytes <= 0
                fraction = 0;
            else
                fraction = min(1, max(0, bytesSent / totalBytes));
            end

            fillPosition = app.OTAProgressFill.Position;
            fillPosition(3) = max(1, ...
                app.OTAProgressTrack.Position(3) * fraction);
            app.OTAProgressFill.Position = fillPosition;
            app.OTAProgressLabel.Text = sprintf( ...
                'Upload: %d%%', round(100 * fraction));
            drawnow limitrate;

        end

        %% Add log message
        function addLog(app, message)

            currentLog = app.LogTextArea.Value;

            if ischar(currentLog)
                currentLog = {currentLog};
            end

            currentLog{end + 1} = ...
                [char(datetime('now', 'Format', 'HH:mm:ss')) ...
                ' | ' char(message)];

            app.LogTextArea.Value = currentLog;

            % Show latest log entry
            drawnow limitrate;

        end

    end

    % App construction and deletion
    methods (Access = public)

        function app = app1

            createComponents(app);
            restoreFirmwareSelection(app);

            registerApp(app, app.UIFigure);

            if nargout == 0
                clear app
            end

        end

        function delete(app)

            if ~isempty(app.ConnectionWatchdog)
                stop(app.ConnectionWatchdog);
                delete(app.ConnectionWatchdog);
                app.ConnectionWatchdog = [];
            end
        
            if ~isempty(app.TcpClient)
                try
                    configureCallback(app.TcpClient, "off");
                catch
                end
        
                app.TcpClient = [];
            end
        
            delete(app.UIFigure);
        
        end

    end

end

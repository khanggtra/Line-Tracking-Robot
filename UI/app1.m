
classdef app1 < matlab.apps.AppBase

    % Public UI components
    properties (Access = public)
        UIFigure matlab.ui.Figure

        % Connection panel
        ConnectionPanel matlab.ui.container.Panel
        IPLabel matlab.ui.control.Label
        IPEditField matlab.ui.control.EditField
        PortLabel matlab.ui.control.Label
        PortEditField matlab.ui.control.NumericEditField
        ConnectButton matlab.ui.control.Button
        DisconnectButton matlab.ui.control.Button
        ConnectionStatusLabel matlab.ui.control.Label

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

        % Telemetry plot panel
        TelemetryPlotPanel matlab.ui.container.Panel
        VelocityAxes matlab.ui.control.UIAxes
        MassAxes matlab.ui.control.UIAxes
        LineErrorAxes matlab.ui.control.UIAxes

        % Control panel
        ControlPanel matlab.ui.container.Panel
        StartButton matlab.ui.control.Button
        ManualVelocityLabel matlab.ui.control.Label
        ManualVelocityField matlab.ui.control.NumericEditField
        ManualAngleLabel matlab.ui.control.Label
        ManualAngleField matlab.ui.control.NumericEditField
        ManualButton matlab.ui.control.Button
        ResetButton matlab.ui.control.Button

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
    
        % Telemetry watchdog
        LastTelemetryTime = []
        ConnectionWatchdog = []
    
        TelemetryTimeout = 1.5

        SelectedFirmwarePath = ''

        TelemetryStartTime = []
        TelemetryTimeHistory = []
        VelocityHistory = []
        MassHistory = []
        LineErrorHistory = []
        VelocityPlotLine = []
        MassPlotLine = []
        LineErrorPlotLine = []
        MaxTelemetryHistory = 300
    
    end
    % UI creation
    methods (Access = private)
        function handleConnectionLost(app, message)

            if ~app.IsConnected
                return;
            end
        
            app.IsConnected = false;
            app.LastTelemetryTime = [];
        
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
        
            % Update robot display
            app.RobotStateLabel.Text = 'NO DATA';
            app.RobotStateLabel.FontColor = [0.85 0.1 0.1];
        
            app.LineLamp.Color = [0.6 0.6 0.6];
            app.LineStatusLabel.Text = 'Line: UNKNOWN';
        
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
        
                % Update payload mass
                if isfield(data, 'payload_mass_kg')
                    app.MassValue.Value = data.payload_mass_kg;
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

                updateTelemetryPlot(app, data);
            
            catch ME
                addLog(app, ['Telemetry error: ' ME.message]);
            end
        
        end
        function createComponents(app)

            % Main window
            app.UIFigure = uifigure('Visible', 'off');
            app.UIFigure.Position = [100 20 900 880];
            app.UIFigure.Name = 'Line Following Robot Monitor';
            app.UIFigure.Color = [0.94 0.95 0.97];

            %% Main title
            titleLabel = uilabel(app.UIFigure);
            titleLabel.Position = [20 835 860 35];
            titleLabel.Text = 'LINE FOLLOWING ROBOT';
            titleLabel.FontSize = 24;
            titleLabel.FontWeight = 'bold';
            titleLabel.HorizontalAlignment = 'center';

            subtitleLabel = uilabel(app.UIFigure);
            subtitleLabel.Position = [20 810 860 22];
            subtitleLabel.Text = 'ESP32 Wi-Fi Monitoring and Control System';
            subtitleLabel.FontSize = 12;
            subtitleLabel.FontColor = [0.35 0.35 0.4];
            subtitleLabel.HorizontalAlignment = 'center';

            %% 1. Connection panel
            app.ConnectionPanel = uipanel(app.UIFigure);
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

            %% 2. Robot status panel
            app.StatusPanel = uipanel(app.UIFigure);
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
            app.TelemetryPanel = uipanel(app.UIFigure);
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

            %% 4. Telemetry plot panel
            app.TelemetryPlotPanel = uipanel(app.UIFigure);
            app.TelemetryPlotPanel.Title = 'TELEMETRY HISTORY (LATEST 60 SECONDS)';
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
            title(app.LineErrorAxes, 'Line Error');
            xlabel(app.LineErrorAxes, 'Time (s)');
            ylabel(app.LineErrorAxes, 'mm');
            grid(app.LineErrorAxes, 'on');
            app.LineErrorPlotLine = plot(app.LineErrorAxes, NaN, NaN, ...
                'Color', [0.85 0.4 0.1], 'LineWidth', 1.5);
            xlim(app.LineErrorAxes, [0 10]);

            %% 5. Control panel
            app.ControlPanel = uipanel(app.UIFigure);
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

            %% 6. Firmware OTA panel
            app.OTAPanel = uipanel(app.UIFigure);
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
            app.LogPanel = uipanel(app.UIFigure);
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

            app.TelemetryStartTime = [];
            app.TelemetryTimeHistory = [];
            app.VelocityHistory = [];
            app.MassHistory = [];
            app.LineErrorHistory = [];

            set(app.VelocityPlotLine, 'XData', NaN, 'YData', NaN);
            set(app.MassPlotLine, 'XData', NaN, 'YData', NaN);
            set(app.LineErrorPlotLine, 'XData', NaN, 'YData', NaN);
            xlim(app.VelocityAxes, [0 10]);
            xlim(app.MassAxes, [0 10]);
            xlim(app.LineErrorAxes, [0 10]);

        end

        function updateTelemetryPlot(app, data)

            telemetryFields = { ...
                'velocity_mps', 'payload_mass_kg', 'line_error_mm'};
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
            app.LineErrorHistory(end + 1) = telemetryValues(3);

            if numel(app.TelemetryTimeHistory) > app.MaxTelemetryHistory
                app.TelemetryTimeHistory(1) = [];
                app.VelocityHistory(1) = [];
                app.MassHistory(1) = [];
                app.LineErrorHistory(1) = [];
            end

            set(app.VelocityPlotLine, ...
                'XData', app.TelemetryTimeHistory, ...
                'YData', app.VelocityHistory);
            set(app.MassPlotLine, ...
                'XData', app.TelemetryTimeHistory, ...
                'YData', app.MassHistory);
            set(app.LineErrorPlotLine, ...
                'XData', app.TelemetryTimeHistory, ...
                'YData', app.LineErrorHistory);

            latestTime = app.TelemetryTimeHistory(end);
            timeLimits = [max(0, latestTime - 60), max(10, latestTime)];
            xlim(app.VelocityAxes, timeLimits);
            xlim(app.MassAxes, timeLimits);
            xlim(app.LineErrorAxes, timeLimits);
            drawnow limitrate;

        end

        %% Connect button callback
        function connectButtonPushed(app)

            if app.IsConnected
                return;
            end
        
            ipAddress = app.IPEditField.Value;
            port = app.PortEditField.Value;
        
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
        
            app.IsConnected = false;
            app.LastTelemetryTime = [];
        
            app.ConnectionStatusLabel.Text = ...
                'Connection: DISCONNECTED';
        
            app.ConnectionStatusLabel.FontColor = ...
                [0.8 0.15 0.15];
        
            app.ConnectButton.Enable = 'on';
            app.DisconnectButton.Enable = 'off';
            app.StartButton.Enable = 'off';
            app.ManualButton.Enable = 'off';
            app.ResetButton.Enable = 'off';
        
            app.RobotStateLabel.Text = 'DISCONNECTED';
            app.LineStatusLabel.Text = 'Line: UNKNOWN';
            app.LineLamp.Color = [0.6 0.6 0.6];
        
            addLog(app, 'TCP disconnected.');
        
        end
        %% Start button callback
        function startButtonPushed(app)

            if ~app.IsConnected || isempty(app.TcpClient)
                addLog(app, 'Error: TCP is not connected.');
                return;
            end
        
            try
                % Send START command
                writeline(app.TcpClient, '{"cmd":"START"}');
        
                addLog(app, 'START command sent to ESP32.');
        
            catch ME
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

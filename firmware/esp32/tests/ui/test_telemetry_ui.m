function test_telemetry_ui
% Run with the app1 under test already on the MATLAB path.
listener = System.Net.Sockets.TcpListener(System.Net.IPAddress.Loopback, 0);
listener.Start();
port = double(listener.LocalEndpoint.Port);
listener.Stop();
server = tcpserver('127.0.0.1', port, 'Timeout', 3);
configureTerminator(server, 'LF');
packet = struct('type', 'telemetry', 'velocity_mps', 0, ...
    'motor_speed_rpm', 0, 'displacement_mm', 0, ...
    'payload_mass_kg', 0, 'wsensor_adc', 123, 'camera_lamp_on', 0, ...
    'line_error_mm', 12.5, 'controller_k2', 70, 'controller_k3', 0.2, ...
    'line_detected', true, 'state', 'IDLE', ...
    'line_vector', struct('valid', true, 'units', 'mm', ...
        'x0', 12.5, 'y0', -30, 'x1', 12.5, 'y1', 60, 'index', 1));
server.UserData = packet;
heartbeatTimer = timer('ExecutionMode', 'fixedSpacing', 'Period', 0.2, ...
    'BusyMode', 'drop', 'TimerFcn', @(~,~) heartbeat(server));
cleanupTimer = onCleanup(@() stopTimer(heartbeatTimer)); %#ok<NASGU>
start(heartbeatTimer);
app = app1;
cleanupApp = onCleanup(@() delete(app)); %#ok<NASGU>
app.UIFigure.Visible = 'off';
app.IPEditField.Value = '127.0.0.1';
app.PortEditField.Value = port;
app.ConnectButton.ButtonPushedFcn([], []);
if ~strcmp(char(app.DisconnectButton.Enable), 'on'), disp(app.LogTextArea.Value); end
assert(strcmp(char(app.DisconnectButton.Enable), 'on'), 'TCP connection failed');

writeline(server, jsonencode(packet));
waitFor(@() contains(app.LineVectorStatusLabel.Text, 'DETECTED'));
assert(app.ErrorValue.Value == 12.5);

app.ResetButton.ButtonPushedFcn([], []);
command = jsondecode(readline(server));
assert(strcmp(command.cmd, 'RESET'));
writeline(server, jsonencode(packet));
waitFor(@() contains(app.LineVectorStatusLabel.Text, 'DETECTED'));
assert(app.ErrorValue.Value == 12.5, 'RESET must preserve live line error');

app.StartButton.ButtonPushedFcn([], []);
command = jsondecode(readline(server));
assert(strcmp(command.cmd, 'START'));
% A Wi-Fi/TCP read can contain a backlog of many complete telemetry frames.
% The final state must be displayed promptly instead of replaying old frames.
oldFrames = repmat([jsonencode(packet) char(10)], 1, 40);
packet.state = 'RUNNING';
packet.velocity_mps = 0.5;
packet.line_error_mm = -8.75;
server.UserData = packet;
write(server, uint8([oldFrames jsonencode(packet) char(10)]));
waitFor(@() strcmp(app.RobotStateLabel.Text, 'RUNNING'));
assert(app.ErrorValue.Value == -8.75, 'The newest line error must be displayed');
assert(strcmp(app.AutoErrorTab.Title, 'AUTO ERROR (FULL RUN)'), ...
    'The full-run graph must have its own tab');
assert(app.AutoErrorAxes.Position(3) > ...
    app.LineErrorAxes.Position(3) * 2, ...
    'The full-run graph must be larger than the dashboard graph');
assert(strcmp(app.AutoErrorAxes.Title.String, ...
    'FULL AUTO RUN LINE ERROR - RUNNING'), ...
    'The full-run error graph must start at START');
errorLine = findall(app.AutoErrorAxes, 'Type', 'line');
assert(errorLine.YData(end) == -8.75, ...
    'The full-run error graph must include line error telemetry');
for sampleIndex = 1:305
    packet.line_error_mm = -8.75 - sampleIndex;
    server.UserData = packet;
    writeline(server, jsonencode(packet));
    expectedError = packet.line_error_mm;
    waitFor(@() app.ErrorValue.Value == expectedError);
end
assert(numel(errorLine.YData) > 300, ...
    'The full-run error graph must not truncate at the telemetry history limit');

packet.state = 'DONE';
packet.line_error_mm = 2.5;
server.UserData = packet;
writeline(server, jsonencode(packet));
waitFor(@() strcmp(app.RobotStateLabel.Text, 'DONE'));
waitFor(@() strcmp(app.AutoErrorAxes.Title.String, ...
    'FULL AUTO RUN LINE ERROR - DONE'));
assert(errorLine.YData(end) == 2.5, ...
    'The final DONE error sample must be retained');

packet.state = 'IDLE';
packet.line_error_mm = 99;
server.UserData = packet;
writeline(server, jsonencode(packet));
waitFor(@() strcmp(app.RobotStateLabel.Text, 'IDLE'));
assert(errorLine.YData(end) == 2.5, ...
    'Telemetry after DONE must not change the completed graph');

app.K2Field.Value = 85.5;
app.K3Field.Value = 0.35;
app.ApplyGainsButton.ButtonPushedFcn([], []);
command = jsondecode(readline(server));
assert(strcmp(command.cmd, 'TUNE') && command.k2 == 85.5 && command.k3 == 0.35);
oldFrames = repmat([jsonencode(packet) char(10)], 1, 40);
packet.controller_k2 = 85.5;
packet.controller_k3 = double(single(0.35));
server.UserData = packet;
write(server, uint8([oldFrames jsonencode(packet) char(10)]));
waitFor(@() contains(app.GainsStatusLabel.Text, 'Applied:'));
assert(~any(contains(app.LogTextArea.Value, 'Telemetry error:')));
app.DisconnectButton.ButtonPushedFcn([], []);
disp('PASS: RESET line/error, complete START-to-DONE graph, START state and TUNE acknowledgement');
end

function heartbeat(server)
if server.Connected, writeline(server, jsonencode(server.UserData)); end
end

function stopTimer(value)
stop(value);
delete(value);
end

function waitFor(condition)
started = tic;
while ~condition()
    drawnow;
    pause(0.02);
    assert(toc(started) < 5, 'Timed out waiting for the newest telemetry');
end
end

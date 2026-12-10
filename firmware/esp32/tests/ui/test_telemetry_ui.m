function test_telemetry_ui(portFile)
% Start mock_robot.py with portFile, and put the app1 under test on the path.
app = app1;
cleanupApp = onCleanup(@() delete(app)); %#ok<NASGU>
app.UIFigure.Visible = 'off';
drawnow;
app.IPEditField.Value = '127.0.0.1';
app.PortEditField.Value = str2double(fileread(portFile));
app.ConnectButton.ButtonPushedFcn([], []);
waitFor(@() contains(app.LineVectorStatusLabel.Text, 'DETECTED'));
assert(app.ErrorValue.Value == 12.5);
assert(strcmp(app.RobotStateLabel.Text, 'IDLE'));

app.StartButton.ButtonPushedFcn([], []);
waitFor(@() strcmp(app.RobotStateLabel.Text, 'RUNNING'));
assert(app.ErrorValue.Value == -8.75, 'The newest line error must be displayed');

app.ResetButton.ButtonPushedFcn([], []);
assert(contains(app.LineVectorStatusLabel.Text, 'DETECTED'), ...
    'RESET must preserve live camera data while waiting for telemetry');
waitFor(@() strcmp(app.RobotStateLabel.Text, 'IDLE'));
assert(app.ErrorValue.Value == 12.5);
assert(contains(app.LineVectorStatusLabel.Text, 'DETECTED'));
arrow = findobj(app.LineVectorAxes, 'Type', 'quiver');
assert(~isempty(arrow) && all(isfinite(arrow.XData)), 'RESET lost the plotted vector');

app.K2Field.Value = 85.5;
app.K3Field.Value = 0.35;
app.ApplyGainsButton.ButtonPushedFcn([], []);
waitFor(@() contains(app.GainsStatusLabel.Text, 'Applied:'));
pause(1);
drawnow;
assert(contains(app.GainsStatusLabel.Text, 'Applied: K2=85.5, K3=0.35'), ...
    'The applied acknowledgement must remain visible on later telemetry');
assert(app.K2Field.Value == 85.5 && app.K3Field.Value == 0.35);

% A second command and repeated fragmented frames must still update the UI.
app.StartButton.ButtonPushedFcn([], []);
waitFor(@() strcmp(app.RobotStateLabel.Text, 'RUNNING'));
pause(1);
drawnow;
assert(app.ErrorValue.Value == -8.75);
assert(contains(app.LineVectorStatusLabel.Text, 'DETECTED'));
assert(~any(contains(app.LogTextArea.Value, 'Telemetry error:')));
assert(strcmp(char(app.DisconnectButton.Enable), 'on'));
app.DisconnectButton.ButtonPushedFcn([], []);
disp('PASS: RESET line/error, START state, persistent TUNE acknowledgement, coalesced/fragmented TCP and malformed JSON');
end

function waitFor(condition)
started = tic;
while ~condition()
    drawnow;
    pause(0.02);
    assert(toc(started) < 5, 'Timed out waiting for the newest telemetry');
end
end

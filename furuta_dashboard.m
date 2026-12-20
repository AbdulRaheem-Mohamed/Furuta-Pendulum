function furuta_dashboard()
%FURUTA_DASHBOARD  Standalone 3D Digital Twin & Control Dashboard for the
% Furuta Rotary Inverted Pendulum (Arduino Mega 2560).
%
% Connects DIRECTLY to the Arduino COM port (e.g. COM10 @ 115200 baud) —
% NO Simulink Monitor & Tune required!
%
% One-time flash:
%   Open furuta_mega2560.slx -> Hardware tab -> "Build, Deploy & Start".
%   After flashing once, close Simulink and run:  furuta_dashboard
%
% Also supports "Sim Replay" mode to animate LQR / PP / PID offline.

%% Load verified parameters & offline replay traces
if exist('furuta_verified_params.mat', 'file')
    P = load('furuta_verified_params.mat');
else
    evalin('base', 'pendulum_hw_params;');
    P.body_L0 = 0.05; P.body_l1 = 0.06; P.hw_com_port = 'COM10';
end
if ~isfield(P, 'hw_com_port'), P.hw_com_port = 'COM10'; end

traces = [];
metricsTbl = [];
if exist('performance_comparison.mat', 'file')
    S = load('performance_comparison.mat');
    if isfield(S, 'traces'),     traces     = S.traces;     end
    if isfield(S, 'metricsTbl'), metricsTbl = S.metricsTbl; end
end

%% App State
app.mode         = 'Direct COM';      % 'Direct COM' or 'Sim Replay'
app.sp           = [];                % serialport handle
app.connected    = false;
app.running      = false;
app.ctrlName     = 'LQR';
app.recording    = false;
app.recData      = [];
app.traces       = traces;
app.replayIdx    = 1;
app.replayActive = false;
app.L0           = P.body_L0;
app.Lp           = 2 * P.body_l1;
app.histN        = 220;
app.tHist        = nan(1, app.histN);
app.aHist        = nan(1, app.histN);
app.th0Hist      = nan(1, app.histN);
app.uHist        = nan(1, app.histN);
app.tStart       = tic;
app.trailX       = nan(1, 35);
app.trailY       = nan(1, 35);
app.trailZ       = nan(1, 35);
app.lastData     = [0, pi, 0, 0, 1, 0, 0]; % [th0, alpha, u, pwm, st, ct, missed]
app.hasPacket    = false;

%% Create Main Dashboard Window
fig = uifigure('Name', 'Furuta Pendulum — Standalone 3D Digital Twin & Control Dashboard', ...
    'Position', [60 40 1320 790], 'Color', [0.09 0.11 0.14], ...
    'CloseRequestFcn', @onClose);

gl = uigridlayout(fig, [2 3]);
gl.RowHeight     = {'1.3x', '1x'};
gl.ColumnWidth   = {320, '1.25x', '1.15x'};
gl.Padding       = [12 12 12 12];
gl.RowSpacing    = 10;
gl.ColumnSpacing = 10;
gl.BackgroundColor = [0.09 0.11 0.14];

%% ===================== LEFT PANEL: CONTROLS & STATUS =====================
pCtrl = uipanel(gl, 'Title', 'DIRECT COM CONTROL & TELEMETRY', ...
    'BackgroundColor', [0.13 0.16 0.21], 'ForegroundColor', [0.85 0.92 1.0], ...
    'FontWeight', 'bold', 'FontSize', 12);
pCtrl.Layout.Row    = [1 2];
pCtrl.Layout.Column = 1;

cg = uigridlayout(pCtrl, [14 2]);
cg.RowHeight   = {28, 30, 32, 46, 22, 34, 34, 34, 22, 28, 28, 28, 28, '1x'};
cg.ColumnWidth = {'1x', '1x'};
cg.Padding     = [10 10 10 10];
cg.RowSpacing  = 5;
cg.BackgroundColor = [0.13 0.16 0.21];

% Row 1: Mode selector
lblMode = uilabel(cg, 'Text', 'Mode:', 'FontColor', [0.8 0.86 0.94], 'FontWeight', 'bold');
lblMode.Layout.Row = 1; lblMode.Layout.Column = 1;

ddMode = uidropdown(cg, 'Items', {'Direct COM', 'Sim Replay'}, ...
    'Value', 'Direct COM', 'ValueChangedFcn', @onModeChanged);
ddMode.Layout.Row = 1; ddMode.Layout.Column = 2;

% Row 2: COM Port selector + Connect button
ports = cellstr(serialportlist('available'));
if isempty(ports), ports = {P.hw_com_port}; end
if ~ismember(P.hw_com_port, ports), ports = [{P.hw_com_port}, ports]; end

ddPort = uidropdown(cg, 'Items', ports, 'Value', P.hw_com_port);
ddPort.Layout.Row = 2; ddPort.Layout.Column = 1;

btnConn = uibutton(cg, 'state', 'Text', 'Connect COM', ...
    'BackgroundColor', [0.15 0.45 0.72], 'FontColor', 'w', 'FontWeight', 'bold', ...
    'ValueChangedFcn', @onConnectToggle);
btnConn.Layout.Row = 2; btnConn.Layout.Column = 2;

% Row 3: Connection status banner
lblConn = uilabel(cg, 'Text', 'Disconnected — Click Connect COM', ...
    'FontColor', [1.0 0.80 0.25], 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
lblConn.Layout.Row = 3; lblConn.Layout.Column = [1 2];

% Row 4: Big RUN / STOP button
btnRun = uibutton(cg, 'state', 'Text', 'START / RUN', ...
    'BackgroundColor', [0.14 0.56 0.28], 'FontColor', 'w', ...
    'FontSize', 15, 'FontWeight', 'bold', 'ValueChangedFcn', @onRunToggle);
btnRun.Layout.Row = 4; btnRun.Layout.Column = [1 2];

% Row 5-8: Controller selector
lblCS = uilabel(cg, 'Text', 'Active Balance Controller:', ...
    'FontColor', [0.8 0.86 0.94], 'FontWeight', 'bold');
lblCS.Layout.Row = 5; lblCS.Layout.Column = [1 2];

btnLQR = uibutton(cg, 'push', 'Text', 'LQR (Optimal)', ...
    'BackgroundColor', [0.00 0.45 0.74], 'FontColor', 'w', 'FontWeight', 'bold', ...
    'ButtonPushedFcn', @(~,~) selectController('LQR'));
btnLQR.Layout.Row = 6; btnLQR.Layout.Column = [1 2];

btnPP = uibutton(cg, 'push', 'Text', 'Pole Placement (PP)', ...
    'BackgroundColor', [0.25 0.30 0.38], 'FontColor', 'w', 'FontWeight', 'bold', ...
    'ButtonPushedFcn', @(~,~) selectController('PP'));
btnPP.Layout.Row = 7; btnPP.Layout.Column = [1 2];

btnPID = uibutton(cg, 'push', 'Text', 'Cascaded PID', ...
    'BackgroundColor', [0.25 0.30 0.38], 'FontColor', 'w', 'FontWeight', 'bold', ...
    'ButtonPushedFcn', @(~,~) selectController('PID'));
btnPID.Layout.Row = 8; btnPID.Layout.Column = [1 2];

% Row 9-13: Live Telemetry Readouts
lblTel = uilabel(cg, 'Text', 'Live Sensor Readouts:', ...
    'FontColor', [0.8 0.86 0.94], 'FontWeight', 'bold');
lblTel.Layout.Row = 9; lblTel.Layout.Column = [1 2];

lblState = makeReadout(cg, 10, 'Hybrid State:', 'STOP',     [0.7 0.75 0.82]);
lblAlpha = makeReadout(cg, 11, 'Pend th1 / a:', '180 / 0 deg', [0.4 0.85 1.0]);
lblTheta = makeReadout(cg, 12, 'Arm theta0:',   '0.0 deg',  [0.4 0.95 0.65]);
lblPwm   = makeReadout(cg, 13, 'u / PWM / Mis:','0.0mNm | 0 | 0', [1.0 0.80 0.35]);

% Row 14: Record & info
pRec = uigridlayout(cg, [2 1]);
pRec.Layout.Row = 14; pRec.Layout.Column = [1 2];
pRec.RowHeight = {34, '1x'}; pRec.Padding = [0 4 0 0]; pRec.RowSpacing = 6;
pRec.BackgroundColor = [0.13 0.16 0.21];

btnRec = uibutton(pRec, 'state', 'Text', 'Record Live Run (.mat)', ...
    'BackgroundColor', [0.55 0.22 0.22], 'FontColor', 'w', 'FontWeight', 'bold', ...
    'ValueChangedFcn', @onRecordToggle);

txtInfo = uitextarea(pRec, 'Editable', 'off', ...
    'BackgroundColor', [0.10 0.12 0.16], 'FontColor', [0.75 0.82 0.90], 'FontSize', 10, ...
    'Value', {'1) Flash furuta_mega2560.slx ONCE via Hardware -> Build, Deploy & Start.', ...
              '2) Close Simulink, select COM10 above, click Connect COM, then START / RUN!'});

%% ===================== CENTER-TOP: 3D DIGITAL TWIN =====================
pTwin = uipanel(gl, 'Title', '3D DIGITAL TWIN (FURUTA PENDULUM)', ...
    'BackgroundColor', [0.13 0.16 0.21], 'ForegroundColor', [0.85 0.92 1.0], ...
    'FontWeight', 'bold', 'FontSize', 12);
pTwin.Layout.Row    = 1;
pTwin.Layout.Column = 2;

ax3d = uiaxes(pTwin, 'Position', [10 10 485 385], ...
    'Color', [0.07 0.09 0.12], 'XColor', [0.6 0.68 0.78], ...
    'YColor', [0.6 0.68 0.78], 'ZColor', [0.6 0.68 0.78]);
hold(ax3d, 'on'); grid(ax3d, 'on'); axis(ax3d, 'equal');
xlim(ax3d, [-0.16 0.16]); ylim(ax3d, [-0.16 0.16]); zlim(ax3d, [-0.14 0.16]);
xlabel(ax3d, 'X [m]'); ylabel(ax3d, 'Y [m]'); zlabel(ax3d, 'Z [m]');
view(ax3d, 38, 22);

% Static pedestal & motor housing
plot3(ax3d, [0 0], [0 0], [-0.12 0], '-', 'Color', [0.45 0.50 0.58], 'LineWidth', 8);
[cx, cy] = deal(0.035*cos(linspace(0,2*pi,36)), 0.035*sin(linspace(0,2*pi,36)));
plot3(ax3d, cx, cy, -0.12*ones(size(cx)), '-', 'Color', [0.35 0.42 0.52], 'LineWidth', 2);

% Dynamic 3D handles: arm, blue encoder hub, pendulum rod, tip bob, trail
hArm   = plot3(ax3d, [0 app.L0], [0 0], [0 0], '-', 'Color', [0.85 0.88 0.92], 'LineWidth', 5);
hPivot = plot3(ax3d, app.L0, 0, 0, 's', 'MarkerSize', 11, ...
    'MarkerFaceColor', [0.12 0.48 0.95], 'MarkerEdgeColor', 'w');
hRod   = plot3(ax3d, [app.L0 app.L0], [0 0], [0 -app.Lp], '-', 'Color', [0.95 0.65 0.15], 'LineWidth', 4);
hBob   = plot3(ax3d, app.L0, 0, -app.Lp, 'o', 'MarkerSize', 10, ...
    'MarkerFaceColor', [0.20 0.88 0.45], 'MarkerEdgeColor', 'w');
hTrail = plot3(ax3d, app.trailX, app.trailY, app.trailZ, '-', 'Color', [0.25 0.80 1.0], 'LineWidth', 1.2);
hBadge = title(ax3d, 'STATE: STOP  |  CTRL: LQR', 'Color', [0.9 0.95 1.0], 'FontSize', 11);

%% ===================== RIGHT-TOP: PERFORMANCE TABLE =====================
pTbl = uipanel(gl, 'Title', 'CONTROLLER BENCHMARK (LQR vs PP vs PID)', ...
    'BackgroundColor', [0.13 0.16 0.21], 'ForegroundColor', [0.85 0.92 1.0], ...
    'FontWeight', 'bold', 'FontSize', 12);
pTbl.Layout.Row    = 1;
pTbl.Layout.Column = 3;

tg = uigridlayout(pTbl, [2 1]);
tg.RowHeight = {'1x', 36}; tg.Padding = [8 8 8 8]; tg.BackgroundColor = [0.13 0.16 0.21];

tblUI = uitable(tg, 'FontSize', 11);
if ~isempty(metricsTbl)
    tblUI.Data = metricsTbl(:, {'Controller','CaptureTime_s','SettleTime_2deg_s', ...
        'MaxBalanceTilt_deg','SteadyRMS_Alpha_deg','BalanceRMS_Torque_Nm'});
    tblUI.ColumnName = {'Ctrl','Cap [s]','Settle [s]','MaxTilt [deg]','RMS a [deg]','RMS u [Nm]'};
else
    tblUI.Data = {'Run analyze_controllers to populate'};
end

btnRunBench = uibutton(tg, 'push', 'Text', 'Re-Run 3-Controller Benchmark (Simscape)', ...
    'BackgroundColor', [0.18 0.42 0.65], 'FontColor', 'w', 'FontWeight', 'bold', ...
    'ButtonPushedFcn', @onRunBenchmark);

%% ===================== BOTTOM: LIVE STRIP CHARTS =====================
pPlotA = uipanel(gl, 'Title', 'PENDULUM ANGLE alpha / theta1 [deg] (0 = UPRIGHT)', ...
    'BackgroundColor', [0.13 0.16 0.21], 'ForegroundColor', [0.85 0.92 1.0], ...
    'FontWeight', 'bold', 'FontSize', 11);
pPlotA.Layout.Row    = 2;
pPlotA.Layout.Column = 2;

axA = uiaxes(pPlotA, 'Position', [10 8 485 275], 'Color', [0.07 0.09 0.12], ...
    'XColor', [0.7 0.78 0.88], 'YColor', [0.7 0.78 0.88]);
hold(axA, 'on'); grid(axA, 'on');
yline(axA, 0, '--', 'Color', [0.3 0.9 0.4]);
hLineA = plot(axA, nan, nan, '-', 'Color', [0.30 0.82 1.0], 'LineWidth', 1.6);
ylabel(axA, '\alpha = \theta_1 - 180^\circ [deg]'); xlabel(axA, 'Time [s]'); ylim(axA, [-185 185]);

pPlotB = uipanel(gl, 'Title', 'ARM ANGLE theta0 [deg] & CONTROL SIGNAL u [mN*m]', ...
    'BackgroundColor', [0.13 0.16 0.21], 'ForegroundColor', [0.85 0.92 1.0], ...
    'FontWeight', 'bold', 'FontSize', 11);
pPlotB.Layout.Row    = 2;
pPlotB.Layout.Column = 3;

axB = uiaxes(pPlotB, 'Position', [10 8 440 275], 'Color', [0.07 0.09 0.12], ...
    'XColor', [0.7 0.78 0.88], 'YColor', [0.7 0.78 0.88]);
hold(axB, 'on'); grid(axB, 'on');
hLineTh0 = plot(axB, nan, nan, '-', 'Color', [0.30 0.95 0.60], 'LineWidth', 1.5, 'DisplayName', '\theta_0 [deg]');
hLineU   = plot(axB, nan, nan, '-', 'Color', [1.00 0.65 0.20], 'LineWidth', 1.4, 'DisplayName', 'u [mN\cdotm]');
legend(axB, 'TextColor', 'w', 'Color', [0.12 0.15 0.20], 'Location', 'northwest');
xlabel(axB, 'Time [s]'); ylabel(axB, '\theta_0 [deg]  /  u [mN\cdotm]');

%% Timer for 20 Hz Live Serial Polling & 3D Animation
tmr = timer('ExecutionMode', 'fixedSpacing', 'Period', 0.05, 'TimerFcn', @onTick);
start(tmr);

%% ===================== CALLBACKS & HELPERS =====================
    function lblVal = makeReadout(parent, row, labelTxt, initVal, valColor)
        l1 = uilabel(parent, 'Text', labelTxt, 'FontColor', [0.75 0.82 0.90], 'FontSize', 11);
        l1.Layout.Row = row; l1.Layout.Column = 1;
        lblVal = uilabel(parent, 'Text', initVal, 'FontColor', valColor, ...
            'FontWeight', 'bold', 'FontSize', 12, 'HorizontalAlignment', 'right');
        lblVal.Layout.Row = row; lblVal.Layout.Column = 2;
    end

    function resetBuffers()
        app.tHist(:) = nan; app.aHist(:) = nan; app.th0Hist(:) = nan; app.uHist(:) = nan;
        app.trailX(:) = nan; app.trailY(:) = nan; app.trailZ(:) = nan;
        app.tStart = tic;
    end

    function onModeChanged(src, ~)
        app.mode = src.Value;
        resetBuffers();
        app.replayIdx = 1;
        if strcmp(app.mode, 'Sim Replay')
            lblConn.Text = 'Sim Replay Mode (Offline Digital Twin)';
            lblConn.FontColor = [0.40 0.85 1.0];
        else
            if app.connected
                lblConn.Text = ['CONNECTED: ' ddPort.Value ' (115200 baud)'];
                lblConn.FontColor = [0.25 0.95 0.45];
            else
                lblConn.Text = 'Disconnected — Click Connect COM';
                lblConn.FontColor = [1.0 0.80 0.25];
            end
        end
    end

    function onConnectToggle(src, ~)
        if src.Value
            port = ddPort.Value;
            try
                if ~isempty(app.sp), delete(app.sp); app.sp = []; end
                app.sp = serialport(port, 115200, 'Timeout', 0.1);
                configureTerminator(app.sp, 'LF');
                flush(app.sp);
                app.connected = true;
                app.hasPacket = false;
                resetBuffers();
                src.Text = 'Disconnect';
                src.BackgroundColor = [0.75 0.25 0.25];
                lblConn.Text = ['CONNECTED: ' port ' (115200 baud)'];
                lblConn.FontColor = [0.25 0.95 0.45];
                txtInfo.Value = {['Connected directly to ' port ' @ 115200 baud!'], ...
                                 'Let pendulum hang still, then click START / RUN.'};
            catch ME
                src.Value = false;
                app.connected = false;
                lblConn.Text = ['Port error: ' port ' busy/missing'];
                lblConn.FontColor = [1.0 0.35 0.35];
                txtInfo.Value = {ME.message, 'Close Simulink Monitor & Tune if open, then retry.'};
            end
        else
            disconnectSerial();
            src.Text = 'Connect COM';
            src.BackgroundColor = [0.15 0.45 0.72];
            lblConn.Text = 'Disconnected — Click Connect COM';
            lblConn.FontColor = [1.0 0.80 0.25];
        end
    end

    function disconnectSerial()
        try
            if ~isempty(app.sp) && isvalid(app.sp)
                write(app.sp, uint8('S'), 'uint8'); % Safe STOP before disconnect
                pause(0.05);
                delete(app.sp);
            end
        catch
        end
        app.sp = [];
        app.connected = false;
        app.running = false;
        btnRun.Value = false;
        btnRun.Text = 'START / RUN';
        btnRun.BackgroundColor = [0.14 0.56 0.28];
    end

    function sendCmd(ch)
        if app.connected && ~isempty(app.sp) && isvalid(app.sp)
            try
                write(app.sp, uint8(ch), 'uint8');
            catch
            end
        end
    end

    function onRunToggle(src, ~)
        app.running = src.Value;
        if app.running
            src.Text = 'STOP MOTOR';
            src.BackgroundColor = [0.80 0.20 0.20];
            if strcmp(app.mode, 'Direct COM')
                sendCmd('R');
            else
                app.replayIdx = 1;
                app.replayActive = true;
            end
        else
            src.Text = 'START / RUN';
            src.BackgroundColor = [0.14 0.56 0.28];
            if strcmp(app.mode, 'Direct COM')
                sendCmd('S');
            else
                app.replayActive = false;
            end
        end
    end

    function selectController(name)
        app.ctrlName = name;
        btnLQR.BackgroundColor = [0.25 0.30 0.38];
        btnPP.BackgroundColor  = [0.25 0.30 0.38];
        btnPID.BackgroundColor = [0.25 0.30 0.38];
        switch name
            case 'LQR'
                btnLQR.BackgroundColor = [0.00 0.45 0.74];
                sendCmd('L');
            case 'PP'
                btnPP.BackgroundColor = [0.85 0.33 0.10];
                sendCmd('P');
            case 'PID'
                btnPID.BackgroundColor = [0.13 0.55 0.13];
                sendCmd('I');
        end
        if strcmp(app.mode, 'Sim Replay')
            app.replayIdx = 1;
            resetBuffers();
        end
    end

    function onRecordToggle(src, ~)
        if src.Value
            app.recording = true;
            app.recData = [];
            src.Text = 'Stop & Save Recording';
            src.BackgroundColor = [0.85 0.15 0.15];
        else
            app.recording = false;
            src.Text = 'Record Live Run (.mat)';
            src.BackgroundColor = [0.55 0.22 0.22];
            if ~isempty(app.recData)
                fname = sprintf('hw_log_%s_%s.mat', app.ctrlName, datestr(now,'yyyymmdd_HHMMSS'));
                rec = app.recData; %#ok<NASGU>
                save(fname, 'rec');
                txtInfo.Value = [{['Saved live hardware log: ' fname]}; txtInfo.Value(1:min(end,3))];
            end
        end
    end

    function onRunBenchmark(~, ~)
        txtInfo.Value = {'Running 3-controller Simscape benchmark (LQR, PP, PID)...'};
        drawnow;
        [mTbl, tr] = analyze_controllers(8, true);
        app.traces = tr;
        tblUI.Data = mTbl(:, {'Controller','CaptureTime_s','SettleTime_2deg_s', ...
            'MaxBalanceTilt_deg','SteadyRMS_Alpha_deg','BalanceRMS_Torque_Nm'});
        txtInfo.Value = {'Benchmark complete! Saved performance_comparison.png & .csv.'};
    end

    function onTick(~, ~)
        if ~isvalid(fig), return; end
        tNow = toc(app.tStart);

        if strcmp(app.mode, 'Direct COM')
            if ~app.connected || isempty(app.sp) || ~isvalid(app.sp)
                return;
            end
            % Drain available serial lines and keep the latest valid "$F,..." packet
            gotNew = false;
            try
                nLoop = 0;
                while app.sp.NumBytesAvailable > 0 && nLoop < 20
                    line = strtrim(char(readline(app.sp)));
                    nLoop = nLoop + 1;
                    if startsWith(line, '$F,')
                        vals = sscanf(line(4:end), '%f,%f,%f,%f,%f,%f,%f');
                        if numel(vals) == 7
                            app.lastData = vals(:).';
                            gotNew = true;
                            app.hasPacket = true;
                        end
                    end
                end
            catch
            end
            if ~gotNew && ~app.hasPacket
                return;
            end
            th0   = app.lastData(1);
            alpha = app.lastData(2);
            uVal  = app.lastData(3);
            pwmV  = app.lastData(4);
            stId  = app.lastData(5);
            ctId  = app.lastData(6);
            missV = app.lastData(7);
        else
            if isempty(app.traces) || ~isfield(app.traces, app.ctrlName)
                return;
            end
            tr = app.traces.(app.ctrlName);
            if app.replayActive
                app.replayIdx = app.replayIdx + 10; % 0.05 s step at 200 Hz
                if app.replayIdx > numel(tr.t), app.replayIdx = 1; end
            end
            k = min(app.replayIdx, numel(tr.t));
            tNow  = tr.t(k);
            th0   = tr.theta0(k);
            alpha = tr.alpha(k);
            uVal  = tr.u(k);
            stId  = tr.state_id(k);
            ctId  = tr.ctrl_id(k);
            pwmV  = min(255, round(abs(uVal) / 0.045 * 255));
            missV = 0;
        end

        if app.recording
            app.recData(end+1, :) = [tNow, th0, alpha, uVal, stId, ctId, pwmV, missV];
        end

        % Update Readouts
        stateNames = {'STOP', 'SWING-UP', 'BALANCE', 'RECOVERY'};
        stateCols  = {[0.7 0.75 0.82], [1.0 0.78 0.20], [0.22 0.95 0.45], [1.0 0.30 0.30]};
        sIdx = max(1, min(4, round(stId)));
        lblState.Text = stateNames{sIdx};
        lblState.FontColor = stateCols{sIdx};

        ctrlNames = {'NONE', 'SWING', 'PP', 'PID', 'LQR'};
        cIdx = max(1, min(5, round(ctId) + 1));

        th1_deg = mod(rad2deg(alpha + pi), 360);
        lblAlpha.Text = sprintf('%.0f\x00B0 / %+.1f\x00B0', th1_deg, rad2deg(alpha));
        lblTheta.Text = sprintf('%+.1f deg', rad2deg(th0));
        lblPwm.Text   = sprintf('%+.1f | %3.0f | %d', uVal*1000, pwmV, round(missV));
        hBadge.String = sprintf('STATE: %s  |  CTRL: %s  |  u = %+.1f mN*m', stateNames{sIdx}, ctrlNames{cIdx}, uVal*1000);

        % Update 3D Digital Twin Kinematics
        px = app.L0 * cos(th0);
        py = app.L0 * sin(th0);
        pz = 0;
        th1 = alpha + pi;
        tx = -sin(th0); ty = cos(th0);
        bx = px + app.Lp * sin(th1) * tx;
        by = py + app.Lp * sin(th1) * ty;
        bz = pz - app.Lp * cos(th1);

        set(hArm,   'XData', [0 px],  'YData', [0 py],  'ZData', [0 pz]);
        set(hPivot, 'XData', px,      'YData', py,      'ZData', pz);
        set(hRod,   'XData', [px bx], 'YData', [py by], 'ZData', [pz bz]);
        set(hBob,   'XData', bx,      'YData', by,      'ZData', bz, ...
                    'MarkerFaceColor', stateCols{sIdx});

        app.trailX = [app.trailX(2:end), bx];
        app.trailY = [app.trailY(2:end), by];
        app.trailZ = [app.trailZ(2:end), bz];
        set(hTrail, 'XData', app.trailX, 'YData', app.trailY, 'ZData', app.trailZ);

        % Update Rolling Strip Charts
        app.tHist   = [app.tHist(2:end),   tNow];
        app.aHist   = [app.aHist(2:end),   rad2deg(alpha)];
        app.th0Hist = [app.th0Hist(2:end), rad2deg(th0)];
        app.uHist   = [app.uHist(2:end),   uVal * 1000];
        set(hLineA,   'XData', app.tHist, 'YData', app.aHist);
        set(hLineTh0, 'XData', app.tHist, 'YData', app.th0Hist);
        set(hLineU,   'XData', app.tHist, 'YData', app.uHist);
    end

    function onClose(src, ~)
        try
            stop(tmr); delete(tmr);
        catch
        end
        disconnectSerial();
        delete(src);
    end
end

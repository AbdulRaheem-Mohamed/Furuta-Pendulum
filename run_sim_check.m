function results = run_sim_check(stopTime, makePlot)
%RUN_SIM_CHECK  Runs the Furuta pendulum Simscape simulation (hybridAssembly.slx)
% for all three balancing controllers (LQR, Pole Placement, Cascaded PID) from
% the hanging start position (theta1 = 0) and reports swing-up & balance metrics.
%
%   results = run_sim_check          % 10 s run for LQR, PP, and PID + comparison plot
%   results = run_sim_check(8, false)

if nargin < 1, stopTime = 10; end
if nargin < 2, makePlot = true; end

mdl = 'hybridAssembly';
evalin('base', 'clear smiData; hybridAssembly_DataFile1; pendulum_params;');
load_system(mdl);
cleanup = onCleanup(@() close_system(mdl, 0));

% Configure transient signal logging for verification (does not modify saved .slx)
set_param(mdl, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout');
phS = get_param([mdl '/Subsystem'], 'PortHandles');
phC = get_param([mdl '/Pendulum_Supervisor'], 'PortHandles');
set_param(phS.Outport(1), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'theta0');
set_param(phS.Outport(3), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'theta1');
set_param(phC.Outport(1), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'u');
set_param(phC.Outport(2), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'state_id');
set_param(phC.Outport(3), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'ctrl_id');

cases = { ...
    'LQR', 1, 1;   % Use_LQR_Switch = 1 (LQR_2), Controller_Switch = 1
    'PP',  0, 1;   % Use_LQR_Switch = 0, Controller_Switch = 1 (PP_0)
    'PID', 0, 0};  % Use_LQR_Switch = 0, Controller_Switch = 0 (PID_1)

results = struct();

if makePlot
    fig = figure('Name', 'Furuta Simscape Simulation Verification', 'Color', 'w', ...
                 'Position', [100 100 1000 720]);
    colors = lines(3);
end

for idx = 1:size(cases, 1)
    name = cases{idx, 1};
    swLQR = num2str(cases{idx, 2});
    swPP  = num2str(cases{idx, 3});

    set_param([mdl '/Use_LQR_Switch'],    'sw', swLQR);
    set_param([mdl '/Controller_Switch'], 'sw', swPP);

    out = sim(mdl, 'StopTime', num2str(stopTime));
    logs = out.logsout;

    th0 = getSig(logs, 'theta0');
    th1 = getSig(logs, 'theta1');
    u   = getSig(logs, 'u');
    st  = getSig(logs, 'state_id');
    ct  = getSig(logs, 'ctrl_id');

    t = th1.Time;
    alpha = mod(th1.Data, 2*pi) - pi;

    balIdx = find(st.Data == 3, 1, 'first');
    if isempty(balIdx)
        t_capture = NaN;
    else
        t_capture = st.Time(balIdx);
    end

    tail = t >= max(t_capture + 2.0, stopTime - 2.0);
    if ~any(tail), tail = t >= stopTime - 2.0; end

    maxAlphaTail = max(abs(alpha(tail)));
    finalAlpha   = alpha(end);
    finalTheta0  = th0.Data(end);
    peakU        = max(abs(u.Data));
    finalState   = st.Data(end);
    finalCtrl    = ct.Data(end);

    results.(name) = struct( ...
        't_capture',      t_capture, ...
        'final_state',    finalState, ...
        'final_ctrl',     finalCtrl, ...
        'max_alpha_tail', maxAlphaTail, ...
        'final_alpha',    finalAlpha, ...
        'final_theta0',   finalTheta0, ...
        'peak_u',         peakU);

    fprintf('[%-3s] capture=%.3fs | final(state=%d, ctrl=%d) | max|alpha|_tail=%.4f rad (%.2f deg) | final theta0=%.3f rad | peak|u|=%.4f N*m\n', ...
            name, t_capture, finalState, finalCtrl, maxAlphaTail, rad2deg(maxAlphaTail), finalTheta0, peakU);

    if makePlot
        subplot(3,1,1); hold on; grid on;
        plot(t, rad2deg(alpha), 'Color', colors(idx,:), 'LineWidth', 1.3, 'DisplayName', name);
        ylabel('\alpha [deg] (0 = upright)'); title('Furuta Pendulum Simscape Verification (Swing-up + Balance)');
        legend('Location', 'northeast');

        subplot(3,1,2); hold on; grid on;
        plot(th0.Time, rad2deg(th0.Data), 'Color', colors(idx,:), 'LineWidth', 1.3, 'DisplayName', name);
        ylabel('\theta_0 arm [deg]');

        subplot(3,1,3); hold on; grid on;
        plot(u.Time, u.Data, 'Color', colors(idx,:), 'LineWidth', 1.3, 'DisplayName', name);
        ylabel('u [N\cdotm]'); xlabel('t [s]');
    end
end

if makePlot
    exportgraphics(fig, 'sim_verification.png', 'Resolution', 150);
    fprintf('Saved plot: sim_verification.png\n');
end
end

function ts = getSig(logs, sigName)
ds = logs.find('Name', sigName);
ts = ds.getElement(1).Values;
end

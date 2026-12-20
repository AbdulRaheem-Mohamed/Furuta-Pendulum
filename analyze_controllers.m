function [metricsTbl, traces] = analyze_controllers(stopTime, makePlots)
%ANALYZE_CONTROLLERS  Comprehensive performance comparison of LQR, Pole
% Placement (PP), and Cascaded PID on the Furuta pendulum using the exact
% hardware-verified gains from pendulum_hw_params.m.
%
% Outputs:
%   metricsTbl - MATLAB table of quantitative performance metrics
%   traces     - struct with full time-series (LQR, PP, PID) for Digital Twin replay
%
% Generated files (submission-ready):
%   performance_comparison.png    - 4-panel time-domain comparison (alpha, zoomed balance, arm, torque)
%   performance_metrics_bar.png   - Bar chart comparing key control metrics
%   performance_comparison.csv    - Quantitative metrics table for report
%   performance_comparison.mat    - Saved metrics + time-series traces

if nargin < 1, stopTime  = 10;   end
if nargin < 2, makePlots = true; end

mdl = 'hybridAssembly';
evalin('base', 'clear smiData; hybridAssembly_DataFile1;');
load_system(mdl);
% Load hardware-verified gains AFTER load_system so hybridAssembly PreLoadFcn does not overwrite them
evalin('base', 'pendulum_hw_params;');
cleanup = onCleanup(@() close_system(mdl, 0));

% Transient signal logging (does not modify saved .slx)
set_param(mdl, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout');
phS = get_param([mdl '/Subsystem'], 'PortHandles');
phC = get_param([mdl '/Pendulum_Supervisor'], 'PortHandles');
set_param(phS.Outport(1), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'theta0');
set_param(phS.Outport(3), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'theta1');
set_param(phC.Outport(1), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'u');
set_param(phC.Outport(2), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'state_id');
set_param(phC.Outport(3), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'ctrl_id');

cases = { ...
    'LQR', 1, 1, [0.00 0.45 0.74]; ...   % Blue
    'PP',  0, 1, [0.85 0.33 0.10]; ...   % Orange-Red
    'PID', 0, 0, [0.13 0.55 0.13]};      % Green

nCases = size(cases, 1);
Controller    = cell(nCases, 1);
CaptureTime_s = nan(nCases, 1);
SettleTime2d  = nan(nCases, 1);
Overshoot_deg = nan(nCases, 1);
SS_RMS_deg    = nan(nCases, 1);
SS_Arm_deg    = nan(nCases, 1);
PeakTorque_Nm = nan(nCases, 1);
Bal_RMS_u_Nm  = nan(nCases, 1);
CtrlEnergy    = nan(nCases, 1);
MaxEigMod     = nan(nCases, 1);

lqr_sysd = evalin('base', 'lqr_sysd');
lqr_K    = evalin('base', 'lqr_K');
pp_K     = evalin('base', 'pp_K');

traces = struct();

fprintf('\n================ 3-Controller Performance Analysis (T = %.1f s) ================\n', stopTime);

for i = 1:nCases
    name  = cases{i, 1};
    swLQR = num2str(cases{i, 2});
    swPP  = num2str(cases{i, 3});

    set_param([mdl '/Use_LQR_Switch'],    'sw', swLQR);
    set_param([mdl '/Controller_Switch'], 'sw', swPP);

    out  = sim(mdl, 'StopTime', num2str(stopTime));
    logs = out.logsout;

    th0 = getSig(logs, 'theta0');
    th1 = getSig(logs, 'theta1');
    u   = getSig(logs, 'u');
    st  = getSig(logs, 'state_id');
    ct  = getSig(logs, 'ctrl_id');

    % Resample onto uniform 200 Hz grid for clean comparison & Digital Twin replay
    t = (0:0.005:stopTime)';
    th0_u = interp1(th0.Time, th0.Data, t, 'linear', 'extrap');
    th1_u = interp1(th1.Time, th1.Data, t, 'linear', 'extrap');
    u_u   = interp1(u.Time,   u.Data,   t, 'previous', 'extrap');
    st_u  = interp1(st.Time,  st.Data,  t, 'previous', 'extrap');
    ct_u  = interp1(ct.Time,  ct.Data,  t, 'previous', 'extrap');

    alpha = mod(th1_u, 2*pi) - pi;
    alpha_deg = rad2deg(alpha);
    th0_deg   = rad2deg(th0_u);

    % Find final sustained Balance entry (last time state transitioned into 3 and stayed)
    nonBalIdx = find(st_u ~= 3, 1, 'last');
    if isempty(nonBalIdx)
        balIdx = 1;
    elseif nonBalIdx < numel(st_u)
        balIdx = nonBalIdx + 1;
    else
        balIdx = [];
    end
    if isempty(balIdx)
        t_cap = NaN;
        t_set = NaN;
        ov_deg = NaN;
        rms_a  = NaN;
        arm_ss = NaN;
        rms_u  = NaN;
    else
        t_cap = t(balIdx);
        balMask = t >= t_cap;
        balAlpha = abs(alpha_deg(balMask));
        balT     = t(balMask);

        % Settling time to within +-2 deg after capture
        outsideIdx = find(balAlpha > 2.0, 1, 'last');
        if isempty(outsideIdx)
            t_set = 0;
        elseif outsideIdx < numel(balT)
            t_set = balT(outsideIdx + 1) - t_cap;
        else
            t_set = NaN;
        end

        % Peak pendulum deflection during Balance (capture overshoot)
        ov_deg = max(balAlpha);

        % Steady-state window: last 3 seconds
        ssMask = t >= max(t_cap + 2.0, stopTime - 3.0);
        rms_a  = sqrt(mean(alpha_deg(ssMask).^2));
        arm_ss = max(abs(th0_deg(ssMask) - mean(th0_deg(ssMask))));
        rms_u  = sqrt(mean(u_u(balMask).^2));
    end

    peak_u = max(abs(u_u));
    energy = trapz(t, u_u.^2);

    if strcmp(name, 'LQR')
        maxEig = max(abs(eig(lqr_sysd.A - lqr_sysd.B * lqr_K)));
    elseif strcmp(name, 'PP')
        maxEig = max(abs(eig(lqr_sysd.A - lqr_sysd.B * pp_K)));
    else
        maxEig = NaN;
    end

    Controller{i}    = name;
    CaptureTime_s(i) = t_cap;
    SettleTime2d(i)  = t_set;
    Overshoot_deg(i) = ov_deg;
    SS_RMS_deg(i)    = rms_a;
    SS_Arm_deg(i)    = arm_ss;
    PeakTorque_Nm(i) = peak_u;
    Bal_RMS_u_Nm(i)  = rms_u;
    CtrlEnergy(i)    = energy;
    MaxEigMod(i)     = maxEig;

    traces.(name) = struct('t', t, 'theta0', th0_u, 'theta1', th1_u, ...
        'alpha', alpha, 'u', u_u, 'state_id', st_u, 'ctrl_id', ct_u);
end

metricsTbl = table(Controller, CaptureTime_s, SettleTime2d, Overshoot_deg, ...
    SS_RMS_deg, SS_Arm_deg, PeakTorque_Nm, Bal_RMS_u_Nm, CtrlEnergy, MaxEigMod, ...
    'VariableNames', {'Controller', 'CaptureTime_s', 'SettleTime_2deg_s', ...
    'MaxBalanceTilt_deg', 'SteadyRMS_Alpha_deg', 'SteadyArmSwing_deg', ...
    'PeakTorque_Nm', 'BalanceRMS_Torque_Nm', 'ControlEnergy_N2m2s', 'MaxDiscreteEig'});

disp(metricsTbl);
writetable(metricsTbl, 'performance_comparison.csv');
save('performance_comparison.mat', 'metricsTbl', 'traces');
fprintf('Saved: performance_comparison.csv & performance_comparison.mat\n');

if makePlots
    % Figure 1: 4-panel time-domain comparison (explicit light theme for crisp report export)
    fig1 = figure('Name', 'Controller Performance Comparison', 'Color', 'w', ...
                  'Position', [80 60 1120 820], 'Visible', 'off');
    try theme(fig1, 'light'); catch, end

    ax1 = subplot(4,1,1); hold on; grid on; set(ax1,'Color','w','XColor','k','YColor','k');
    for i = 1:nCases
        tr = traces.(cases{i,1});
        plot(tr.t, rad2deg(tr.alpha), 'Color', cases{i,4}, 'LineWidth', 1.5, 'DisplayName', cases{i,1});
    end
    yline(0, 'k--', 'HandleVisibility', 'off');
    ylabel('\alpha [deg]','Color','k'); title('Furuta Pendulum: LQR vs Pole Placement vs Cascaded PID','Color','k');
    legend('Location', 'northeast', 'Orientation', 'horizontal', 'TextColor', 'k', 'Color', 'w');

    ax2 = subplot(4,1,2); hold on; grid on; set(ax2,'Color','w','XColor','k','YColor','k');
    for i = 1:nCases
        tr = traces.(cases{i,1});
        plot(tr.t, rad2deg(tr.alpha), 'Color', cases{i,4}, 'LineWidth', 1.5, 'DisplayName', cases{i,1});
    end
    yline(2, 'k:', 'HandleVisibility', 'off'); yline(-2, 'k:', 'HandleVisibility', 'off');
    ylim([-15 15]); xlim([0.4 3.5]);
    ylabel('\alpha zoom [deg]','Color','k'); title('Upright Stabilization Zoom (\pm2^\circ settling band, 0.4-3.5 s)','Color','k');

    ax3 = subplot(4,1,3); hold on; grid on; set(ax3,'Color','w','XColor','k','YColor','k');
    for i = 1:nCases
        tr = traces.(cases{i,1});
        plot(tr.t, rad2deg(tr.theta0), 'Color', cases{i,4}, 'LineWidth', 1.5, 'DisplayName', cases{i,1});
    end
    ylabel('\theta_0 Arm [deg]','Color','k');

    ax4 = subplot(4,1,4); hold on; grid on; set(ax4,'Color','w','XColor','k','YColor','k');
    for i = 1:nCases
        tr = traces.(cases{i,1});
        plot(tr.t, tr.u * 1000, 'Color', cases{i,4}, 'LineWidth', 1.4, 'DisplayName', cases{i,1});
    end
    ylabel('Torque u [mN\cdotm]','Color','k'); xlabel('Time [s]','Color','k');

    exportgraphics(fig1, 'performance_comparison.png', 'Resolution', 180, 'BackgroundColor', 'white');
    close(fig1);

    % Figure 2: Quantitative metrics bar chart (explicit light theme)
    fig2 = figure('Name', 'Quantitative Metrics Comparison', 'Color', 'w', ...
                  'Position', [100 100 1080 420], 'Visible', 'off');
    try theme(fig2, 'light'); catch, end
    cats = categorical({'LQR', 'PP', 'PID'});
    cats = reordercats(cats, {'LQR', 'PP', 'PID'});
    barColors = vertcat(cases{:,4});

    a1 = subplot(1,4,1); b = bar(cats, SettleTime2d); b.FaceColor = 'flat'; b.CData = barColors;
    set(a1,'Color','w','XColor','k','YColor','k'); grid on; ylabel('Time [s]','Color','k'); title('Settling Time (\pm2^\circ)','Color','k');

    a2 = subplot(1,4,2); b = bar(cats, Overshoot_deg); b.FaceColor = 'flat'; b.CData = barColors;
    set(a2,'Color','w','XColor','k','YColor','k'); grid on; ylabel('Angle [deg]','Color','k'); title('Max Balance Tilt','Color','k');

    a3 = subplot(1,4,3); b = bar(cats, SS_Arm_deg); b.FaceColor = 'flat'; b.CData = barColors;
    set(a3,'Color','w','XColor','k','YColor','k'); grid on; ylabel('Arm Swing [deg]','Color','k'); title('Steady Arm Drift','Color','k');

    a4 = subplot(1,4,4); b = bar(cats, Bal_RMS_u_Nm * 1000); b.FaceColor = 'flat'; b.CData = barColors;
    set(a4,'Color','w','XColor','k','YColor','k'); grid on; ylabel('RMS u [mN\cdotm]','Color','k'); title('Balance Effort','Color','k');

    sgtitle('Furuta Pendulum Quantitative Performance Summary', 'FontWeight', 'bold', 'Color', 'k');
    exportgraphics(fig2, 'performance_metrics_bar.png', 'Resolution', 180, 'BackgroundColor', 'white');
    close(fig2);

    fprintf('Saved plots: performance_comparison.png & performance_metrics_bar.png\n');
end
end

function ts = getSig(logs, sigName)
ds = logs.find('Name', sigName);
ts = ds.getElement(1).Values;
end

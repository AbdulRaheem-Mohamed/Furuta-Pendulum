function plot_sim_vs_experiment(hwLogFile, ctrlName)
%PLOT_SIM_VS_EXPERIMENT  Overlays a real hardware run recorded by
% furuta_dashboard.m (hw_log_*.mat) onto the corresponding Simscape
% simulation trace (performance_comparison.mat) and saves sim_vs_experiment.png.
%
% Usage:
%   plot_sim_vs_experiment('hw_log_LQR_20261219_163000.mat', 'LQR')
%   plot_sim_vs_experiment   % auto-picks the newest hw_log_*.mat in folder

if nargin < 1 || isempty(hwLogFile)
    files = dir('hw_log_*.mat');
    if isempty(files)
        error('No hw_log_*.mat found. Record a live run in furuta_dashboard first!');
    end
    [~, idx] = max([files.datenum]);
    hwLogFile = files(idx).name;
end
if nargin < 2 || isempty(ctrlName)
    if contains(hwLogFile, 'PP'), ctrlName = 'PP';
    elseif contains(hwLogFile, 'PID'), ctrlName = 'PID';
    else, ctrlName = 'LQR';
    end
end

S = load('performance_comparison.mat');
H = load(hwLogFile);
rec = H.rec;  % [tNow, th0, alpha, uVal, stId, ctId, pwmV, missV] (or 7-col legacy)

t_hw = rec(:,1) - rec(1,1);
th0_hw = rad2deg(rec(:,2));
a_hw   = rad2deg(rec(:,3));
if size(rec, 2) >= 8
    u_hw = rec(:,4) * 1000;
    st_hw = rec(:,5);
else
    u_hw = rec(:,6) / 255 * 45;
    st_hw = rec(:,4);
end

tr = S.traces.(ctrlName);
t_sim = tr.t;
a_sim = rad2deg(tr.alpha);
th0_sim = rad2deg(tr.theta0);
u_sim = tr.u * 1000;

% Align both traces at Balance entry (state == 3)
iHw  = find(st_hw == 3, 1, 'first');
iSim = find(tr.state_id == 3, 1, 'first');
if ~isempty(iHw),  t_hw  = t_hw  - t_hw(iHw);   end
if ~isempty(iSim), t_sim = t_sim - t_sim(iSim); end

fig = figure('Name', 'Simulation vs Experiment', 'Color', 'w', ...
             'Position', [80 80 1080 700], 'Visible', 'off');
try theme(fig, 'light'); catch, end

ax1 = subplot(3,1,1); hold on; grid on; set(ax1,'Color','w','XColor','k','YColor','k');
plot(t_sim, a_sim, '-',  'Color', [0.00 0.45 0.74], 'LineWidth', 1.7, 'DisplayName', ['Simscape (' ctrlName ')']);
plot(t_hw,  a_hw,  '--', 'Color', [0.85 0.33 0.10], 'LineWidth', 1.6, 'DisplayName', ['Real Hardware (' ctrlName ')']);
xline(0, 'k:', 'Balance Catch', 'HandleVisibility', 'off');
ylabel('\alpha [deg]','Color','k');
title(['Simulation vs Real Hardware Experiment (' ctrlName ' Controller, Aligned at Balance Entry)'],'Color','k');
legend('Location', 'northeast', 'TextColor', 'k', 'Color', 'w');

ax2 = subplot(3,1,2); hold on; grid on; set(ax2,'Color','w','XColor','k','YColor','k');
plot(t_sim, th0_sim, '-',  'Color', [0.00 0.45 0.74], 'LineWidth', 1.7);
plot(t_hw,  th0_hw,  '--', 'Color', [0.85 0.33 0.10], 'LineWidth', 1.6);
xline(0, 'k:', 'HandleVisibility', 'off');
ylabel('\theta_0 Arm [deg]','Color','k');

ax3 = subplot(3,1,3); hold on; grid on; set(ax3,'Color','w','XColor','k','YColor','k');
plot(t_sim, u_sim, '-',  'Color', [0.00 0.45 0.74], 'LineWidth', 1.6);
plot(t_hw,  u_hw,  '--', 'Color', [0.85 0.33 0.10], 'LineWidth', 1.5);
xline(0, 'k:', 'HandleVisibility', 'off');
ylabel('Torque u [mN\cdotm]','Color','k'); xlabel('Time Relative to Balance Catch [s]','Color','k');

exportgraphics(fig, 'sim_vs_experiment.png', 'Resolution', 180, 'BackgroundColor', 'white');
close(fig);
fprintf('Saved overlaid comparison plot: sim_vs_experiment.png (from %s)\n', hwLogFile);
end

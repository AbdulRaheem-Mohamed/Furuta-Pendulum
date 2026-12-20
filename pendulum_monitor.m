function data = pendulum_monitor(port, seconds)
%PENDULUM_MONITOR  Live plot + logging of the Arduino Furuta controller.
%   data = pendulum_monitor('COM5', 30)
%
%   Shows arm angle, pendulum deviation from upright, torque and the state.
%   Saves everything to pendulum_log_<date>.mat and returns it as a table.
%
%   To send commands while it runs, open a second MATLAB window, or after it
%   finishes use:   s = serialport('COM5', 250000); writeline(s, "g pid_kp_in 0.06");
%
%   States: 1 Stop  2 Swing  3 Balance  4 Recovery
%   Ctrl  : 0 none  1 swing-up  2 PP  3 PID

if nargin < 1, port = 'COM5'; end
if nargin < 2, seconds = 30; end

s = serialport(port, 250000);
configureTerminator(s, "LF");
flush(s);
cleanup = onCleanup(@() clear('s'));

N = seconds * 60;
D = nan(N, 10); k = 0;

fig = figure('Name', 'Furuta pendulum', 'Color', 'w');
ax1 = subplot(3,1,1); h1 = plot(ax1, nan, nan, nan, nan); grid(ax1, 'on');
ylabel(ax1, 'rad'); legend(ax1, '\theta_0 arm', '\alpha pendulum (0 = up)');
ax2 = subplot(3,1,2); h2 = plot(ax2, nan, nan); grid(ax2, 'on'); ylabel(ax2, 'u [N·m]');
ax3 = subplot(3,1,3); h3 = stairs(ax3, nan, nan); grid(ax3, 'on');
ylabel(ax3, 'state'); ylim(ax3, [0.5 4.5]); yticks(ax3, 1:4);
yticklabels(ax3, {'Stop','Swing','Balance','Recovery'}); xlabel(ax3, 't [s]');

tStart = tic;
while toc(tStart) < seconds && isvalid(fig)
    line = readline(s);
    if isempty(line) || startsWith(line, "#")
        if ~isempty(line), disp(line); end
        continue
    end
    v = str2double(split(line, ","));
    if numel(v) ~= 10 || any(isnan(v)), continue; end
    k = k + 1; D(k,:) = v';
    if mod(k, 10) == 0
        t = (D(1:k,1) - D(1,1)) / 1000;
        set(h1(1), 'XData', t, 'YData', D(1:k,4)/1000);
        set(h1(2), 'XData', t, 'YData', D(1:k,6)/1000);
        set(h2,    'XData', t, 'YData', D(1:k,9)/1e6);
        set(h3,    'XData', t, 'YData', D(1:k,2));
        drawnow limitrate
    end
end

D = D(1:k,:);
data = array2table([(D(:,1)-D(1,1))/1000, D(:,2:3), D(:,4:8)/1000, D(:,9)/1e6, D(:,10)], ...
    'VariableNames', {'t','state','ctrl','theta0','theta1','alpha','theta0_dot','theta1_dot','u','pwm'});
fname = sprintf('pendulum_log_%s.mat', datestr(now, 'yyyymmdd_HHMMSS')); %#ok<TNOW1,DATST>
save(fname, 'data');
fprintf('Saved %d samples to %s\n', height(data), fname);
end

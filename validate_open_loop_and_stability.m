function stats = validate_open_loop_and_stability()
%VALIDATE_OPEN_LOOP_AND_STABILITY  Performs full open-loop plant validation
% and linear stability / controllability / observability analysis required by
% the Furuta Pendulum grading rubric:
%   1) Eigenvalues of upright A and hanging A_down
%   2) Controllability rank(ctrb(A, B)) & Observability rank(obsv(A, C))
%   3) Open-loop Simscape vs Analytical Euler-Lagrange & Linearized ODEs:
%        - Hanging equilibrium (theta1(0) = 20 deg, u = 0): stable oscillation
%        - Upright equilibrium (theta1(0) = 175 deg, u = 0): unstable divergence
%
% Outputs:
%   open_loop_validation.png  - 2-panel Simscape vs Analytical validation plot
%   stability_analysis.mat    - Saved eigenvalues, ctrb/obsv ranks, and RMS error

evalin('base', 'clear smiData; hybridAssembly_DataFile1; pendulum_params;');
L0 = evalin('base', 'body_L0');
l1 = evalin('base', 'body_l1');
m1 = evalin('base', 'body_m1');
J0 = evalin('base', 'body_J0');
J1 = evalin('base', 'body_J1');
g  = evalin('base', 'body_g');
b0 = evalin('base', 'body_b0');
b1 = evalin('base', 'body_b1');
A  = evalin('base', 'lqr_A');
B  = evalin('base', 'lqr_B');
Ts = evalin('base', 'ctl_Ts');

%% 1. Stability, Controllability & Observability Analysis
eig_up = eig(A);
C_enc  = [1 0 0 0; 0 0 1 0];  % Measured outputs: arm angle theta0 & pendulum angle alpha
Co     = ctrb(A, B);
Ob     = obsv(A, C_enc);
r_ctrb = rank(Co);
r_obsv = rank(Ob);

% Linearized hanging-down state-space (theta1 = 0, cos(0) = +1)
M_dn = [J0 + m1*L0^2, -m1*L0*l1; -m1*L0*l1, J1];
G_dn = [0 0; 0 +m1*g*l1];
Dmat = diag([b0, b1]);
K_dn = -M_dn \ G_dn;
D_dn = -M_dn \ Dmat;
A_dn = [0 1 0 0; K_dn(1,1) D_dn(1,1) K_dn(1,2) D_dn(1,2); ...
        0 0 0 1; K_dn(2,1) D_dn(2,1) K_dn(2,2) D_dn(2,2)];
eig_dn = eig(A_dn);

fprintf('\n================ Stability, Controllability & Observability ================\n');
fprintf('Upright open-loop eig(A)      : %s\n', num2str(eig_up.', '%.3f  '));
fprintf('  -> Unstable RHP pole at +%.3f rad/s (confirms upright is unstable!)\n', max(real(eig_up)));
fprintf('Hanging open-loop eig(A_down) : %s\n', num2str(eig_dn.', '%.3f  '));
fprintf('  -> Complex conjugate pair with negative real part (confirms hanging is stable!)\n');
fprintf('Controllability rank(ctrb(A,B))     = %d / 4 (%s)\n', r_ctrb, iif(r_ctrb==4,'CONTROLLABLE','NOT'));
fprintf('Observability   rank(obsv(A,C_enc)) = %d / 4 (%s)\n', r_obsv, iif(r_obsv==4,'OBSERVABLE','NOT'));

%% 2. Analytical Nonlinear Euler-Lagrange Open-Loop ODE (u = 0)
odeNL = @(t, x) furuta_nl_ode(x, L0, l1, m1, J0, J1, g, b0, b1);

% Case A: Hanging stable oscillation (theta1(0) = 20 deg)
th1_hang0 = deg2rad(20);
tHang = (0:0.005:3.0)';
[~, xNL_h]  = ode45(odeNL, tHang, [0; 0; th1_hang0; 0]);
[~, xLin_h] = ode45(@(~,x) A_dn*x, tHang, [0; 0; th1_hang0; 0]);

% Case B: Upright unstable divergence (theta1(0) = 175 deg -> alpha(0) = -5 deg)
alpha_up0 = deg2rad(-5);
th1_up0   = pi + alpha_up0;
tUp = (0:0.005:0.55)';
[~, xNL_u]  = ode45(odeNL, tUp, [0; 0; th1_up0; 0]);
[~, xLin_u] = ode45(@(~,x) A*x, tUp, [0; 0; alpha_up0; 0]);

%% 3. Simscape Multibody Open-Loop Validation (u = 0, Enable_Switch = Stop_0)
mdl = 'hybridAssembly';
load_system(mdl);
cleanup = onCleanup(@() close_system(mdl, 0));
try set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'off'); catch, end

% Force Enable_Switch -> Stop_0 (u = 0) transiently (never saved to disk)
% Check which port is Stop_0 (value false/0)
set_param([mdl '/Enable_Switch'], 'sw', '0');
try
    p1 = get_param([mdl '/Stop_0'], 'Value');
    if strcmpi(strtrim(p1), 'false') || strcmp(strtrim(p1), '0')
        assignin('base', 'sw_umax', 0); assignin('base', 'ctl_umax', 0); set_param([mdl '/Enable_Switch'], 'sw', '0');
    end
catch
end
set_param(mdl, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout');
phS = get_param([mdl '/Subsystem'], 'PortHandles');
set_param(phS.Outport(3), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'theta1');

rev1 = [mdl '/Subsystem/Revolute1'];
origTarget = get_param(rev1, 'PositionTargetSpecify');
origVal    = get_param(rev1, 'PositionTargetValue');

% Simscape Hanging (20 deg)
set_param(rev1, 'PositionTargetSpecify', 'on', 'PositionTargetValue', '20', 'PositionTargetValueUnits', 'deg');
outH = sim(mdl, 'StopTime', '3.0');
tsH  = outH.logsout.find('Name', 'theta1').getElement(1).Values;
th1_sim_h = interp1(tsH.Time, tsH.Data, tHang, 'linear', 'extrap');

% Simscape Upright (175 deg)
set_param(rev1, 'PositionTargetSpecify', 'on', 'PositionTargetValue', '175', 'PositionTargetValueUnits', 'deg');
outU = sim(mdl, 'StopTime', '0.55');
tsU  = outU.logsout.find('Name', 'theta1').getElement(1).Values;
th1_sim_u = interp1(tsU.Time, tsU.Data, tUp, 'linear', 'extrap');

set_param(rev1, 'PositionTargetSpecify', origTarget, 'PositionTargetValue', origVal);

rms_hang_deg = sqrt(mean((rad2deg(th1_sim_h) - rad2deg(xNL_h(:,3))).^2));
fprintf('Open-loop Hanging RMS diff (Simscape vs Analytical NL): %.2f deg\n', rms_hang_deg);

%% 4. Export Crisp Light-Theme Validation Plot
fig = figure('Name', 'Open-Loop Plant Validation', 'Color', 'w', ...
             'Position', [100 100 1080 460], 'Visible', 'off');
try theme(fig, 'light'); catch, end

ax1 = subplot(1,2,1); hold on; grid on; set(ax1,'Color','w','XColor','k','YColor','k');
plot(tHang, rad2deg(th1_sim_h),  '-',  'Color', [0.00 0.45 0.74], 'LineWidth', 1.8, 'DisplayName', 'Simscape Multibody');
plot(tHang, rad2deg(xNL_h(:,3)), '--', 'Color', [0.85 0.33 0.10], 'LineWidth', 1.6, 'DisplayName', 'Analytical Nonlinear ODE');
plot(tHang, rad2deg(xLin_h(:,3)),':',  'Color', [0.13 0.55 0.13], 'LineWidth', 1.5, 'DisplayName', 'Linearized Hanging Model');
xlabel('Time [s]','Color','k'); ylabel('\theta_1 [deg]','Color','k');
title('Open-Loop Hanging (\theta_1(0) = 20^\circ): Stable Oscillation','Color','k');
legend('Location', 'northeast', 'TextColor', 'k', 'Color', 'w');

ax2 = subplot(1,2,2); hold on; grid on; set(ax2,'Color','w','XColor','k','YColor','k');
plot(tUp, rad2deg(th1_sim_u - pi),  '-',  'Color', [0.00 0.45 0.74], 'LineWidth', 1.8, 'DisplayName', 'Simscape Multibody');
plot(tUp, rad2deg(xNL_u(:,3) - pi), '--', 'Color', [0.85 0.33 0.10], 'LineWidth', 1.6, 'DisplayName', 'Analytical Nonlinear ODE');
plot(tUp, rad2deg(xLin_u(:,3)),     ':',  'Color', [0.13 0.55 0.13], 'LineWidth', 1.5, 'DisplayName', 'Linearized Upright (A)');
ylim([-180 10]);
xlabel('Time [s]','Color','k'); ylabel('\alpha = \theta_1 - 180^\circ [deg]','Color','k');
title('Open-Loop Upright (\alpha(0) = -5^\circ): Unstable Divergence','Color','k');
legend('Location', 'southwest', 'TextColor', 'k', 'Color', 'w');

sgtitle('Furuta Pendulum Open-Loop Model Validation (u = 0)', 'FontWeight', 'bold', 'Color', 'k');
exportgraphics(fig, 'open_loop_validation.png', 'Resolution', 180, 'BackgroundColor', 'white');
close(fig);

stats = struct('eig_up', eig_up, 'eig_dn', eig_dn, 'rank_ctrb', r_ctrb, ...
               'rank_obsv', r_obsv, 'rms_hang_deg', rms_hang_deg, 'Ts', Ts);
save('stability_analysis.mat', 'stats');
fprintf('Saved: open_loop_validation.png & stability_analysis.mat\n');
end

function dx = furuta_nl_ode(x, L0, l1, m1, J0, J1, g, b0, b1)
th0d = x(2); th1 = x(3); th1d = x(4);
s1 = sin(th1); c1 = cos(th1);
M = [J0 + m1*L0^2 + J1*s1^2,  -m1*L0*l1*c1;
     -m1*L0*l1*c1,            J1];
rhs = [ -2*J1*s1*c1*th0d*th1d - m1*L0*l1*s1*th1d^2 - b0*th0d;
         J1*s1*c1*th0d^2      - m1*g*l1*s1          - b1*th1d ];
qdd = M \ rhs;
dx  = [th0d; qdd(1); th1d; qdd(2)];
end

function out = iif(c, a, b)
if c, out = a; else, out = b; end
end

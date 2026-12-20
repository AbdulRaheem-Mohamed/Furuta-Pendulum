%% pendulum_params.m
% Parameters for the Furuta pendulum controller (Simscape simulation AND
% Arduino Mega 2560 hardware model).
%
% Body, damping, and LQR weighting parameters follow the project PDF:
%   L0 = 0.05 m, l1 = 0.06 m, m1 = 0.01 kg, J0 = 1.4e-5 kg*m^2,
%   J1 = 3.6e-5 kg*m^2, b0 = 2.12e-4 N*m*s/rad, b1 = 4.464e-8 N*m*s/rad.
%
% Angles:  theta0 = arm angle, theta1 = pendulum angle (0 = hanging, pi = upright)
%          alpha  = mod(theta1, 2*pi) - pi   (0 = upright)
% State:   x = [theta0 - theta0_ref; theta0_dot; alpha; theta1_dot]
% Output:  u = arm torque [N*m]
%
% Everything is prefixed (body_, ctl_, pp_, pid_, lqr_, sw_) so nothing
% clashes with smiData.

ctl_Ts   = 0.005;      % controller sample time [s] (200 Hz: fast for 2 Hz pendulum, zero Mega 2560 CPU starvation)
ctl_umax = 0.05;       % torque limit while balancing [N*m]

%% Physical Body Parameters (from Project PDF Section 5 & Section 6)
body_L0 = 0.05;        % rotary arm length (motor axis to pivot) [m]
body_l1 = 0.06;        % pendulum pivot to center of mass [m]
body_m1 = 0.01;        % pendulum concentrated mass (10 g) [kg]
body_m0 = 5.6e-3;      % equivalent arm concentrated mass (5.6 g) [kg]
body_J0 = 1.4e-5;      % rotary arm inertia (m0*L0^2) [kg*m^2]
body_J1 = 3.6e-5;      % pendulum inertia (m1*l1^2) [kg*m^2]
body_g  = 9.81;        % gravity [m/s^2]
body_b0 = 2.12e-4;     % motor joint viscous damping [N*m*s/rad]
body_b1 = 4.464e-8;    % pendulum joint viscous damping [N*m*s/rad]
J_m = 1.4532e-3;
b_eq = body_b0 + body_b1;
J_eq = body_J0 + J_m +body_m1 * body_L0^2;



%% Analytical Linearized State-Space Around Upright (alpha = 0) from PDF Body Parameters
% M*q_dd + D*q_d + G*q = [1; 0]*u,  q = [theta0; alpha]
body_M    = [body_J0 + body_m1*body_L0^2,  body_m1*body_L0*body_l1;
             body_m1*body_L0*body_l1,      body_J1];
body_Minv = inv(body_M);
body_Gmat = [0, 0; 0, -body_m1*body_g*body_l1];
body_Dmat = diag([body_b0, body_b1]);
body_Kst  = -body_Minv * body_Gmat;
body_Dst  = -body_Minv * body_Dmat;
body_Bu   =  body_Minv * [1; 0];

lqr_A = [0, 1, 0, 0;
         body_Kst(1,1), body_Dst(1,1), body_Kst(1,2), body_Dst(1,2);
         0, 0, 0, 1;
         body_Kst(2,1), body_Dst(2,1), body_Kst(2,2), body_Dst(2,2)];
lqr_B = [0; body_Bu(1); 0; body_Bu(2)];

%% LQR Controller (Q, R from matlab_lqr_workspace.mat; discretized at ctl_Ts = 500 Hz)
% Note: Continuous lqr(A, B, Q, R) yields K ~ [-3.16, -2.80, -84.7, -7.33] with
% a -1.78e5 rad/s pole, which is unstable when sampled at 500 Hz. Using dlqr at
% ctl_Ts with the same Q and R gives the 500 Hz optimal gain for simulation & hardware.
lqr_Q = diag([10, 5, 100, 10]);
lqr_R = 1;
lqr_sysd = c2d(ss(lqr_A, lqr_B, eye(4), zeros(4,1)), ctl_Ts);
lqr_K_cont = lqr(lqr_A, lqr_B, lqr_Q, lqr_R);       % reference continuous-time LQR gain
lqr_K      = dlqr(lqr_sysd.A, lqr_sysd.B, lqr_Q, lqr_R);  % 500 Hz discrete LQR gain: u = -lqr_K*x

%% Pole placement (design from PP_controller_var.m / Simscape linearized model)
pp_A = [0,  1.0000,    0,        0;
        0, -10.6783, -263.6696,  0.0019;
        0,  0,         0,        1.0000;
        0,  9.2380,  390.0538,  -0.0029];
pp_B = 1e4 * [0; 5.0370; 0; -4.3575];
pp_K = place(pp_A, pp_B, [-7+7j, -7-7j, -25, -30]);   % u = -pp_K*x

%% Cascaded PID (two loops)
% Outer loop (arm position, PD):     alpha_ref = pid_kp_out*theta0_e + pid_kd_out*theta0_dot
% Inner loop (pendulum angle, PID):  e = alpha - alpha_ref
%                                    u = pid_kp_in*e + pid_ki_in*int(e) + pid_kd_in*theta1_dot
pid_kp_in   =  -pp_K(3);              %  0.0565   [N*m/rad]
pid_kd_in   =  -pp_K(4);              %  0.00384  [N*m*s/rad]
pid_ki_in   =  0.05;                  %           [N*m/(rad*s)]
pid_kp_out  = -pp_K(1) / pp_K(3);     % -0.1595   [rad/rad]
pid_kd_out  = -pp_K(2) / pp_K(3);     % -0.0382   [rad*s/rad]
pid_aref_max = 0.15;                  % limit on the pendulum set-point from the outer loop [rad]
pid_I_max    = 0.5;                   % integrator clamp [rad*s]

%% Energy-based swing-up (using PDF body parameters)
% E = 1/2*sw_J*theta1_dot^2 + sw_G*(1 - cos(theta1)),  E_ref = 2*sw_G (upright, at rest)
sw_G    = body_m1 * body_g * body_l1; % m1*g*l1 = 0.005886 [N*m]
sw_J    = body_J1;                    % 3.6e-5 [kg*m^2]
sw_umax    = 0.02;     % swing-up torque limit [N*m]
sw_kE      = 10;       % energy gain (full torque at 10 % energy error)
sw_dir     = 1;        % energy pump sign (verified in hybridAssembly.slx: captures in 0.215 s)
sw_kc      = 5e-3;     % arm centring [N*m/rad]
sw_kcd     = 1e-3;     % arm damping during swing-up [N*m*s/rad]
sw_th0_max = 1.6;      % right/left arm angle limit during swing-up [rad] (~+-92 deg)

%% Mode switching (all in radians)
cap_theta = 0.45;      % Swing -> Balance when |alpha| < cap_theta  ...   [rad] (~26 deg)
cap_vel   = 14.0;      % ... and |theta1_dot| < cap_vel                   [rad/s]
rel_theta = 0.70;      % Balance -> Swing when |alpha| > rel_theta ...    [rad] (~40 deg)
rel_vel   = 20.0;      % ... or |theta1_dot| > rel_vel                    [rad/s]
rec_vel   = 60.0;      % Swing -> Recovery only on extreme runaway [rad/s]
rec_exit_vel   = 6.0;          % Recovery -> Swing when |theta1_dot| <= this ...
rec_exit_angle = 110*pi/180;   % ... and the pendulum is near hanging (|alpha| >= this)
sw_timeout     = 120;          % Keep swinging left/right without timing out early [s]

fprintf('pendulum_params: lqr_K = [%s] (dlqr @ %d Hz)\n', num2str(lqr_K, '%.5f '), round(1/ctl_Ts));
fprintf('                 pp_K  = [%s]\n', num2str(pp_K, '%.5f '));
fprintf('                 PID   in: kp %.4f ki %.4f kd %.5f | out: kp %.4f kd %.4f\n', ...
        pid_kp_in, pid_ki_in, pid_kd_in, pid_kp_out, pid_kd_out);

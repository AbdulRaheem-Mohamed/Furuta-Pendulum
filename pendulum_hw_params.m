%% pendulum_hw_params.m
% Hardware configuration, pin mapping, encoder scaling, velocity filter, and
% H-bridge (L298N / TB6612FNG) calibration parameters for the Furuta pendulum
% running on Arduino Mega 2560 via MATLAB & Simulink Arduino Hardware Packages.
%
% Motor & encoder specifications follow Project PDF Section 6:
%   12 V DC gearmotor, Kg = 34, 250 RPM no-load, 140 RPM rated,
%   Rated Torque = 0.422 N*m, Peak Torque = 0.736 N*m,
%   Encoder Resolution = 374 PPR (output shaft, 1496 CPR in 4x quadrature),
%   Rm = 4.4 Ohm, Kt = 0.0165 N*m/A, Ke = 0.0165 V*s/rad.
%
% Wiring (Arduino Mega 2560):
%   Motor Encoder (Arm theta0)     : Channel A -> D2,  Channel B -> D3
%   Pendulum Encoder (600 PPR)     : Channel A -> D18, Channel B -> D19
%   H-Bridge (L298N / TB6612FNG)   : ENA/PWMA  -> D9,  IN1 -> D7, IN2 -> D8
%                                    (Tie STBY high to 5V if using TB6612FNG)
%
% All variables are prefixed (hw_) so nothing clashes with smiData or pendulum_params.

pendulum_params;   % loads body_*, ctl_Ts (0.002 s), ctl_umax, lqr_K, pp_K, pid_*, sw_*, etc.

%% Connection
hw_com_port = 'COM10';
hw_board    = 'Mega2560';

%% Mega 2560 Pin Assignments
hw_enc_arm_A  = 2;     % External interrupt INT4
hw_enc_arm_B  = 3;     % External interrupt INT5
hw_enc_pend_A = 18;    % External interrupt INT3
hw_enc_pend_B = 19;    % External interrupt INT2

hw_pwm_pin = 9;        % L298N ENA / TB6612FNG PWMA (Timer2 PWM)
hw_in1_pin = 7;        % L298N IN1 / TB6612FNG AIN1
hw_in2_pin = 8;        % L298N IN2 / TB6612FNG AIN2

%% Motor Electrical/Mechanical Specs (from Project PDF Section 6)
hw_V_supply = 12.0;    % [V]
hw_Kg       = 34;      % Gear ratio
hw_Rm       = 4.4;     % Armature resistance [Ohm]
hw_Kt       = 0.0165;  % Motor torque constant [N*m/A]
hw_Ke       = 0.0165;  % Back-EMF constant [V*s/rad]
hw_T_rated  = 0.422;   % Rated output torque [N*m]
hw_T_peak   = 0.736;   % Peak output torque [N*m]

%% Encoder Resolutions (Simulink Encoder & MATLAB rotaryEncoder both use 4x quadrature)
% 250 RPM DC motor (PDF Section 6): 374 PPR (11 PPR * 34:1) -> 1496 CPR in 4x quadrature
hw_arm_ppr_out = 374;                  % Output shaft PPR from PDF Section 6
hw_arm_cpr     = 4 * hw_arm_ppr_out;   % 1496 counts/rev
hw_arm_rad_per_cnt = 2*pi / hw_arm_cpr;

% Pendulum incremental encoder: 600 PPR * 4x quadrature = 2400 CPR
hw_pend_ppr = 600;
hw_pend_cpr = 4 * hw_pend_ppr;         % 2400 counts/rev
hw_pend_rad_per_cnt = 2*pi / hw_pend_cpr;

%% Sign Conventions (verify with test_hardware_matlab.m)
% Positive torque u > 0 must drive theta0 in the positive direction, and
% positive theta0 rotation must match the pendulum kinematics sign.
hw_arm_dir_sign   = 1;   % Verified by live_encoder_and_swing_check: IN1=1,IN2=0 -> +816 raw Arm counts
hw_pend_dir_sign  = 1;   % Confirmed on hardware: +1 swings cleanly (-1 only jitters)
hw_motor_dir_sign = 1;   % Forward = IN1=1, IN2=0
sw_dir            = 1;   % Matches hybridAssembly.slx (verified 0.215 s capture)

%% Discrete Filtered Derivative for Angular Velocities (200 Hz, ctl_Ts = 0.005 s)
% G_d(z) = (a/Ts)*(1 - z^-1) / (1 - (1-a)*z^-1), backward-Euler of s/(tau*s + 1)
hw_vel_fc = 25;                                              % Low-pass cutoff [Hz] (low phase lag now that hwq_encoder + 4.7k pull-ups are noise-free)
hw_vel_a  = (2*pi*hw_vel_fc*ctl_Ts) / (1 + 2*pi*hw_vel_fc*ctl_Ts);
hw_vel_num = [hw_vel_a/ctl_Ts, -hw_vel_a/ctl_Ts];
hw_vel_den = [1, -(1 - hw_vel_a)];

%% H-Bridge Torque-to-PWM Mapping (L298N / TB6612FNG)
% Adjust hw_T_max and hw_pwm_deadzone after running test_hardware_matlab.m:
%   When |u| > hw_u_deadband:
%     pwm = hw_pwm_deadzone + (255 - hw_pwm_deadzone) * min(|u| / hw_T_max, 1)
%   When |u| <= hw_u_deadband:
%     pwm = 0, IN1 = 0, IN2 = 0 (coast)
hw_T_max        = 0.045;       % Torque at 100% PWM [N*m] (~22% crisper upright hold across LQR/PP/PID)
hw_pwm_deadzone = 32;          % Right near breakaway (~35) for instant micro-corrections without buzz
hw_u_deadband   = 0.0012;      % Shrinks upright blind zone from +-2.5 deg down to +-0.8 deg

%% Hardware Swing-Up, PID & Capture Overrides (keeps LQR & PP untouched)
% Measured pendulum gravity term (18.609 g, l1 = 0.06 m); conservative sw_J avoids early E > E_ref braking
sw_G       = 0.018609 * 9.81 * 0.06;   % 0.010953 [N*m]
sw_J       = 3.6e-5;           % Prevents kinetic term from braking pendulum right before 180 deg
sw_umax    = 0.045;            % Full 255/255 (100% PWM) swing-up kick at hw_T_max=0.045
sw_kE      = 6.0;              % Strong pump up to ~83% energy, then tapers smoothly near upright
sw_kc      = 2.0e-3;           % Light arm centering (lets arm sweep freely +-60..80 deg)
sw_kcd     = 5.0e-4;           % Light arm damping during swing-up
cap_theta  = 0.55;             % Swing -> Balance when |alpha| < 0.55 rad (~31.5 deg)
cap_vel    = 18.0;             % Allow catching on the first big swing [rad/s]
rel_theta  = 0.80;             % Balance -> Swing when |alpha| > 0.80 rad (~46 deg)
rec_vel    = 80.0;             % Prevent accidental Recovery during hand-lift
sw_timeout = 600;              % 10 min before Recovery timeout during bench tuning

% Hardware-tuned Discrete Pole Placement (200 Hz via place on lqr_sysd; smooth, zero-shake arm pole)
pp_poles_hw  = [0.15, 0.9930, 0.956+0.018j, 0.956-0.018j];
pp_K         = place(lqr_sysd.A, lqr_sysd.B, pp_poles_hw);  % [-0.00191 -0.00195 -0.06662 -0.00525]

% Hardware-tuned Cascaded PID (matched to your working LQR gains + gentle integral trim)
pid_kp_in    = 0.080;          % Inner pendulum P gain (matches LQR 0.0799)
pid_kd_in    = 0.0064;         % Inner pendulum D gain (matches LQR 0.00637)
pid_ki_in    = 0.002;          % Gentle I trim (removes steady lean without fan windup)
pid_I_max    = 0.08;           % Tight integrator clamp [rad*s]
pid_kp_out   = -0.032;         % Outer arm P gain (0.080*0.032 = 0.00256, matches LQR 0.00253)
pid_kd_out   = -0.031;         % Outer arm D gain (0.080*0.031 = 0.00248, matches LQR 0.00246)
pid_aref_max = 0.30;           % Wide tilt-command limit [rad] before clamping

fprintf('pendulum_hw_params: %s on %s | Arm CPR=%d | Pend CPR=%d | T_max=%.3f N*m\n', ...
        hw_board, hw_com_port, hw_arm_cpr, hw_pend_cpr, hw_T_max);
fprintf('                    HW pp_K = [%s] | HW PID in: kp %.3f ki %.3f kd %.4f\n', ...
        num2str(pp_K, '%.5f '), pid_kp_in, pid_ki_in, pid_kd_in);

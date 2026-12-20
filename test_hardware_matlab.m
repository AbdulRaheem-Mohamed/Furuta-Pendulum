function test_hardware_matlab(runMotorTest)
%TEST_HARDWARE_MATLAB  Hardware bring-up and calibration using MATLAB Support
% Package for Arduino Hardware (Mega 2560 + Dual Encoders + L298N/TB6612FNG).
%
%   test_hardware_matlab          % Encoder live readout only (safe, motor off)
%   test_hardware_matlab(true)    % Also runs gentle forward/reverse PWM test
%
% Note: The 500 Hz (ctl_Ts = 0.002 s) balancing controller runs natively on
% the Mega 2560 via the Simulink model furuta_mega2560.slx. Use this script
% first to verify wiring, encoder CPR/signs, motor polarity, and PWM deadzone.

if nargin < 1, runMotorTest = false; end

pendulum_hw_params;

pinArmA  = sprintf('D%d', hw_enc_arm_A);
pinArmB  = sprintf('D%d', hw_enc_arm_B);
pinPendA = sprintf('D%d', hw_enc_pend_A);
pinPendB = sprintf('D%d', hw_enc_pend_B);
pinPWM   = sprintf('D%d', hw_pwm_pin);
pinIN1   = sprintf('D%d', hw_in1_pin);
pinIN2   = sprintf('D%d', hw_in2_pin);

fprintf('Connecting to %s on %s (MATLAB Support Package)...\n', hw_board, hw_com_port);
a = arduino(hw_com_port, hw_board, 'Libraries', 'rotaryEncoder');

% Ensure motor is always stopped on exit or error
cleanupObj = onCleanup(@() safeStop(a, pinPWM, pinIN1, pinIN2));
safeStop(a, pinPWM, pinIN1, pinIN2);

encArm  = rotaryEncoder(a, pinArmA,  pinArmB,  hw_arm_ppr_out);
encPend = rotaryEncoder(a, pinPendA, pinPendB, hw_pend_ppr);
resetCount(encArm);
resetCount(encPend);

%% 1. Encoder test (manual rotation for 8 seconds)
fprintf('\n--- Encoder Check (8 seconds) ---\n');
fprintf('Rotate the arm and pendulum gently by hand to verify counts & direction.\n');
fprintf('Expected 1 full rev: Arm = %d counts, Pendulum = %d counts\n', hw_arm_cpr, hw_pend_cpr);

t0 = tic;
while toc(t0) < 8.0
    cArm  = hw_arm_dir_sign  * readCount(encArm);
    cPend = hw_pend_dir_sign * readCount(encPend);
    th0_deg = cArm  * (360 / hw_arm_cpr);
    th1_deg = cPend * (360 / hw_pend_cpr);
    fprintf('t=%4.1fs | Arm: %7d cnt (%7.2f deg) | Pend: %7d cnt (%7.2f deg)\n', ...
            toc(t0), cArm, th0_deg, cPend, th1_deg);
    pause(0.25);
end

if ~runMotorTest
    fprintf('\nEncoder check complete. Run test_hardware_matlab(true) to test H-bridge & motor.\n');
    return;
end

%% 2. Gentle H-bridge & motor polarity / deadzone test
fprintf('\n--- H-Bridge Motor & Deadzone Test ---\n');
fprintf('WARNING: Motor will spin briefly in + and - directions! Keep clear of pendulum.\n');
pause(1.5);

% Forward polarity (IN1 = 1, IN2 = 0)
resetCount(encArm);
writeDigitalPin(a, pinIN1, 1);
writeDigitalPin(a, pinIN2, 0);

deadzoneDuty = NaN;
for pwm8 = 20:15:140
    duty = pwm8 / 255;
    writePWMDutyCycle(a, pinPWM, duty);
    pause(0.18);
    cnt = hw_arm_dir_sign * readCount(encArm);
    fprintf('  Forward PWM=%3d/255 (duty=%.2f) -> arm count=%d\n', pwm8, duty, cnt);
    if isnan(deadzoneDuty) && abs(cnt) >= 5
        deadzoneDuty = pwm8;
    end
end
safeStop(a, pinPWM, pinIN1, pinIN2);
cntFwd = hw_arm_dir_sign * readCount(encArm);
pause(0.5);

% Reverse polarity (IN1 = 0, IN2 = 1)
resetCount(encArm);
writeDigitalPin(a, pinIN1, 0);
writeDigitalPin(a, pinIN2, 1);
writePWMDutyCycle(a, pinPWM, 110/255);
pause(0.35);
cntRev = hw_arm_dir_sign * readCount(encArm);
safeStop(a, pinPWM, pinIN1, pinIN2);

fprintf('\nResults:\n');
fprintf('  Forward test net arm count : %d\n', cntFwd);
fprintf('  Reverse test net arm count : %d\n', cntRev);
if ~isnan(deadzoneDuty)
    fprintf('  Estimated PWM deadzone     : ~%d / 255 (current hw_pwm_deadzone = %d)\n', ...
            deadzoneDuty, hw_pwm_deadzone);
end
if cntFwd < 0
    fprintf('  NOTE: Forward command (IN1=1,IN2=0) gave negative counts -> set hw_motor_dir_sign = -1 (or swap motor wires).\n');
elseif cntFwd > 0
    fprintf('  Polarity OK: Forward command (IN1=1,IN2=0) matches positive arm counts.\n');
else
    fprintf('  WARNING: Motor did not move. Check 12V power supply, ENA jumper, IN1/IN2, and common GND.\n');
end
end

function safeStop(a, pinPWM, pinIN1, pinIN2)
try
    writePWMDutyCycle(a, pinPWM, 0);
    writeDigitalPin(a, pinIN1, 0);
    writeDigitalPin(a, pinIN2, 0);
catch
end
end

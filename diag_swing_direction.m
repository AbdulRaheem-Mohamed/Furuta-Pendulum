function diag_swing_direction()
%DIAG_SWING_DIRECTION  Gives one short (0.15 s) pulse on the Mega 2560 and
% reads both encoders to verify wiring, swing amplitude, and exact sign
% conventions (hw_arm_dir_sign, hw_pend_dir_sign, sw_dir).
%
% Hold the pendulum still hanging straight down before running.

pendulum_hw_params;

pinArmA  = sprintf('D%d', hw_enc_arm_A);
pinArmB  = sprintf('D%d', hw_enc_arm_B);
pinPendA = sprintf('D%d', hw_enc_pend_A);
pinPendB = sprintf('D%d', hw_enc_pend_B);
pinPWM   = sprintf('D%d', hw_pwm_pin);
pinIN1   = sprintf('D%d', hw_in1_pin);
pinIN2   = sprintf('D%d', hw_in2_pin);

a = arduino(hw_com_port, hw_board, 'Libraries', 'rotaryEncoder');
cleanupObj = onCleanup(@() safeStop(a, pinPWM, pinIN1, pinIN2));
safeStop(a, pinPWM, pinIN1, pinIN2);

encArm  = rotaryEncoder(a, pinArmA,  pinArmB,  hw_arm_ppr_out);
encPend = rotaryEncoder(a, pinPendA, pinPendB, hw_pend_ppr);
resetCount(encArm);
resetCount(encPend);

fprintf('Hold pendulum still hanging down... kicking in 1.5 s\n');
pause(1.5);
resetCount(encArm);
resetCount(encPend);

% Single short + pulse (IN1=1, IN2=0, PWM=160/255 for 0.15 s)
writeDigitalPin(a, pinIN1, 1);
writeDigitalPin(a, pinIN2, 0);
writePWMDutyCycle(a, pinPWM, 160/255);
pause(0.15);
safeStop(a, pinPWM, pinIN1, pinIN2);

cArm  = hw_arm_dir_sign  * readCount(encArm);
cPend = hw_pend_dir_sign * readCount(encPend);
pause(0.15);
cPend2 = hw_pend_dir_sign * readCount(encPend);

fprintf('\n--- Single Pulse Diagnostic ---\n');
fprintf('Arm  after 0.15s pulse : %6d cnt (%6.2f deg)\n', cArm,  cArm  * 360/hw_arm_cpr);
fprintf('Pend at t=0.15s        : %6d cnt (%6.2f deg)\n', cPend, cPend * 360/hw_pend_cpr);
fprintf('Pend at t=0.30s        : %6d cnt (%6.2f deg)\n', cPend2, cPend2 * 360/hw_pend_cpr);

if abs(cPend) < 5 && abs(cPend2) < 5
    fprintf('WARNING: Pendulum count barely moved! Check D18/D19 wiring & encoder power.\n');
elseif cPend * cArm < 0
    fprintf('SIGN MISMATCH DETECTED: +Arm pulse produced NEGATIVE Pend count.\n');
    fprintf('-> Set hw_pend_dir_sign = %d in pendulum_hw_params.m!\n', -hw_pend_dir_sign);
else
    fprintf('Sign check: +Arm pulse produced POSITIVE Pend count (matches swing_law s=+1).\n');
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

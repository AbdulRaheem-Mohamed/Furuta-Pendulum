function live_encoder_and_swing_check()
%LIVE_ENCODER_AND_SWING_CHECK  Connects to Mega 2560 on COM10 via MATLAB
% Arduino Support Package to verify:
%   1) Pendulum & Arm encoder noise with motor OFF (2 s)
%   2) Pendulum & Arm encoder response & EMI immunity during gentle right/left pulses

pendulum_hw_params;
fprintf('Connecting to %s on %s...\n', hw_board, hw_com_port);
a = arduino(hw_com_port, hw_board, 'Libraries', 'RotaryEncoder');
cObj = onCleanup(@() stopMotor(a, hw_pwm_pin, hw_in1_pin, hw_in2_pin));

encArm  = rotaryEncoder(a, sprintf('D%d', hw_enc_arm_A),  sprintf('D%d', hw_enc_arm_B));
encPend = rotaryEncoder(a, sprintf('D%d', hw_enc_pend_A), sprintf('D%d', hw_enc_pend_B));
resetCount(encArm);
resetCount(encPend);
stopMotor(a, hw_pwm_pin, hw_in1_pin, hw_in2_pin);

fprintf('\n--- 1. Motor OFF Noise Check (2.0 s) ---\n');
t0 = tic;
while toc(t0) < 2.0
    ac = readCount(encArm);
    pc = readCount(encPend);
    fprintf('OFF   t=%4.2fs | ArmCnt=%6d (%6.1f deg) | PendCnt=%7d (%6.1f deg)\n', ...
        toc(t0), ac, ac*360/hw_arm_cpr, pc, pc*360/hw_pend_cpr);
    pause(0.35);
end

fprintf('\n--- 2. Gentle Right/Left Pulse & EMI Check (PWM=130/255) ---\n');
duty = 130 / 255;
dirs = [1, -1, 1, -1];
t1 = tic;
for k = 1:numel(dirs)
    d = dirs(k);
    if d > 0
        writeDigitalPin(a, sprintf('D%d', hw_in1_pin), 1);
        writeDigitalPin(a, sprintf('D%d', hw_in2_pin), 0);
        lbl = 'RIGHT';
    else
        writeDigitalPin(a, sprintf('D%d', hw_in1_pin), 0);
        writeDigitalPin(a, sprintf('D%d', hw_in2_pin), 1);
        lbl = 'LEFT ';
    end
    writePWMDutyCycle(a, sprintf('D%d', hw_pwm_pin), duty);
    tStep = tic;
    while toc(tStep) < 0.22
        ac = readCount(encArm);
        pc = readCount(encPend);
        fprintf('%s t=%4.2fs | ArmCnt=%6d (%6.1f deg) | PendCnt=%7d (%6.1f deg)\n', ...
            lbl, toc(t1), ac, ac*360/hw_arm_cpr, pc, pc*360/hw_pend_cpr);
        pause(0.06);
    end
end
stopMotor(a, hw_pwm_pin, hw_in1_pin, hw_in2_pin);

fprintf('\n--- 3. Post-Pulse Settle Check (1.0 s, Motor OFF) ---\n');
t2 = tic;
while toc(t2) < 1.0
    ac = readCount(encArm);
    pc = readCount(encPend);
    fprintf('COAST t=%4.2fs | ArmCnt=%6d (%6.1f deg) | PendCnt=%7d (%6.1f deg)\n', ...
        toc(t2), ac, ac*360/hw_arm_cpr, pc, pc*360/hw_pend_cpr);
    pause(0.25);
end
fprintf('Done.\n');
end

function stopMotor(a, pwmPin, in1Pin, in2Pin)
try
    writePWMDutyCycle(a, sprintf('D%d', pwmPin), 0);
    writeDigitalPin(a, sprintf('D%d', in1Pin), 0);
    writeDigitalPin(a, sprintf('D%d', in2Pin), 0);
catch
end
end

function build_furuta_arduino_model(doBuild)
%BUILD_FURUTA_ARDUINO_MODEL  Generates the Simulink hardware model
% furuta_mega2560.slx targeting Arduino Mega 2560 via the Simulink Support
% Package for Arduino Hardware, with LQR (default), PP, and PID controllers
% and PDF physical/motor parameters.
%
%   build_furuta_arduino_model          % Builds and saves furuta_mega2560.slx, checks diagram update
%   build_furuta_arduino_model(true)    % Also runs C code generation (slbuild) to verify compilation
%
% Wiring (configured in pendulum_hw_params.m):
%   Arm Motor Encoder : D2 (A), D3 (B)   -> 1496 CPR (374 PPR * 4x)
%   Pendulum Encoder  : D18 (A), D19 (B) -> 2400 CPR (600 PPR * 4x)
%   L298N / TB6612FNG : D9 (ENA/PWMA), D7 (IN1/AIN1), D8 (IN2/AIN2)

if nargin < 1, doBuild = false; end

evalin('base', 'pendulum_hw_params;');
hw_enc_arm_A  = evalin('base', 'hw_enc_arm_A');
hw_enc_arm_B  = evalin('base', 'hw_enc_arm_B');
hw_enc_pend_A = evalin('base', 'hw_enc_pend_A');
hw_enc_pend_B = evalin('base', 'hw_enc_pend_B');
hw_pwm_pin    = evalin('base', 'hw_pwm_pin');
hw_in1_pin    = evalin('base', 'hw_in1_pin');
hw_in2_pin    = evalin('base', 'hw_in2_pin');

mdl = 'furuta_mega2560';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file') == 4, delete([mdl '.slx']); end

load_system('arduinolib');
load_system('arduinosensorlib');

new_system(mdl);
load_system(mdl);

%% Target & Solver Configuration (Arduino Mega 2560 @ 500 Hz)
set_param(mdl, ...
    'SystemTargetFile', 'ert.tlc', ...
    'HardwareBoard',    'Arduino Mega 2560', ...
    'SolverType',       'Fixed-step', ...
    'Solver',           'FixedStepDiscrete', ...
    'FixedStep',        'ctl_Ts', ...
    'StopTime',         'inf', ...
    'PreLoadFcn',       'pendulum_hw_params;');

% Use 115200 baud for External Mode (XCP over Serial) for reliable Mega 2560 comms
cs = getActiveConfigSet(mdl);
codertarget.data.setParameterValue(cs, 'HostBoardConnection.ExternalMode_baud', '115200');
codertarget.data.setParameterValue(cs, 'ExtMode.COMPortBaud', '115200');

% Enable internal pull-ups on all encoder pins (required for 600 PPR NPN open-collector
% optical encoder because Simulink MW_ArduinoEncoder uses pinMode(pin, INPUT) without pull-up).
initPullups = sprintf([ ...
    '#if !(defined(MATLAB_MEX_FILE) || defined(RSIM_PARAMETER_LOADING) || defined(RSIM_WITH_SL_SOLVER))\n' ...
    'pinMode(%d, INPUT_PULLUP);\n' ...
    'pinMode(%d, INPUT_PULLUP);\n' ...
    'pinMode(%d, INPUT_PULLUP);\n' ...
    'pinMode(%d, INPUT_PULLUP);\n' ...
    '#endif\n'], hw_enc_arm_A, hw_enc_arm_B, hw_enc_pend_A, hw_enc_pend_B);
set_param(mdl, 'CustomHeaderCode', ...
    sprintf('#if !(defined(MATLAB_MEX_FILE) || defined(RSIM_PARAMETER_LOADING) || defined(RSIM_WITH_SL_SOLVER))\n#include "Arduino.h"\n#endif\n'));
set_param(mdl, 'CustomInitializer', initPullups);

%% 1. Quadrature Encoders (Arduino Mega 2560 Hardware Interrupts)
add_block('arduinosensorlib/Encoder', [mdl '/Arm_Encoder'], ...
    'Position',   [40 80 160 140], ...
    'InputA',     num2str(hw_enc_arm_A), ...
    'InputB',     num2str(hw_enc_arm_B), ...
    'Mode',       'No reset', ...
    'SampleTime', 'ctl_Ts');

% Fast direct-port AVR quadrature ISR for 600 PPR Pendulum Encoder (Mega 2560)
add_block('simulink/Sources/Constant', [mdl '/Pend_Tick'], ...
    'Position', [10 235 40 255], 'Value', '0', 'SampleTime', 'ctl_Ts');
penc = [mdl '/Pendulum_Encoder_Fast'];
add_block('simulink/User-Defined Functions/MATLAB Function', penc, ...
    'Position', [65 215 180 285]);
emP = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', penc);
emP.Script = strjoin({ ...
    'function [cnt, missed] = pend_encoder_fast(tick)'
    '%#codegen'
    '% Fast Mega 2560 quadrature ISR on D18/D19 (direct PIND register read)'
    'coder.cinclude(''hwq_encoder.h'');'
    'persistent started'
    'if isempty(started)'
    '    started = false;'
    'end'
    'cnt    = int32(0);'
    'missed = int32(0);'
    'if coder.target(''Rtw'')'
    '    coder.updateBuildInfo(''addSourceFiles'', ''hwq_encoder.cpp'', ''$(START_DIR)'');'
    '    coder.updateBuildInfo(''addIncludePaths'', ''$(START_DIR)'');'
    '    if ~started'
    '        started = true;'
    sprintf('        coder.ceval(''hwq_init'', int32(1), int32(%d), int32(%d));', hw_enc_pend_A, hw_enc_pend_B)
    '    end'
    '    cnt    = coder.ceval(''hwq_read'',   int32(1));'
    '    missed = coder.ceval(''hwq_missed'', int32(1));'
    'end'
    'cnt = cnt + int32(0 * tick);'}, newline);
add_line(mdl, 'Pend_Tick/1', 'Pendulum_Encoder_Fast/1', 'autorouting', 'smart');

%% 2. Counts -> Radians & Filtered Angular Velocities
add_block('simulink/Signal Attributes/Data Type Conversion', [mdl '/Arm_ToDouble'], ...
    'Position', [210 95 270 125], 'OutDataTypeStr', 'double');
add_block('simulink/Math Operations/Gain', [mdl '/Arm_RadGain'], ...
    'Position', [310 95 385 125], 'Gain', 'hw_arm_dir_sign * hw_arm_rad_per_cnt');
add_block('simulink/Discrete/Discrete Transfer Fcn', [mdl '/Arm_Vel_Filter'], ...
    'Position', [440 135 540 175], 'Numerator', 'hw_vel_num', ...
    'Denominator', 'hw_vel_den', 'SampleTime', 'ctl_Ts');

add_block('simulink/Signal Attributes/Data Type Conversion', [mdl '/Pend_ToDouble'], ...
    'Position', [210 235 270 265], 'OutDataTypeStr', 'double');
add_block('simulink/Math Operations/Gain', [mdl '/Pend_RadGain'], ...
    'Position', [310 235 385 265], 'Gain', 'hw_pend_dir_sign * hw_pend_rad_per_cnt');
add_block('simulink/Discrete/Discrete Transfer Fcn', [mdl '/Pend_Vel_Filter'], ...
    'Position', [440 275 540 315], 'Numerator', 'hw_vel_num', ...
    'Denominator', 'hw_vel_den', 'SampleTime', 'ctl_Ts');

add_line(mdl, 'Arm_Encoder/1',  'Arm_ToDouble/1',   'autorouting', 'smart');
add_line(mdl, 'Arm_ToDouble/1', 'Arm_RadGain/1',    'autorouting', 'smart');
add_line(mdl, 'Arm_RadGain/1',  'Arm_Vel_Filter/1', 'autorouting', 'smart');

add_line(mdl, 'Pendulum_Encoder_Fast/1', 'Pend_ToDouble/1',   'autorouting', 'smart');
add_line(mdl, 'Pend_ToDouble/1',         'Pend_RadGain/1',    'autorouting', 'smart');
add_line(mdl, 'Pend_RadGain/1',          'Pend_Vel_Filter/1', 'autorouting', 'smart');

%% 3. Safety Enable Switch (defaults to Stop_0 = false!) & Controller Switches (defaults to LQR_2 = 2!)
add_block('simulink/Sources/Constant', [mdl '/Stop_0'], ...
    'Position', [310 350 355 370], 'Value', 'false', 'OutDataTypeStr', 'boolean');
add_block('simulink/Sources/Constant', [mdl '/Run_1'], ...
    'Position', [310 390 355 410], 'Value', 'true', 'OutDataTypeStr', 'boolean');
add_block('simulink/Signal Routing/Manual Switch', [mdl '/Enable_Switch'], ...
    'Position', [420 355 450 405]);
add_line(mdl, 'Stop_0/1', 'Enable_Switch/1', 'autorouting', 'smart');
add_line(mdl, 'Run_1/1',  'Enable_Switch/2', 'autorouting', 'smart');

add_block('simulink/Sources/Constant', [mdl '/PP_0'], ...
    'Position', [200 470 245 490], 'Value', '0');
add_block('simulink/Sources/Constant', [mdl '/PID_1'], ...
    'Position', [200 510 245 530], 'Value', '1');
add_block('simulink/Signal Routing/Manual Switch', [mdl '/Controller_Switch'], ...
    'Position', [300 475 330 525]);
add_line(mdl, 'PP_0/1',  'Controller_Switch/1', 'autorouting', 'smart');
add_line(mdl, 'PID_1/1', 'Controller_Switch/2', 'autorouting', 'smart');

add_block('simulink/Sources/Constant', [mdl '/LQR_2'], ...
    'Position', [300 430 345 450], 'Value', '2');
add_block('simulink/Signal Routing/Manual Switch', [mdl '/Use_LQR_Switch'], ...
    'Position', [420 440 450 490], 'sw', '0');  % Defaults to Controller_Switch -> PP_0 (ctrl_id = 2)
add_line(mdl, 'LQR_2/1',             'Use_LQR_Switch/1', 'autorouting', 'smart');
add_line(mdl, 'Controller_Switch/1', 'Use_LQR_Switch/2', 'autorouting', 'smart');

%% 3b. Standalone Direct-COM Command Receiver (active when deployed without Monitor & Tune)
srx = [mdl '/Serial_Cmd_Rx'];
add_block('simulink/User-Defined Functions/MATLAB Function', srx, ...
    'Position', [485 375 585 455]);
emRx = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', srx);
emRx.Script = strjoin({ ...
    'function [en_out, ctrl_out] = serial_cmd_rx(en_sw, ctrl_sw)'
    '%#codegen'
    'coder.cinclude(''hw_serial_link.h'');'
    'en_out   = en_sw;'
    'ctrl_out = ctrl_sw;'
    'if coder.target(''Rtw'')'
    '    coder.updateBuildInfo(''addSourceFiles'', ''hw_serial_link.cpp'', ''$(START_DIR)'');'
    '    coder.updateBuildInfo(''addIncludePaths'', ''$(START_DIR)'');'
    '    en_i   = int32(0);'
    '    ct_i   = int32(2);'
    '    act_i  = int32(0);'
    '    coder.ceval(''hwser_poll'', coder.wref(en_i), coder.wref(ct_i), coder.wref(act_i));'
    '    if act_i ~= 0'
    '        en_out   = (en_i ~= 0);'
    '        ctrl_out = double(ct_i);'
    '    end'
    'end'}, newline);

add_line(mdl, 'Enable_Switch/1',  'Serial_Cmd_Rx/1', 'autorouting', 'smart');
add_line(mdl, 'Use_LQR_Switch/1', 'Serial_Cmd_Rx/2', 'autorouting', 'smart');

%% 4. Stateflow Supervisor (LQR + PP + PID + Swing-Up + Recovery)
sup = [mdl '/Pendulum_Supervisor'];
add_block('sflib/Chart', sup, 'Position', [620 80 820 380]);
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', sup);
buildSupervisorChart(ch);

add_line(mdl, 'Arm_RadGain/1',     'Pendulum_Supervisor/1', 'autorouting', 'smart');
add_line(mdl, 'Pend_RadGain/1',    'Pendulum_Supervisor/2', 'autorouting', 'smart');
add_line(mdl, 'Arm_Vel_Filter/1',  'Pendulum_Supervisor/3', 'autorouting', 'smart');
add_line(mdl, 'Pend_Vel_Filter/1', 'Pendulum_Supervisor/4', 'autorouting', 'smart');
add_line(mdl, 'Serial_Cmd_Rx/1',   'Pendulum_Supervisor/5', 'autorouting', 'smart');
add_line(mdl, 'Serial_Cmd_Rx/2',   'Pendulum_Supervisor/6', 'autorouting', 'smart');

%% 5. Torque -> L298N / TB6612FNG PWM + IN1 + IN2
hbr = [mdl '/Torque_to_HBridge'];
add_block('simulink/User-Defined Functions/MATLAB Function', hbr, ...
    'Position', [890 85 1040 185]);
em = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', hbr);
em.Script = strjoin({ ...
    'function [pwm, in1, in2] = torque_to_hbridge(u, hw_T_max, hw_pwm_deadzone, hw_u_deadband, hw_motor_dir_sign)'
    'if abs(u) <= hw_u_deadband'
    '    pwm = uint8(0);'
    '    in1 = false;'
    '    in2 = false;'
    '    return;'
    'end'
    'frac = min(abs(u) / hw_T_max, 1.0);'
    'pwm_val = hw_pwm_deadzone + (255.0 - hw_pwm_deadzone) * frac;'
    'pwm = uint8(min(max(round(pwm_val), 0), 255));'
    'if u * hw_motor_dir_sign > 0'
    '    in1 = true;'
    '    in2 = false;'
    'else'
    '    in1 = false;'
    '    in2 = true;'
    'end'}, newline);

for pName = {'hw_T_max', 'hw_pwm_deadzone', 'hw_u_deadband', 'hw_motor_dir_sign'}
    d = find(em, '-isa', 'Stateflow.Data', 'Name', pName{1});
    if isempty(d)
        d = Stateflow.Data(em);
        d.Name = pName{1};
    end
    d.Scope = 'Parameter';
    d.DataType = 'double';
end

add_line(mdl, 'Pendulum_Supervisor/1', 'Torque_to_HBridge/1', 'autorouting', 'smart');

add_block('arduinolib/PWM', [mdl '/HBridge_PWM'], ...
    'Position',      [1120 75 1235 125], ...
    'pinNumber',     num2str(hw_pwm_pin), ...
    'frequencyType', 'Default');
add_block('arduinolib/Digital Output', [mdl '/HBridge_IN1'], ...
    'Position',  [1120 140 1235 190], ...
    'pinNumber', num2str(hw_in1_pin));
add_block('arduinolib/Digital Output', [mdl '/HBridge_IN2'], ...
    'Position',  [1120 205 1235 255], ...
    'pinNumber', num2str(hw_in2_pin));

add_line(mdl, 'Torque_to_HBridge/1', 'HBridge_PWM/1', 'autorouting', 'smart');
add_line(mdl, 'Torque_to_HBridge/2', 'HBridge_IN1/1', 'autorouting', 'smart');
add_line(mdl, 'Torque_to_HBridge/3', 'HBridge_IN2/1', 'autorouting', 'smart');

%% 6. Monitor & Tune Scopes / Displays (10 Hz telemetry so 200 Hz loop + fast ISR never drop pulses)
add_block('simulink/Signal Routing/Mux', [mdl '/Angle_Mux'], ...
    'Position', [890 420 895 460], 'Inputs', '2');
add_line(mdl, 'Arm_RadGain/1',         'Angle_Mux/1', 'autorouting', 'smart');
add_line(mdl, 'Pendulum_Supervisor/4', 'Angle_Mux/2', 'autorouting', 'smart');

rtPos = {[915 325 950 345], [915 360 950 380], [915 395 950 415], [915 465 950 485]};
rtNames = {'RT_Angles', 'RT_u', 'RT_State', 'RT_PWM'};
for k = 1:4
    add_block('simulink/Signal Attributes/Rate Transition', [mdl '/' rtNames{k}], ...
        'Position', rtPos{k}, 'OutPortSampleTime', '0.1', 'Integrity', 'off');
end
add_block('simulink/Signal Attributes/Rate Transition', [mdl '/RT_Ctrl'], ...
    'Position', [915 265 950 285], 'OutPortSampleTime', '0.1', 'Integrity', 'off');
add_block('simulink/Signal Attributes/Rate Transition', [mdl '/RT_Alpha'], ...
    'Position', [915 500 950 520], 'OutPortSampleTime', '0.1', 'Integrity', 'off');
add_block('simulink/Signal Attributes/Rate Transition', [mdl '/RT_Missed'], ...
    'Position', [915 540 950 560], 'OutPortSampleTime', '0.1', 'Integrity', 'off');

add_line(mdl, 'Angle_Mux/1',             'RT_Angles/1', 'autorouting', 'smart');
add_line(mdl, 'Pendulum_Supervisor/1',   'RT_u/1',      'autorouting', 'smart');
add_line(mdl, 'Pendulum_Supervisor/2',   'RT_State/1',  'autorouting', 'smart');
add_line(mdl, 'Torque_to_HBridge/1',     'RT_PWM/1',    'autorouting', 'smart');
add_line(mdl, 'Pendulum_Supervisor/3',   'RT_Ctrl/1',   'autorouting', 'smart');
add_line(mdl, 'Pendulum_Supervisor/4',   'RT_Alpha/1',  'autorouting', 'smart');
add_line(mdl, 'Pendulum_Encoder_Fast/2', 'RT_Missed/1', 'autorouting', 'smart');

add_block('simulink/Sinks/Scope', [mdl '/Monitor_Scope'], ...
    'Position', [1000 320 1055 470], 'NumInputPorts', '4');
add_line(mdl, 'RT_Angles/1', 'Monitor_Scope/1', 'autorouting', 'smart');
add_line(mdl, 'RT_u/1',      'Monitor_Scope/2', 'autorouting', 'smart');
add_line(mdl, 'RT_State/1',  'Monitor_Scope/3', 'autorouting', 'smart');
add_line(mdl, 'RT_PWM/1',    'Monitor_Scope/4', 'autorouting', 'smart');

add_block('simulink/Sinks/Display', [mdl '/State_Display'],       'Position', [1000 225 1080 255]);
add_block('simulink/Sinks/Display', [mdl '/Ctrl_Display'],        'Position', [1000 265 1080 295]);
add_block('simulink/Sinks/Display', [mdl '/Alpha_Display'],       'Position', [1000 495 1080 525]);
add_block('simulink/Sinks/Display', [mdl '/Pend_Missed_Display'], 'Position', [1000 535 1080 565]);
add_line(mdl, 'RT_State/1',  'State_Display/1',       'autorouting', 'smart');
add_line(mdl, 'RT_Ctrl/1',   'Ctrl_Display/1',        'autorouting', 'smart');
add_line(mdl, 'RT_Alpha/1',  'Alpha_Display/1',       'autorouting', 'smart');
add_line(mdl, 'RT_Missed/1', 'Pend_Missed_Display/1', 'autorouting', 'smart');

%% 7. Standalone Direct-COM Telemetry Transmitter (20 Hz CSV to furuta_dashboard.m)
stx = [mdl '/Serial_Telemetry_Tx'];
add_block('simulink/User-Defined Functions/MATLAB Function', stx, ...
    'Position', [1120 320 1255 460]);
emTx = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', stx);
emTx.Script = strjoin({ ...
    'function serial_telemetry_tx(th0, alpha, u, pwm, st, ct, missed)'
    '%#codegen'
    'coder.cinclude(''hw_serial_link.h'');'
    'if coder.target(''Rtw'')'
    '    coder.updateBuildInfo(''addSourceFiles'', ''hw_serial_link.cpp'', ''$(START_DIR)'');'
    '    coder.updateBuildInfo(''addIncludePaths'', ''$(START_DIR)'');'
    '    coder.ceval(''hwser_send'', double(th0), double(alpha), double(u), ...'
    '                int32(pwm), int32(st), int32(ct), int32(missed));'
    'end'}, newline);

add_line(mdl, 'Arm_RadGain/1',           'Serial_Telemetry_Tx/1', 'autorouting', 'smart');
add_line(mdl, 'Pendulum_Supervisor/4',   'Serial_Telemetry_Tx/2', 'autorouting', 'smart');
add_line(mdl, 'Pendulum_Supervisor/1',   'Serial_Telemetry_Tx/3', 'autorouting', 'smart');
add_line(mdl, 'Torque_to_HBridge/1',     'Serial_Telemetry_Tx/4', 'autorouting', 'smart');
add_line(mdl, 'Pendulum_Supervisor/2',   'Serial_Telemetry_Tx/5', 'autorouting', 'smart');
add_line(mdl, 'Pendulum_Supervisor/3',   'Serial_Telemetry_Tx/6', 'autorouting', 'smart');
add_line(mdl, 'Pendulum_Encoder_Fast/2', 'Serial_Telemetry_Tx/7', 'autorouting', 'smart');

save_system(mdl);
fprintf('Saved %s.slx\n', mdl);

set_param(mdl, 'SimulationCommand', 'update');
fprintf('Diagram update succeeded.\n');

if doBuild
    fprintf('Building C code for Arduino Mega 2560 (this compiles without needing upload)...\n');
    set_param(mdl, 'GenCodeOnly', 'on');
    slbuild(mdl);
    set_param(mdl, 'GenCodeOnly', 'off');
    save_system(mdl);
    fprintf('Code generation succeeded for %s!\n', mdl);
end
end

%% =====================================================================
function buildSupervisorChart(ch)
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate    = 'DISCRETE';
ch.SampleTime     = 'ctl_Ts';
if isprop(ch, 'UserSpecifiedStateTransitionExecutionOrder')
    ch.UserSpecifiedStateTransitionExecutionOrder = true;
end

addData(ch, 'theta0',      'Input', 'double');
addData(ch, 'theta1',      'Input', 'double');
addData(ch, 'theta0_dot',  'Input', 'double');
addData(ch, 'theta1_dot',  'Input', 'double');
addData(ch, 'enable',      'Input', 'boolean');
addData(ch, 'ctrl_select', 'Input', 'double');     % 0 = PP, 1 = PID, 2 = LQR

addData(ch, 'u',        'Output', 'double', '0');
addData(ch, 'state_id', 'Output', 'double', '1');  % 1 Stop 2 Swing 3 Balance 4 Recovery
addData(ch, 'ctrl_id',  'Output', 'double', '0');  % 0 none 1 swing 2 PP 3 PID 4 LQR
addData(ch, 'alpha',    'Output', 'double', '0');  % 0 = upright (updated in both Stop & Active)

addData(ch, 'theta0_e',   'Local', 'double', '0');
addData(ch, 'theta0_ref', 'Local', 'double', '0');
addData(ch, 'theta1_ref', 'Local', 'double', '0');
addData(ch, 'th1_rel',    'Local', 'double', '0');
addData(ch, 'pid_I',      'Local', 'double', '0');
addData(ch, 'sw_sign',    'Local', 'double', '1');
addData(ch, 'wall_lock',  'Local', 'double', '0');

pars = {'ctl_umax','pid_kp_in','pid_ki_in','pid_kd_in','pid_kp_out','pid_kd_out', ...
        'pid_aref_max','pid_I_max','sw_G','sw_J','sw_umax','sw_kE','sw_dir','sw_kc','sw_kcd','sw_th0_max', ...
        'cap_theta','cap_vel','rel_theta','rel_vel','rec_vel','rec_exit_vel', ...
        'rec_exit_angle','sw_timeout','ctl_Ts'};
for k = 1:numel(pars), addData(ch, pars{k}, 'Parameter', 'double'); end
addData(ch, 'pp_K',  'Parameter', 'double', '', '[1 4]');
addData(ch, 'lqr_K', 'Parameter', 'double', '', '[1 4]');

sStop = addState(ch, [40 60 260 150], strjoin({ ...
    'Stop'
    'entry:'
    'u = 0; state_id = 1; ctrl_id = 0;'
    'during:'
    'u = 0; th1_rel = theta1 - theta1_ref; alpha = mod(th1_rel, 2*pi) - pi;'}, newline));

sAct = addState(ch, [360 40 990 650], strjoin({ ...
    'Active'
    'en, du:'
    'theta0_e = theta0 - theta0_ref;'
    'th1_rel  = theta1 - theta1_ref;'
    'alpha    = mod(th1_rel, 2*pi) - pi;'}, newline));

sSw = addState(sAct, [390 140 330 170], strjoin({ ...
    'Swing_mode'
    'entry:'
    'state_id = 2; ctrl_id = 1; sw_sign = 1; wall_lock = 0;'
    'during:'
    '[u, sw_sign, wall_lock] = swing_law(theta0_e, th1_rel, theta0_dot, theta1_dot, sw_sign, wall_lock);'}, newline));

sRec = addState(sAct, [390 430 330 150], strjoin({ ...
    'Recovery_mode'
    'entry:'
    'state_id = 4; ctrl_id = 0; u = 0;'
    'during:'
    'u = 0;'}, newline));

sBal = addState(sAct, [790 130 530 530], strjoin({ ...
    'Balance'
    'entry:'
    'state_id = 3; theta0_ref = theta0;'}, newline));

sPP = addState(sBal, [810 270 230 120], strjoin({ ...
    'PP_mode'
    'entry:'
    'ctrl_id = 2;'
    'during:'
    'u = min(max(-pp_K*[theta0_e; theta0_dot; alpha; theta1_dot], -ctl_umax), ctl_umax);'}, newline));

sPID = addState(sBal, [810 490 230 130], strjoin({ ...
    'PID_mode'
    'entry:'
    'ctrl_id = 3; pid_I = 0;'
    'during:'
    '[u, pid_I] = pid_law(theta0_e, theta0_dot, alpha, theta1_dot, pid_I);'}, newline));

sLQR = addState(sBal, [1080 370 230 130], strjoin({ ...
    'LQR_mode'
    'entry:'
    'ctrl_id = 4;'
    'during:'
    'u = min(max(-lqr_K*[theta0_e; theta0_dot; alpha; theta1_dot], -ctl_umax), ctl_umax);'}, newline));

jSel = Stateflow.Junction(sBal);
jSel.Position.Center = [1050 205];
jSel.Position.Radius = 7;

addDefault(ch,   sStop);
addDefault(sAct, sSw);
addDefault(sBal, jSel);

addTr(ch, sStop, sAct, '[enable]{theta0_ref = theta0; theta1_ref = theta1;}', 3, 9);
addTr(ch, sAct, sStop, '[~enable]', 9, 3);

addTr(sAct, sSw, sBal, '[abs(alpha) < cap_theta && abs(theta1_dot) < cap_vel]', 3, 9, 1);
addTr(sAct, sSw, sRec, '[abs(theta1_dot) >= rec_vel || after(sw_timeout, sec)]', 6, 12, 2);
addTr(sAct, sBal, sSw, '[abs(alpha) > rel_theta || abs(theta1_dot) > rel_vel]', 10, 4);
addTr(sAct, sRec, sSw, '[abs(theta1_dot) <= rec_exit_vel && abs(alpha) >= rec_exit_angle]', 1, 7);

addTr(sBal, jSel, sLQR, '[ctrl_select >= 1.5]', 3, 0, 1);
addTr(sBal, jSel, sPID, '[ctrl_select >= 0.5]', 6, 0, 2);
addTr(sBal, jSel, sPP,  '', 9, 0, 3);

addTr(sBal, sPP,  sPID, '[ctrl_select >= 0.5 && ctrl_select < 1.5]', 7, 1, 1);
addTr(sBal, sPP,  sLQR, '[ctrl_select >= 1.5]', 3, 10, 2);
addTr(sBal, sPID, sPP,  '[ctrl_select < 0.5]', 11, 5, 1);
addTr(sBal, sPID, sLQR, '[ctrl_select >= 1.5]', 3, 7, 2);
addTr(sBal, sLQR, sPP,  '[ctrl_select < 0.5]', 9, 4, 1);
addTr(sBal, sLQR, sPID, '[ctrl_select >= 0.5 && ctrl_select < 1.5]', 8, 2, 2);

f1 = addFcn(ch, [40 260 300 55], '[u, s_out, wl_out] = swing_law(th0e, th1, th0d, th1d, s_in, wl_in)', strjoin({ ...
    'function [u, s_out, wl_out] = swing_law(th0e, th1, th0d, th1d, s_in, wl_in)'
    'E     = 0.5*sw_J*th1d^2 + sw_G*(1 - cos(th1));'
    'E_ref = 2*sw_G;'
    'v = th1d * cos(th1);'
    's_out = s_in;'
    'if abs(v) > 1.2'
    '    s_out = sign(v);'
    'end'
    'if s_out == 0'
    '    s_out = 1;'
    'end'
    'wl_out = wl_in;'
    'if th0e > sw_th0_max'
    '    wl_out = -1;'
    'elseif th0e < -sw_th0_max'
    '    wl_out = 1;'
    'elseif (wl_in < 0 && th0e < 0.5*sw_th0_max) || (wl_in > 0 && th0e > -0.5*sw_th0_max)'
    '    wl_out = 0;'
    'end'
    'if wl_out ~= 0'
    '    u = wl_out * sw_umax;'
    '    s_out = wl_out * sw_dir;'
    'else'
    '    u = sw_dir*sw_kE*sw_umax*(E_ref - E)/E_ref*s_out - sw_kc*th0e - sw_kcd*th0d;'
    'end'
    'u = min(max(u, -sw_umax), sw_umax);'}, newline));
for a = {'th0e','th1','th0d','th1d','s_in','wl_in'}, setArg(f1, a{1}, 'Input'); end
setArg(f1, 'u', 'Output'); setArg(f1, 's_out', 'Output'); setArg(f1, 'wl_out', 'Output');

f2 = addFcn(ch, [40 340 280 50], '[u, I] = pid_law(th0e, th0d, a, th1d, I0)', strjoin({ ...
    'function [u, I] = pid_law(th0e, th0d, a, th1d, I0)'
    'a_ref = pid_kp_out*th0e + pid_kd_out*th0d;'
    'a_ref = min(max(a_ref, -pid_aref_max), pid_aref_max);'
    'e = a - a_ref;'
    'u = pid_kp_in*e + pid_ki_in*I0 + pid_kd_in*th1d;'
    'I = I0;'
    'if abs(u) < ctl_umax'
    '    I = min(max(I0 + e*ctl_Ts, -pid_I_max), pid_I_max);'
    'end'
    'u = min(max(u, -ctl_umax), ctl_umax);'}, newline));
for a = {'th0e','th0d','a','th1d','I0'}, setArg(f2, a{1}, 'Input'); end
setArg(f2, 'u', 'Output'); setArg(f2, 'I', 'Output');
end

function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end

function d = addData(parent, name, scope, type, init, sz)
d = Stateflow.Data(parent);
d.Name = name; d.Scope = scope; d.DataType = type;
if nargin > 4 && ~isempty(init), d.Props.InitialValue = init; end
if nargin > 5 && ~isempty(sz),   d.Props.Array.Size   = sz;   end
end

function s = addState(parent, pos, label)
s = Stateflow.State(parent);
s.LabelString = label;
s.Position = pos;
end

function t = addDefault(parent, dst)
t = Stateflow.Transition(parent);
t.Destination = dst;
t.DestinationOClock = 0;
t.SourceEndpoint = t.DestinationEndpoint - [0 25];
t.Midpoint       = t.DestinationEndpoint - [0 12];
end

function t = addTr(parent, src, dst, label, srcClock, dstClock, order)
t = Stateflow.Transition(parent);
t.Source = src; t.Destination = dst;
t.SourceOClock = srcClock; t.DestinationOClock = dstClock;
if ~isempty(label), t.LabelString = label; end
if nargin > 6 && ~isempty(order), t.ExecutionOrder = order; end
end

function f = addFcn(parent, pos, label, script)
f = Stateflow.EMFunction(parent);
f.LabelString = label;
f.Position = pos;
f.Script = script;
end

function setArg(f, name, scope)
d = find(f, '-isa', 'Stateflow.Data', 'Name', name);
if isempty(d)
    d = Stateflow.Data(f); d.Name = name; d.Scope = scope;
end
d.DataType = 'double';
end

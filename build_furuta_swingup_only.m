function build_furuta_swingup_only(doBuild)
%BUILD_FURUTA_SWINGUP_ONLY  Generates a standalone Simulink hardware model
% furuta_swingup_only.slx for Arduino Mega 2560 that ONLY runs right/left
% energy swing-up until the pendulum reaches the upright stabilizing region,
% then stops the motor cleanly (no LQR/PP/PID active).
%
% Includes encoder-drift mitigations for the 600 PPR open-collector pendulum
% encoder:
%   1. Enables internal INPUT_PULLUP on D2, D3, D18, D19 via CustomInitializer.
%   2. Auto-zeros both theta0_ref and theta1_ref whenever Enable_Switch
%      transitions Stop -> Run (so every attempt starts with hanging = 0 rad,
%      even if counts drifted during a previous run).
%   3. Displays raw Pend_Counts and Arm_Counts alongside Alpha_Display so you
%      can verify 180 deg = +-1200 counts (600 PPR * 4x = 2400 CPR) directly.
%
% Usage:
%   build_furuta_swingup_only          % Builds furuta_swingup_only.slx & verifies diagram
%   build_furuta_swingup_only(true)    % Also runs C code generation check

if nargin < 1, doBuild = false; end

evalin('base', 'pendulum_hw_params;');
hw_enc_arm_A  = evalin('base', 'hw_enc_arm_A');
hw_enc_arm_B  = evalin('base', 'hw_enc_arm_B');
hw_enc_pend_A = evalin('base', 'hw_enc_pend_A');
hw_enc_pend_B = evalin('base', 'hw_enc_pend_B');
hw_pwm_pin    = evalin('base', 'hw_pwm_pin');
hw_in1_pin    = evalin('base', 'hw_in1_pin');
hw_in2_pin    = evalin('base', 'hw_in2_pin');

mdl = 'furuta_swingup_only';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file') == 4, delete([mdl '.slx']); end

load_system('arduinolib');
load_system('arduinosensorlib');

new_system(mdl);
load_system(mdl);

%% Target & Solver Configuration (Arduino Mega 2560 @ 200 Hz)
set_param(mdl, ...
    'SystemTargetFile', 'ert.tlc', ...
    'HardwareBoard',    'Arduino Mega 2560', ...
    'SolverType',       'Fixed-step', ...
    'Solver',           'FixedStepDiscrete', ...
    'FixedStep',        'ctl_Ts', ...
    'StopTime',         'inf', ...
    'PreLoadFcn',       'pendulum_hw_params;');

% 115200 baud XCP over Serial (reliable on Mega 2560, lower ISR overhead)
cs = getActiveConfigSet(mdl);
codertarget.data.setParameterValue(cs, 'HostBoardConnection.ExternalMode_baud', '115200');
codertarget.data.setParameterValue(cs, 'ExtMode.COMPortBaud', '115200');

% Enable internal pull-ups on all encoder pins (required for NPN open-collector
% 600 PPR optical encoder because MW_ArduinoEncoder uses pinMode(pin, INPUT)).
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

% Fast direct-port AVR quadrature ISR for 600 PPR Pendulum Encoder (Mega 2560 equivalent
% of ESP32 hwq_encoder: reads PIND in 2 CPU cycles and counts any missed/illegal edges)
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

%% 3. Safety Enable Switch (defaults to Stop_0 = false!)
add_block('simulink/Sources/Constant', [mdl '/Stop_0'], ...
    'Position', [310 360 355 380], 'Value', 'false', 'OutDataTypeStr', 'boolean');
add_block('simulink/Sources/Constant', [mdl '/Run_1'], ...
    'Position', [310 400 355 420], 'Value', 'true', 'OutDataTypeStr', 'boolean');
add_block('simulink/Signal Routing/Manual Switch', [mdl '/Enable_Switch'], ...
    'Position', [420 365 450 415]);
add_line(mdl, 'Stop_0/1', 'Enable_Switch/1', 'autorouting', 'smart');
add_line(mdl, 'Run_1/1',  'Enable_Switch/2', 'autorouting', 'smart');

%% 4. Swing-Up Only Stateflow Supervisor (Stop -> Swing -> Reached_Upright)
sup = [mdl '/SwingUp_Supervisor'];
add_block('sflib/Chart', sup, 'Position', [620 80 820 360]);
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', sup);
buildSwingOnlyChart(ch);

add_line(mdl, 'Arm_RadGain/1',     'SwingUp_Supervisor/1', 'autorouting', 'smart');
add_line(mdl, 'Pend_RadGain/1',    'SwingUp_Supervisor/2', 'autorouting', 'smart');
add_line(mdl, 'Arm_Vel_Filter/1',  'SwingUp_Supervisor/3', 'autorouting', 'smart');
add_line(mdl, 'Pend_Vel_Filter/1', 'SwingUp_Supervisor/4', 'autorouting', 'smart');
add_line(mdl, 'Enable_Switch/1',   'SwingUp_Supervisor/5', 'autorouting', 'smart');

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

add_line(mdl, 'SwingUp_Supervisor/1', 'Torque_to_HBridge/1', 'autorouting', 'smart');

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

%% 6. Monitor & Tune Scopes / Displays (10 Hz telemetry = half the XCP serial load -> fewer missed encoder pulses)
add_block('simulink/Signal Routing/Mux', [mdl '/Angle_Mux'], ...
    'Position', [890 420 895 460], 'Inputs', '2');
add_line(mdl, 'SwingUp_Supervisor/4', 'Angle_Mux/1', 'autorouting', 'smart');  % theta0_e
add_line(mdl, 'SwingUp_Supervisor/3', 'Angle_Mux/2', 'autorouting', 'smart');  % alpha

rtSpec = { ...
    'RT_Angles',   [915 325 950 345]; ...
    'RT_State',    [915 365 950 385]; ...
    'RT_PWM',      [915 405 950 425]; ...
    'RT_Alpha',    [915 465 950 485]; ...
    'RT_PendCnt',  [915 515 950 535]; ...
    'RT_ArmCnt',   [915 565 950 585]; ...
    'RT_Missed',   [915 615 950 635]};
for k = 1:size(rtSpec, 1)
    add_block('simulink/Signal Attributes/Rate Transition', [mdl '/' rtSpec{k,1}], ...
        'Position', rtSpec{k,2}, 'OutPortSampleTime', '0.1', 'Integrity', 'off');
end

add_line(mdl, 'Angle_Mux/1',             'RT_Angles/1',  'autorouting', 'smart');
add_line(mdl, 'SwingUp_Supervisor/2',    'RT_State/1',   'autorouting', 'smart');
add_line(mdl, 'Torque_to_HBridge/1',     'RT_PWM/1',     'autorouting', 'smart');
add_line(mdl, 'SwingUp_Supervisor/3',    'RT_Alpha/1',   'autorouting', 'smart');
add_line(mdl, 'Pend_ToDouble/1',         'RT_PendCnt/1', 'autorouting', 'smart');
add_line(mdl, 'Arm_ToDouble/1',          'RT_ArmCnt/1',  'autorouting', 'smart');
add_line(mdl, 'Pendulum_Encoder_Fast/2', 'RT_Missed/1',  'autorouting', 'smart');

add_block('simulink/Sinks/Scope', [mdl '/Monitor_Scope'], ...
    'Position', [1010 315 1065 445], 'NumInputPorts', '3');
add_line(mdl, 'RT_Angles/1', 'Monitor_Scope/1', 'autorouting', 'smart');
add_line(mdl, 'RT_State/1',  'Monitor_Scope/2', 'autorouting', 'smart');
add_line(mdl, 'RT_PWM/1',    'Monitor_Scope/3', 'autorouting', 'smart');

add_block('simulink/Sinks/Display', [mdl '/State_Display'],       'Position', [1010 250 1100 280]);
add_block('simulink/Sinks/Display', [mdl '/Alpha_Display'],       'Position', [1010 460 1100 490]);
add_block('simulink/Sinks/Display', [mdl '/Pend_Counts_Display'], 'Position', [1010 510 1100 540]);
add_block('simulink/Sinks/Display', [mdl '/Arm_Counts_Display'],  'Position', [1010 560 1100 590]);
add_block('simulink/Sinks/Display', [mdl '/Pend_Missed_Display'], 'Position', [1010 610 1100 640]);

add_line(mdl, 'RT_State/1',   'State_Display/1',       'autorouting', 'smart');
add_line(mdl, 'RT_Alpha/1',   'Alpha_Display/1',       'autorouting', 'smart');
add_line(mdl, 'RT_PendCnt/1', 'Pend_Counts_Display/1', 'autorouting', 'smart');
add_line(mdl, 'RT_ArmCnt/1',  'Arm_Counts_Display/1',  'autorouting', 'smart');
add_line(mdl, 'RT_Missed/1',  'Pend_Missed_Display/1', 'autorouting', 'smart');

save_system(mdl);
fprintf('Saved %s.slx\n', mdl);

set_param(mdl, 'SimulationCommand', 'update');
fprintf('Diagram update succeeded for %s.\n', mdl);

if doBuild
    fprintf('Building C code for %s...\n', mdl);
    set_param(mdl, 'GenCodeOnly', 'on');
    slbuild(mdl);
    set_param(mdl, 'GenCodeOnly', 'off');
    save_system(mdl);
    fprintf('Code generation succeeded for %s!\n', mdl);
end
end

%% =====================================================================
function buildSwingOnlyChart(ch)
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate    = 'DISCRETE';
ch.SampleTime     = 'ctl_Ts';
if isprop(ch, 'UserSpecifiedStateTransitionExecutionOrder')
    ch.UserSpecifiedStateTransitionExecutionOrder = true;
end

addData(ch, 'theta0',     'Input', 'double');
addData(ch, 'theta1',     'Input', 'double');
addData(ch, 'theta0_dot', 'Input', 'double');
addData(ch, 'theta1_dot', 'Input', 'double');
addData(ch, 'enable',     'Input', 'boolean');

addData(ch, 'u',        'Output', 'double', '0');
addData(ch, 'state_id', 'Output', 'double', '1');  % 1=Stop, 2=Swinging, 3=Reached_Upright
addData(ch, 'alpha',    'Output', 'double', '0');  % 0 = upright, +-pi = hanging down
addData(ch, 'theta0_e', 'Output', 'double', '0');  % arm angle relative to start

addData(ch, 'theta0_ref', 'Local', 'double', '0');
addData(ch, 'theta1_ref', 'Local', 'double', '0');
addData(ch, 'th1_rel',    'Local', 'double', '0');
addData(ch, 'sw_sign',    'Local', 'double', '1');
addData(ch, 'wall_lock',  'Local', 'double', '0');

pars = {'sw_G','sw_J','sw_umax','sw_kE','sw_dir','sw_kc','sw_kcd','sw_th0_max', ...
        'cap_theta','cap_vel'};
for k = 1:numel(pars), addData(ch, pars{k}, 'Parameter', 'double'); end

% Stop: motor off; alpha shown relative to last latched theta1_ref (starts at 0 = boot hanging pos)
sStop = addState(ch, [40 80 280 150], strjoin({ ...
    'Stop'
    'entry:'
    'u = 0; state_id = 1;'
    'during:'
    'u = 0;'
    'theta0_e = theta0 - theta0_ref;'
    'th1_rel  = theta1 - theta1_ref;'
    'alpha    = mod(th1_rel, 2*pi) - pi;'}, newline));

% Swing_mode: pumps energy right & left within +-sw_th0_max until upright capture region
sSw = addState(ch, [400 80 340 160], strjoin({ ...
    'Swing_mode'
    'entry:'
    'state_id = 2; sw_sign = 1; wall_lock = 0;'
    'during:'
    'theta0_e = theta0 - theta0_ref;'
    'th1_rel  = theta1 - theta1_ref;'
    'alpha    = mod(th1_rel, 2*pi) - pi;'
    '[u, sw_sign, wall_lock] = swing_law(theta0_e, th1_rel, theta0_dot, theta1_dot, sw_sign, wall_lock);'}, newline));

% Reached_Upright: pendulum entered stabilizing region! Stop motor and latch state_id = 3.
% Flip Enable_Switch to Stop_0 and back to Run_1 to try another swing-up.
sDone = addState(ch, [400 300 340 140], strjoin({ ...
    'Reached_Upright'
    'entry:'
    'state_id = 3; u = 0;'
    'during:'
    'u = 0;'
    'theta0_e = theta0 - theta0_ref;'
    'th1_rel  = theta1 - theta1_ref;'
    'alpha    = mod(th1_rel, 2*pi) - pi;'}, newline));

addDefault(ch, sStop);

% Auto-zero BOTH arm and pendulum references when switching Stop -> Run
% (pendulum should be hanging straight down when you flip Enable_Switch to Run_1)
addTr(ch, sStop, sSw,   '[enable]{theta0_ref = theta0; theta1_ref = theta1;}', 3, 9, 1);
addTr(ch, sSw,   sStop, '[~enable]', 9, 3, 1);
addTr(ch, sSw,   sDone, '[abs(alpha) < cap_theta && abs(theta1_dot) < cap_vel]', 6, 12, 2);
addTr(ch, sDone, sStop, '[~enable]', 9, 6, 1);

f1 = addFcn(ch, [40 280 320 55], '[u, s_out, wl_out] = swing_law(th0e, th1, th0d, th1d, s_in, wl_in)', strjoin({ ...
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
end

function d = addData(parent, name, scope, type, init)
d = Stateflow.Data(parent);
d.Name = name; d.Scope = scope; d.DataType = type;
if nargin > 4 && ~isempty(init), d.Props.InitialValue = init; end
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

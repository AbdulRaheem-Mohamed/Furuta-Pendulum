function setup_pendulum_sim(startHanging, saveModel)
%SETUP_PENDULUM_SIM  Adds a Stateflow supervisor to hybridAssembly.slx:
%   energy swing-up  ->  balance with LQR, Pole Placement, OR cascaded PID
%   + recovery mode + enable switch, using the PDF body & damping parameters.
%
%   setup_pendulum_sim              % pendulum starts hanging, so swing-up runs
%   setup_pendulum_sim(false)       % keep the model's own start angle
%   setup_pendulum_sim(true, true)  % also save hybridAssembly.slx
%
% During the simulation double-click a Manual Switch to flip it:
%   Use_LQR_Switch    : LQR <-> (PP or PID) (defaults to LQR)
%   Controller_Switch : PP <-> PID (when Use_LQR_Switch is off)
%   Enable_Switch     : run <-> stop (motor off)

if nargin < 1, startHanging = true; end
if nargin < 2, saveModel = false; end
mdl = 'hybridAssembly';
assert(exist([mdl '.slx'], 'file') == 4, 'Run this from the folder that contains %s.slx', mdl);

bak = sprintf('%s_backup_%s.slx', mdl, datestr(now, 'yyyymmdd_HHMMSS')); %#ok<TNOW1,DATST>
copyfile([mdl '.slx'], bak);
fprintf('Backup written: %s\n', bak);

evalin('base', 'clear smiData; hybridAssembly_DataFile1; pendulum_params;');
load_system(mdl);
mws = get_param(mdl, 'ModelWorkspace');
if any(strcmp(mws.DataSource, {'MATLAB File', 'MATLAB Code'}))
    mws.DataSource = 'MATLAB File';
    mws.FileName   = 'hybridAssembly_DataFile1.m';
    reload(mws);
end
set_param(mdl, 'PreLoadFcn', 'hybridAssembly_DataFile1; pendulum_params;');
open_system(mdl);

plant = [mdl '/Subsystem'];
assert(getSimulinkBlockHandle(plant) > 0, 'Block %s not found.', plant);
set_param([plant '/Revolute'],  'DampingCoefficient', '2.1200e-04');   % PDF b0
set_param([plant '/Revolute1'], 'DampingCoefficient', '4.4640e-08');   % PDF b1
if startHanging
    set_param([plant '/Revolute1'], 'PositionTargetValue', '0');
    fprintf('Pendulum start set to 0 deg (hanging); PDF joint damping applied.\n');
end

% remove blocks from an earlier run (with their own lines only)
newBlocks = {'Pendulum_Supervisor','Use_LQR_Switch','LQR_2','Controller_Switch','PP_0','PID_1', ...
             'Enable_Switch','Run_1','Stop_0','Supervisor_Scope'};
for k = 1:numel(newBlocks), removeBlockAndItsLines([mdl '/' newBlocks{k}]); end

% free the plant Torque input, retire old controllers
ph = get_param(plant, 'PortHandles');
l  = get_param(ph.Inport(1), 'Line');
if l ~= -1, delete_line(l); end
for old = {'Chart', 'MATLAB Function'}
    b = [mdl '/' old{1}];
    if getSimulinkBlockHandle(b) > 0, set_param(b, 'Commented', 'on'); end
end

% chart
sup = [mdl '/Pendulum_Supervisor'];
add_block('sflib/Chart', sup, 'Position', [620 420 840 620]);
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', sup);
buildChart(ch);

% plant outputs: 1 Motor_Angle, 2 Motor_Speed, 3 Pend_Angle, 4 Pend_Speed
% chart inputs : 1 theta0, 2 theta1, 3 theta0_dot, 4 theta1_dot, 5 enable, 6 ctrl_select
map = [1 1; 2 3; 3 2; 4 4];
for k = 1:4
    add_line(mdl, sprintf('Subsystem/%d', map(k,1)), ...
             sprintf('Pendulum_Supervisor/%d', map(k,2)), 'autorouting', 'smart');
end

% enable switch (boolean)
add_block('simulink/Sources/Constant', [mdl '/Run_1'],  'Position', [360 500 400 520], ...
          'Value', 'true',  'OutDataTypeStr', 'boolean');
add_block('simulink/Sources/Constant', [mdl '/Stop_0'], 'Position', [360 540 400 560], ...
          'Value', 'false', 'OutDataTypeStr', 'boolean');
add_block('simulink/Signal Routing/Manual Switch', [mdl '/Enable_Switch'], 'Position', [470 505 500 555]);
add_line(mdl, 'Run_1/1',  'Enable_Switch/1', 'autorouting', 'smart');
add_line(mdl, 'Stop_0/1', 'Enable_Switch/2', 'autorouting', 'smart');
add_line(mdl, 'Enable_Switch/1', 'Pendulum_Supervisor/5', 'autorouting', 'smart');

% controller switches: 0 = PP, 1 = PID, 2 = LQR (defaults to LQR)
add_block('simulink/Sources/Constant', [mdl '/PP_0'],  'Position', [260 610 300 630], 'Value', '0');
add_block('simulink/Sources/Constant', [mdl '/PID_1'], 'Position', [260 650 300 670], 'Value', '1');
add_block('simulink/Signal Routing/Manual Switch', [mdl '/Controller_Switch'], 'Position', [350 615 380 665]);
add_line(mdl, 'PP_0/1',  'Controller_Switch/1', 'autorouting', 'smart');
add_line(mdl, 'PID_1/1', 'Controller_Switch/2', 'autorouting', 'smart');

add_block('simulink/Sources/Constant', [mdl '/LQR_2'], 'Position', [350 570 390 590], 'Value', '2');
add_block('simulink/Signal Routing/Manual Switch', [mdl '/Use_LQR_Switch'], 'Position', [470 580 500 630]);
add_line(mdl, 'LQR_2/1',             'Use_LQR_Switch/1', 'autorouting', 'smart');
add_line(mdl, 'Controller_Switch/1', 'Use_LQR_Switch/2', 'autorouting', 'smart');
add_line(mdl, 'Use_LQR_Switch/1',    'Pendulum_Supervisor/6', 'autorouting', 'smart');

% torque to plant + scope
add_line(mdl, 'Pendulum_Supervisor/1', 'Subsystem/1', 'autorouting', 'smart');
add_block('simulink/Sinks/Scope', [mdl '/Supervisor_Scope'], 'Position', [930 460 970 600], ...
          'NumInputPorts', '3');
for k = 1:3
    add_line(mdl, sprintf('Pendulum_Supervisor/%d', k), sprintf('Supervisor_Scope/%d', k), ...
             'autorouting', 'smart');
end

open_system(sup);
try
    set_param(mdl, 'SimulationCommand', 'update');
    fprintf('Pendulum_Supervisor (with LQR/PP/PID) added and %s compiles.\n', mdl);
    if saveModel
        save_system(mdl);
        fprintf('Saved %s.slx\n', mdl);
    end
catch err
    fprintf(2, 'Chart added, but update diagram reported:\n%s\n', err.message);
end
end

%% =====================================================================
function removeBlockAndItsLines(blk)
if getSimulinkBlockHandle(blk) <= 0, return; end
ph = get_param(blk, 'PortHandles');
for p = [ph.Inport, ph.Outport]
    l = get_param(p, 'Line');
    if l ~= -1, delete_line(l); end
end
delete_block(blk);
end

%% =====================================================================
function buildChart(ch)
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate    = 'DISCRETE';
ch.SampleTime     = 'ctl_Ts';
if isprop(ch, 'UserSpecifiedStateTransitionExecutionOrder')
    ch.UserSpecifiedStateTransitionExecutionOrder = true;
end

% ----- data -----
addData(ch, 'theta0',      'Input', 'double');
addData(ch, 'theta1',      'Input', 'double');
addData(ch, 'theta0_dot',  'Input', 'double');
addData(ch, 'theta1_dot',  'Input', 'double');
addData(ch, 'enable',      'Input', 'boolean');
addData(ch, 'ctrl_select', 'Input', 'double');     % 0 = PP, 1 = PID, 2 = LQR

addData(ch, 'u',        'Output', 'double', '0');  % torque [N*m]
addData(ch, 'state_id', 'Output', 'double', '1');  % 1 Stop 2 Swing 3 Balance 4 Recovery
addData(ch, 'ctrl_id',  'Output', 'double', '0');  % 0 none 1 swing-up 2 PP 3 PID 4 LQR

addData(ch, 'alpha',      'Local', 'double', '0');
addData(ch, 'theta0_e',   'Local', 'double', '0');
addData(ch, 'theta0_ref', 'Local', 'double', '0');
addData(ch, 'pid_I',      'Local', 'double', '0');
addData(ch, 'sw_sign',    'Local', 'double', '1');

pars = {'ctl_umax','pid_kp_in','pid_ki_in','pid_kd_in','pid_kp_out','pid_kd_out', ...
        'pid_aref_max','pid_I_max','sw_G','sw_J','sw_umax','sw_kE','sw_dir','sw_kc','sw_kcd','sw_th0_max', ...
        'cap_theta','cap_vel','rel_theta','rel_vel','rec_vel','rec_exit_vel', ...
        'rec_exit_angle','sw_timeout','ctl_Ts'};
for k = 1:numel(pars), addData(ch, pars{k}, 'Parameter', 'double'); end
addData(ch, 'pp_K',  'Parameter', 'double', '', '[1 4]');
addData(ch, 'lqr_K', 'Parameter', 'double', '', '[1 4]');

% ----- states -----
sStop = addState(ch, [40 60 260 150], strjoin({ ...
  'Stop'
  'entry:'
  'u = 0; state_id = 1; ctrl_id = 0;'
  'during:'
  'u = 0;'}, newline));

sAct = addState(ch, [360 40 990 650], strjoin({ ...
  'Active'
  'en, du:'
  'theta0_e = theta0 - theta0_ref;'
  'alpha = mod(theta1, 2*pi) - pi;   % 0 = upright'}, newline));

sSw = addState(sAct, [390 140 330 170], strjoin({ ...
  'Swing_mode'
  'entry:'
  'state_id = 2; ctrl_id = 1; sw_sign = 1;'
  'during:'
  '[u, sw_sign] = swing_law(theta0_e, theta1, theta0_dot, theta1_dot, sw_sign);'}, newline));

sRec = addState(sAct, [390 430 330 150], strjoin({ ...
  'Recovery_mode'
  'entry:'
  'state_id = 4; ctrl_id = 0; u = 0;'
  'during:'
  'u = 0;   % motor off until the pendulum calms down'}, newline));

sBal = addState(sAct, [790 130 530 530], strjoin({ ...
  'Balance'
  'entry:'
  'state_id = 3;'}, newline));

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

% ----- transitions -----
addDefault(ch,   sStop);
addDefault(sAct, sSw);
addDefault(sBal, jSel);

addTr(ch, sStop, sAct, '[enable]{theta0_ref = theta0;}', 3, 9);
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

% ----- MATLAB functions -----
f1 = addFcn(ch, [40 260 280 50], '[u, s_out] = swing_law(th0e, th1, th0d, th1d, s_in)', strjoin({ ...
  'function [u, s_out] = swing_law(th0e, th1, th0d, th1d, s_in)'
  '% Energy-based swing-up with velocity hysteresis and right-left arm limit.'
  'E     = 0.5*sw_J*th1d^2 + sw_G*(1 - cos(th1));'
  'E_ref = 2*sw_G;'
  'v = th1d * cos(th1);'
  's_out = s_in;'
  'if abs(v) > 0.8'
  '    s_out = sign(v);'
  'end'
  'if s_out == 0'
  '    s_out = 1;'
  'end'
  'u = sw_dir*sw_kE*sw_umax*(E_ref - E)/E_ref*s_out - sw_kc*th0e - sw_kcd*th0d;'
  'if th0e > sw_th0_max'
  '    u = -sw_umax;'
  '    s_out = -sw_dir;'
  'elseif th0e < -sw_th0_max'
  '    u = sw_umax;'
  '    s_out = sw_dir;'
  'end'
  'u = min(max(u, -sw_umax), sw_umax);'}, newline));
for a = {'th0e','th1','th0d','th1d','s_in'}, setArg(f1, a{1}, 'Input'); end
setArg(f1, 'u', 'Output'); setArg(f1, 's_out', 'Output');

f2 = addFcn(ch, [40 340 280 50], '[u, I] = pid_law(th0e, th0d, a, th1d, I0)', strjoin({ ...
  'function [u, I] = pid_law(th0e, th0d, a, th1d, I0)'
  '% Cascaded PID.'
  '% Outer loop (arm, PD): pendulum set-point that pulls the arm back to centre'
  'a_ref = pid_kp_out*th0e + pid_kd_out*th0d;'
  'a_ref = min(max(a_ref, -pid_aref_max), pid_aref_max);'
  '% Inner loop (pendulum, PID)'
  'e = a - a_ref;'
  'u = pid_kp_in*e + pid_ki_in*I0 + pid_kd_in*th1d;'
  'I = I0;'
  'if abs(u) < ctl_umax                % anti-windup: integrate only when not saturated'
  '    I = min(max(I0 + e*ctl_Ts, -pid_I_max), pid_I_max);'
  'end'
  'u = min(max(u, -ctl_umax), ctl_umax);'}, newline));
for a = {'th0e','th0d','a','th1d','I0'}, setArg(f2, a{1}, 'Input'); end
setArg(f2, 'u', 'Output'); setArg(f2, 'I', 'Output');
end

%% ----- helpers -----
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

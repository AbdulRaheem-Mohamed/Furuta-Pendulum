function run_swingup_hw_test(runSec)
%RUN_SWINGUP_HW_TEST  Runs furuta_swingup_only.slx in External Mode on Mega 2560 (COM10),
% checks encoder noise while stopped (2 s), then enables right/left swing-up for up to
% runSec seconds (default 10 s), stopping early if State == 3 (Reached_Upright).

if nargin < 1, runSec = 10; end

evalin('base', 'pendulum_hw_params;');
mdl = 'furuta_swingup_only';

tmpDir = fullfile(tempdir, 'furuta_sw_ext_build');
if ~exist(tmpDir, 'dir'), mkdir(tmpDir); end
origCfg = Simulink.fileGenControl('getConfig');
Simulink.fileGenControl('set', 'CacheFolder', tmpDir, 'CodeGenFolder', tmpDir, 'createDir', true);

cleanupObj = onCleanup(@() safeCleanup(mdl, origCfg));

if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system(mdl);

% Ensure Enable_Switch starts at Stop_0 (port 1 -> sw = '1')
set_param([mdl '/Enable_Switch'], 'sw', '1');
set_param(mdl, 'SimulationMode', 'external');

fprintf('Deploying and connecting to %s on %s (External Mode)...\n', mdl, evalin('base','hw_com_port'));
set_param(mdl, 'SimulationCommand', 'start');

% Wait for External Mode to reach running state (up to 60 s for build+flash+connect)
tWait = tic;
while ~strcmp(get_param(mdl, 'SimulationStatus'), 'external')
    pause(0.25);
    st = get_param(mdl, 'SimulationStatus');
    if strcmp(st, 'stopped')
        error('External Mode stopped before connecting.');
    end
    if toc(tWait) > 90
        error('Timed out waiting for External Mode to connect (status=%s).', st);
    end
end
fprintf('Connected! Checking encoders while STOPPED (2.0 s)...\n');

rState = get_param([mdl '/State_Display'],       'RuntimeObject');
rAlpha = get_param([mdl '/Alpha_Display'],       'RuntimeObject');
rPend  = get_param([mdl '/Pend_Counts_Display'], 'RuntimeObject');
rArm   = get_param([mdl '/Arm_Counts_Display'],  'RuntimeObject');
rPwm   = get_param([mdl '/RT_PWM'],              'RuntimeObject');

t0 = tic;
while toc(t0) < 2.0
    fprintf('STOP  t=%4.1fs | State=%d | ArmCnt=%7.0f | PendCnt=%8.0f | Alpha=%6.3f rad | PWM=%3.0f\n', ...
        toc(t0), rState.InputPort(1).Data, rArm.InputPort(1).Data, ...
        rPend.InputPort(1).Data, rAlpha.InputPort(1).Data, double(rPwm.InputPort(1).Data));
    pause(0.4);
end

fprintf('\nEnabling SWING-UP (Run_1) for up to %.1f s...\n', runSec);
set_param([mdl '/Enable_Switch'], 'sw', '0');

t1 = tic;
reached = false;
while toc(t1) < runSec
    stVal = rState.InputPort(1).Data;
    armC  = rArm.InputPort(1).Data;
    pendC = rPend.InputPort(1).Data;
    alp   = rAlpha.InputPort(1).Data;
    pwmV  = double(rPwm.InputPort(1).Data);
    fprintf('RUN   t=%4.1fs | State=%d | ArmCnt=%7.0f | PendCnt=%8.0f | Alpha=%6.3f rad | PWM=%3.0f\n', ...
        toc(t1), stVal, armC, pendC, alp, pwmV);
    if stVal == 3
        fprintf('>>> REACHED UPRIGHT STABILIZING REGION (State = 3) at t = %.2f s! <<<\n', toc(t1));
        reached = true;
        break;
    end
    pause(0.25);
end

if ~reached
    fprintf('Did not reach State 3 within %.1f s.\n', runSec);
end

fprintf('Stopping motor (Enable_Switch -> Stop_0)...\n');
set_param([mdl '/Enable_Switch'], 'sw', '1');
pause(0.5);
end

function safeCleanup(mdl, origCfg)
try
    if bdIsLoaded(mdl)
        set_param([mdl '/Enable_Switch'], 'sw', '1');
        pause(0.2);
        if ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
            set_param(mdl, 'SimulationCommand', 'stop');
            pause(0.5);
        end
        close_system(mdl, 0);
    end
catch
end
try
    Simulink.fileGenControl('setConfig', 'config', origCfg);
catch
end
end

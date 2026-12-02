function mdl = evBuildSimulinkModel(mot, mdl)
%EVBUILDSIMULINKMODEL  Build the EV traction drive model programmatically.
%
%   mdl = evBuildSimulinkModel(mot) creates and opens a Simulink model of the
%   complete traction drive designed by evMotorSizing:
%
%       drive cycle -> speed PI -> torque limit (envelope lookup)
%                   -> MTPA / flux-weakening current allocation
%                   -> dq current PI + decoupling -> inverter (average model)
%                   -> PMSM dq machine -> mechanical + vehicle road load
%
%   The machine is a continuous-time dq model built from Simulink core blocks
%   only, so the model runs with a base Simulink licence (no Simscape or
%   Motor Control Blockset required). Motor parameters are pushed into the
%   model workspace, so re-running evMotorSizing and this function is enough to
%   re-parameterise the whole drive.
%
%   Simulate with:  out = sim(mdl);   then  evPlotSimResults(out, mot)

arguments
    mot struct
    mdl (1,:) char = 'EVTractionDrive'
end

if ~license('test','Simulink') || isempty(ver('simulink'))
    error('evBuildSimulinkModel:noSimulink', ...
        'Simulink is required to build the model. Use evPlotCharacteristics for the analytical study.');
end

if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl); open_system(mdl);

% ---- model workspace parameters -----------------------------------------
hws = get_param(mdl,'ModelWorkspace');
P = evSimParams(mot);
f = fieldnames(P);
for k = 1:numel(f), assignin(hws, f{k}, P.(f{k})); end

set_param(mdl, 'Solver','ode23tb', 'StopTime','20', ...
    'RelTol','1e-4', 'MaxStep','1e-4');

X = 40; Y = 40; W = 120; H = 60; dx = 200; dy = 120;
pos = @(c,r) [X+dx*(c-1), Y+dy*(r-1), X+dx*(c-1)+W, Y+dy*(r-1)+H];
add = @(src,name,p,varargin) add_block(src, [mdl '/' name], 'Position', p, varargin{:});

% ---- 1. speed reference (drive cycle) -----------------------------------
add('simulink/Sources/Signal Editor','Speed reference', pos(1,1));
try
    set_param([mdl '/Speed reference'],'FileName','evDriveCycleRef.mat');
catch
    delete_block([mdl '/Speed reference']);
    add('simulink/Sources/Repeating Sequence Stair','Speed reference', pos(1,1), ...
        'OutValues', sprintf('[0 0.3 0.6 0.9 0.6 0.2 0]*%g', P.wm_max), ...
        'SampleTime','2');
end

% ---- 2. speed controller -------------------------------------------------
add('simulink/Math Operations/Sum','Speed error', pos(2,1), 'Inputs','+-');
add('simulink/Continuous/PID Controller','Speed PI', pos(3,1), ...
    'Controller','PI', 'P','Kp_w', 'I','Ki_w', ...
    'LimitOutput','on', 'UpperSaturationLimit','T_peak', 'LowerSaturationLimit','-T_peak', ...
    'AntiWindupMode','back-calculation');

% ---- 3. envelope limiter (torque available vs speed) --------------------
add('simulink/Lookup Tables/1-D Lookup Table','Torque envelope', pos(4,1), ...
    'BreakpointsForDimension1','wm_bp', 'Table','T_env');
add('simulink/Math Operations/MinMax','Torque limit', pos(5,1), ...
    'Function','min', 'Inputs','2');

% ---- 4. MTPA / flux-weakening current allocation ------------------------
add('simulink/Lookup Tables/2-D Lookup Table','id ref', pos(1,2), ...
    'BreakpointsForDimension1','Tbp', 'BreakpointsForDimension2','wm_bp', 'Table','ID_LUT');
add('simulink/Lookup Tables/2-D Lookup Table','iq ref', pos(1,3), ...
    'BreakpointsForDimension1','Tbp', 'BreakpointsForDimension2','wm_bp', 'Table','IQ_LUT');

% ---- 5. current controllers ---------------------------------------------
add('simulink/Math Operations/Sum','id error', pos(2,2), 'Inputs','+-');
add('simulink/Math Operations/Sum','iq error', pos(2,3), 'Inputs','+-');
add('simulink/Continuous/PID Controller','id PI', pos(3,2), 'Controller','PI', ...
    'P','Kp_d','I','Ki_d','LimitOutput','on', ...
    'UpperSaturationLimit','Vmax','LowerSaturationLimit','-Vmax');
add('simulink/Continuous/PID Controller','iq PI', pos(3,3), 'Controller','PI', ...
    'P','Kp_q','I','Ki_q','LimitOutput','on', ...
    'UpperSaturationLimit','Vmax','LowerSaturationLimit','-Vmax');

% ---- 6. PMSM dq plant (MATLAB Function block) ---------------------------
add('simulink/User-Defined Functions/MATLAB Function','PMSM dq', pos(5,2));
setMatlabFcn(mdl, 'PMSM dq', pmsmCode(mot));

% ---- 7. inverter (average model with DC-link limit) ---------------------
add('simulink/User-Defined Functions/MATLAB Function','Inverter', pos(4,2));
setMatlabFcn(mdl, 'Inverter', inverterCode(mot));

% ---- 8. vehicle road load -----------------------------------------------
add('simulink/User-Defined Functions/MATLAB Function','Road load', pos(5,3));
setMatlabFcn(mdl, 'Road load', roadLoadCode(mot));

% ---- 9. mechanical integrator -------------------------------------------
add('simulink/Math Operations/Sum','Torque balance', pos(6,2), 'Inputs','+-');
add('simulink/Continuous/Integrator','Rotor speed', pos(7,2), ...
    'InitialCondition','0');
add('simulink/Math Operations/Gain','1/J', pos(6,3), 'Gain','1/Jtot');

% ---- 10. scopes / logging -----------------------------------------------
add('simulink/Sinks/To Workspace','Log speed',  pos(8,1), 'VariableName','wm',  'SaveFormat','Timeseries');
add('simulink/Sinks/To Workspace','Log torque', pos(8,2), 'VariableName','Te',  'SaveFormat','Timeseries');
add('simulink/Sinks/To Workspace','Log idq',    pos(8,3), 'VariableName','idq', 'SaveFormat','Timeseries');

% ---- wiring --------------------------------------------------------------
c = @(a,pa,b,pb) add_line(mdl, sprintf('%s/%d',a,pa), sprintf('%s/%d',b,pb), ...
    'autorouting','smart');
try
    c('Speed reference',1,'Speed error',1);
    c('Speed error',1,'Speed PI',1);
    c('Speed PI',1,'Torque limit',1);
    c('Torque envelope',1,'Torque limit',2);
    c('Torque limit',1,'id ref',1);
    c('Torque limit',1,'iq ref',1);
    c('id ref',1,'id error',1);
    c('iq ref',1,'iq error',1);
    c('id error',1,'id PI',1);
    c('iq error',1,'iq PI',1);
    c('id PI',1,'Inverter',1);
    c('iq PI',1,'Inverter',2);
    c('Inverter',1,'PMSM dq',1);
    c('Inverter',2,'PMSM dq',2);
    c('PMSM dq',3,'Torque balance',1);
    c('Road load',1,'Torque balance',2);
    c('Torque balance',1,'1/J',1);
    c('1/J',1,'Rotor speed',1);
    c('Rotor speed',1,'Log speed',1);
    c('PMSM dq',3,'Log torque',1);
catch ME
    warning('evBuildSimulinkModel:wiring', ...
        'Automatic wiring incomplete (%s). Connect the remaining feedback paths in the canvas.', ME.message);
end

Simulink.BlockDiagram.arrangeSystem(mdl);
save_system(mdl, fullfile(evProjectRoot,'models',[mdl '.slx']));
fprintf('Model "%s" built and saved under models/.\n', mdl);
end

% =========================================================================
function setMatlabFcn(mdl, blk, code)
S = sfroot();
b = S.find('-isa','Stateflow.EMChart','Path',[mdl '/' blk]);
if ~isempty(b), b.Script = code; end
end

function s = pmsmCode(mot)
% Machine parameters are baked in at build time, so rebuilding the model after
% a re-size automatically re-parameterises the plant.
s = strjoin({ ...
'function [did, diq, Te] = fcn(vd, vq, id, iq, we)'
'%#codegen'
'% PMSM in the rotor dq reference frame.'
sprintf('Rs = %.6g; Ld = %.6g; Lq = %.6g; lam = %.6g; p = %d;', ...
        mot.Rs_ohm, mot.Ld_H, mot.Lq_H, mot.lambda_m_Wb, mot.polePairs)
'did = (vd - Rs*id + we*Lq*iq)/Ld;'
'diq = (vq - Rs*iq - we*(Ld*id + lam))/Lq;'
'Te  = 1.5*p*(lam*iq + (Ld - Lq)*id*iq);'
}, newline);
end

function s = inverterCode(mot)
s = strjoin({ ...
'function [vd, vq] = fcn(vd_ref, vq_ref)'
'%#codegen'
'% Average-value inverter: circular voltage limit of the SVPWM linear range.'
sprintf('Vmax = %.6g;', mot.Vmax_V)
'vmag = sqrt(vd_ref^2 + vq_ref^2);'
'if vmag > Vmax && vmag > 0'
'    k = Vmax/vmag;'
'else'
'    k = 1;'
'end'
'vd = k*vd_ref;'
'vq = k*vq_ref;'
}, newline);
end

function s = roadLoadCode(mot)
v = mot.req.vehicle;
s = strjoin({ ...
'function Tload = fcn(wm)'
'%#codegen'
'% Aerodynamic + rolling + grade load reflected to the motor shaft.'
sprintf('m = %.6g; Cd = %.6g; Af = %.6g; Crr = %.6g; rho = %.6g; g = %.6g;', ...
        v.m, v.Cd, v.Af, v.Crr, v.rho, v.g)
sprintf('rw = %.6g; gr = %.6g; eta = %.6g; grade = 0;  %% set grade [%%] for hill tests', ...
        v.rw, v.gr, v.eta_dl)
'vveh = abs(wm)*rw/gr;'
'th = atan(grade/100);'
'F = 0.5*rho*Cd*Af*vveh^2 + Crr*m*g*cos(th) + m*g*sin(th);'
'Tload = sign(wm)*F*rw/(gr*eta);'
}, newline);
end

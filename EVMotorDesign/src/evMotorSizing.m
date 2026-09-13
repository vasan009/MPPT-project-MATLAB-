function mot = evMotorSizing(req, opt)
%EVMOTORSIZING  Electromagnetic sizing of a traction machine (1 kW - 50 kW).
%
%   mot = evMotorSizing(req) sizes a machine against the requirements returned
%   by evVehicleRequirements. mot = evMotorSizing(req, opt) overrides any of
%   the design choices listed below.
%
%   Method
%   ------
%   1. The cooling class fixes the rms electric loading A and the slot current
%      density J; the machine type fixes the airgap flux density B. The
%      tangential shear stress follows from those loadings,
%           sigma = ksig * kw * A * B / sqrt(2),
%      so the loadings and the shear stress are consistent by construction
%      rather than chosen independently.
%   2. The rotor volume comes from T = 2*sigma*V_rotor and the aspect ratio
%      splits it into a diameter and a stack length. The pole count targets an
%      electrical frequency near 150 Hz at the corner point, and the slot count
%      is capped so the tooth stays manufacturable.
%   3. The stator current follows from the electric loading, not from the
%      torque demand, so torque is an output of the geometry and is (to first
%      order) independent of the turn count. Turns then trade current against
%      voltage, which is what sets the corner speed.
%   4. The winding is chosen by search: among all combinations of parallel
%      paths and turns per coil, the design keeps the highest turn count - the
%      lowest-current, lowest-loss winding - whose torque-speed envelope still
%      covers every requirement point (top speed, gradeability, grade start and
%      acceleration). If no winding works, the DC-link voltage is escalated one
%      standard level at a time and the search is repeated.
%   5. Because the shear-stress estimate is only a starting guess, the rotor
%      volume is then corrected against the torque the design actually produces
%      and steps 2-4 are repeated until the two agree within 5 %.
%
%   opt fields (all optional):
%     type     'IPM' (default) | 'SPM' | 'IM' | 'SynRM'
%     cooling  'natural' | 'forced-air' (default) | 'water'
%     p        pole pairs                  q       slots/pole/phase
%     Vdc      DC-link voltage [V]         kSplit  bore/outer diameter ratio
%     aspect   stack length / rotor diameter (default 1.0)
%     Bg       airgap flux density [T]     Ac      electric loading [A/m rms]
%     Jrms     slot current density [A/mm^2]       kfill   slot fill factor
%     saliency Lq/Ld target                escalateVdc  true (default) | false
%
%   The result is an engineering first pass meant to seed an FEA study and the
%   Simulink model - it is not a substitute for either. See docs/ for the
%   assumptions and their limits.
%
%   See also EVVEHICLEREQUIREMENTS, EVPMSMPARAMETERS, EVOPERATINGENVELOPE.

arguments
    req struct
    opt struct = struct()
end

Tp = req.T_peak_Nm;
nb = req.n_base_rpm;

% ---- design choices ------------------------------------------------------
d.type    = 'IPM';
d.cooling = 'forced-air';
d.aspect  = 1.0;
d.kfill   = 0.42;
d.kw      = 0.955;
d.Qmax    = 60;
d.escalateVdc = true;
d.p       = max(2, min(8, round(9000/max(nb,600))));   % ~150 Hz at the corner
opt = fillDefaults(opt, d);
opt = fillDefaults(opt, struct('q', max(1, floor(opt.Qmax/(6*opt.p)))));

switch lower(opt.cooling)
    case 'natural',    Acd = 18e3; Jd = 4.5;
    case 'forced-air', Acd = 30e3; Jd = 7.0;
    case 'water',      Acd = 45e3; Jd = 12.0;
    otherwise, error('evMotorSizing:cooling','Unknown cooling "%s".',opt.cooling);
end
% Airgap flux density, split ratio, saliency and the effective-airgap factor of
% the high-permeance axis. The d axis is always the LOW-permeance axis (the PM
% convention), so a reluctance machine is entered with its easy axis as q.
switch upper(opt.type)
    case 'IPM',   Bgd = 0.85; kspd = 0.62; sald = 2.5; kgq = 1.00; ksig = 1.00;
    case 'SPM',   Bgd = 0.90; kspd = 0.64; sald = 1.0; kgq = 5.00; ksig = 1.00;
    case 'IM',    Bgd = 0.75; kspd = 0.60; sald = 1.0; kgq = 1.10; ksig = 0.80;
    case 'SYNRM', Bgd = 0.70; kspd = 0.58; sald = 5.0; kgq = 1.05; ksig = 0.90;
    otherwise, error('evMotorSizing:type','Unknown machine type "%s".',opt.type);
end
opt = fillDefaults(opt, struct('Bg',Bgd,'Ac',Acd,'Jrms',Jd,'kSplit',kspd, ...
                               'saliency',sald));
opt.kgap_q = kgq;
opt.kgap_d = kgq*opt.saliency;

% ---- voltage ladder ------------------------------------------------------
ladder = [48 72 96 144 350 400 600 800];
opt = fillDefaults(opt, struct('Vdc', pickVdc(req.P_peak_W)));
if opt.escalateVdc
    tryVdc = ladder(ladder >= opt.Vdc);
    if isempty(tryVdc), tryVdc = opt.Vdc; end
else
    tryVdc = opt.Vdc;
end

% ---- requirement points the envelope has to cover ------------------------
pts = [ req.topSpeed.T_mot   req.topSpeed.n_mot
        req.grade.T_mot      req.grade.n_mot
        req.gradeStart.T_mot 10
        req.accel.T_mot      req.accel.n_mot ];

% ---- 2-5. sizing loop ----------------------------------------------------
sigma0 = ksig*opt.kw*opt.Ac*opt.Bg/sqrt(2);
Vrot   = Tp/(2*sigma0);
mot = []; lastGood = []; lastVrot = Vrot;

for iter = 1:6
    geo = geometry(opt, Vrot, req);
    cand = searchWinding(geo, opt, tryVdc, pts);
    if isempty(cand)
        if ~isempty(lastGood), mot = lastGood; Vrot = lastVrot; end
        break
    end
    lastGood = cand; lastVrot = Vrot; mot = cand;
    Tmax = evMaxTorqueAtSpeed(cand, 10);
    if abs(Tmax - Tp)/Tp < 0.05, break, end
    Vrot = Vrot*(Tp/Tmax)^0.7;            % damped correction of the volume
end

if isempty(mot)
    error('evMotorSizing:infeasible', ...
        ['No feasible design: the requirement points cannot be covered up to ' ...
         '%g V DC. Lower the top speed or the gear ratio, raise the pole ' ...
         'count, or allow a higher DC-link voltage.'], max(tryVdc));
end

% ---- derived outputs -----------------------------------------------------
mot.shearStress_Pa   = Tp/(2*(pi/4*mot.D_rotor_m^2*mot.L_stack_m));
mot.Kt_Nm_per_Apk    = 1.5*mot.polePairs*mot.lambda_m_Wb;
mot.Ke_Vs_per_rad    = mot.polePairs*mot.lambda_m_Wb;
mot.bemf_LL_pk_at_nmax = sqrt(3)*mot.Ke_Vs_per_rad*req.n_max_rpm*pi/30;
mot.Ich_A            = mot.lambda_m_Wb/mot.Ld_H;      % characteristic current
mot.fieldWeakeningRatio = mot.I_peak_A/max(mot.Ich_A, eps);
mot.I_cont_rms_A     = mot.I_rms_A*req.T_cont_Nm/req.T_peak_Nm;
mot.Icont_A          = mot.I_cont_rms_A*sqrt(2);
mot.inverter_kVA     = 3*mot.Vmax_V/sqrt(2)*mot.I_rms_A/1e3;
mot.torqueDensity_Nm_per_kg = Tp/mot.mass_total_kg;
mot.powerDensity_kW_per_kg  = req.P_peak_W/1e3/mot.mass_total_kg;
mot.checks = sizingChecks(mot, pts);
end

% =========================================================================
function geo = geometry(opt, Vrot, req)
Drot = (4*Vrot/(pi*opt.aspect))^(1/3);
Lstk = opt.aspect*Drot;
g    = max(0.5e-3, 0.003*Drot + 0.3e-3);
Dsi  = Drot + 2*g;

geo = opt;
geo.req = req;
geo.D_rotor_m = Drot;  geo.D_bore_m = Dsi;  geo.D_outer_m = Dsi/opt.kSplit;
geo.L_stack_m = Lstk;  geo.airgap_m = g;
geo.slots     = max(6, round(2*opt.p*3*opt.q));
geo.polePairs = opt.p;
geo.f_base_Hz = opt.p*req.n_base_rpm/60;
geo.f_max_Hz  = opt.p*req.n_max_rpm/60;
geo.fluxPerPole_Wb = opt.Bg*(pi*Dsi*Lstk)/(2*opt.p);
end

function best = searchWinding(geo, opt, tryVdc, pts)
%SEARCHWINDING  Highest turn count whose envelope covers every requirement.
best = [];
Q = geo.slots;
for Vdc = tryVdc
    geo.Vdc    = Vdc;
    geo.Vmax_V = Vdc/sqrt(3);               % peak phase, SVPWM linear range
    bestN = 0;
    for a = divisorsOf(2*opt.p)
        for Ncoil = 1:80
            Nph = Ncoil*Q/(2*a);
            if mod(Nph,1) ~= 0 || Nph < 1 || Nph <= bestN, continue, end
            cand = geo;
            cand.parallelPaths = a;
            cand.turnsPerCoil  = Ncoil;
            cand.turnsPerPhase = Nph;
            cand = evPMSMParameters(cand);
            if coversRequirements(cand, pts)
                bestN = Nph; best = cand;
            end
        end
    end
    if ~isempty(best), return, end
end
end

function tf = coversRequirements(mot, pts)
tf = true;
for k = 1:size(pts,1)
    if evMaxTorqueAtSpeed(mot, max(pts(k,2),1), 120) < 0.999*pts(k,1)
        tf = false; return
    end
end
end

function V = pickVdc(P)
if     P < 3e3,  V = 48;
elseif P < 8e3,  V = 72;
elseif P < 20e3, V = 96;
elseif P < 35e3, V = 350;
else,            V = 400;
end
end

function dv = divisorsOf(n)
dv = 1:n; dv = dv(mod(n,dv) == 0);
end

function s = fillDefaults(s, d)
f = fieldnames(d);
for k = 1:numel(f)
    if ~isfield(s,f{k}) || isempty(s.(f{k})), s.(f{k}) = d.(f{k}); end
end
end

function c = sizingChecks(m, pts)
env = evOperatingEnvelope(m, 150);
T_at_nmax = interp1(env.n_rpm, env.T_max_Nm, m.req.n_max_rpm, 'linear', 0);

c.torqueMeetsRequirement = evMaxTorqueAtSpeed(m, 10) >= 0.95*m.req.T_peak_Nm;
c.requirementPointsOK    = coversRequirements(m, pts);
c.topSpeedTorqueOK       = T_at_nmax >= m.req.topSpeed.T_mot;
c.currentDensityOK       = m.J_rms_Apmm2 <= 15;
c.slotFitsWindow         = m.slotHeight_m <= m.slotHeightAvail_m;
c.toothWidthOK           = m.toothWidth_m >= 2.5e-3;
c.airgapFluxOK           = m.Bg <= 1.0;
c.electricalFreqOK       = m.f_max_Hz <= 1200;
c.aspectRatioOK          = m.L_stack_m/m.D_rotor_m >= 0.4 && ...
                           m.L_stack_m/m.D_rotor_m <= 2.5;

% Informative, not fatal: a machine whose characteristic current is well above
% the inverter current cannot be flux weakened deeply, so its corner point is
% pushed towards maximum speed and it over-delivers power.
c.wideFieldWeakening = m.fieldWeakeningRatio >= 0.8;
c.powerWellMatched   = env.P_peak_W <= 1.5*m.req.P_peak_W;

fatal = {'torqueMeetsRequirement','requirementPointsOK','topSpeedTorqueOK', ...
         'currentDensityOK','slotFitsWindow','toothWidthOK','airgapFluxOK', ...
         'electricalFreqOK','aspectRatioOK'};
c.allPass = all(cellfun(@(x) c.(x), fatal));
c.T_at_nmax_Nm  = T_at_nmax;
c.n_base_rpm    = env.n_base_rpm;
c.P_capability_W = env.P_peak_W;
end

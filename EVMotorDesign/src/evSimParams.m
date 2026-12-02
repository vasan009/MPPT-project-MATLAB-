function P = evSimParams(mot, map)
%EVSIMPARAMS  Simulation parameter set + control gains + MTPA/FW lookup tables.
%
%   P = evSimParams(mot) returns every quantity the Simulink model needs:
%   machine parameters, inverter limits, vehicle inertia reflected to the
%   shaft, PI gains from the bandwidth targets, and the 2-D current-allocation
%   tables (id, iq) = f(torque demand, mechanical speed).

arguments
    mot struct
    map struct = evEfficiencyMap(mot, 60, 60)
end
env = map.env;
veh = mot.req.vehicle;

% ---- machine -------------------------------------------------------------
P.Rs = mot.Rs_ohm;  P.Ld = mot.Ld_H;  P.Lq = mot.Lq_H;
P.lam = mot.lambda_m_Wb; P.p = mot.polePairs;
P.Vdc = mot.Vdc;    P.Vmax = mot.Vmax_V;  P.Imax = mot.Imax_A;
P.T_peak = mot.req.T_peak_Nm;
P.wm_max = mot.req.n_max_rpm*pi/30;

% ---- mechanical: rotor + vehicle mass reflected to the shaft ------------
P.J_rotor = mot.J_kgm2;
P.J_veh   = veh.lambda_rot*veh.m*(veh.rw/veh.gr)^2;
P.Jtot    = P.J_rotor + P.J_veh;
P.B_visc  = mot.B_visc_Nms;

% ---- control gains -------------------------------------------------------
fc_i = min(1500, mot.f_max_Hz*2);          % current loop bandwidth [Hz]
wc_i = 2*pi*fc_i;
P.Kp_d = wc_i*P.Ld;  P.Ki_d = wc_i*P.Rs;   % internal model control
P.Kp_q = wc_i*P.Lq;  P.Ki_q = wc_i*P.Rs;
wc_w   = wc_i/20;                          % speed loop, decade separation
P.Kp_w = wc_w*P.Jtot;
P.Ki_w = wc_w^2*P.Jtot/4;
P.Ts_current = 1/(10*fc_i);
P.fsw = max(8e3, 10*mot.f_max_Hz);         % switching frequency [Hz]

% ---- lookup tables -------------------------------------------------------
P.wm_bp = env.n_rpm(:).'*pi/30;
P.T_env = env.T_max_Nm(:).';
P.Tbp   = map.T_Nm(:).';
ID = map.id_A; IQ = map.iq_A;
% fill the infeasible region by holding the last feasible row
for j = 1:size(ID,2)
    col = ID(:,j); good = find(~isnan(col), 1, 'last');
    if ~isempty(good), col(good+1:end) = col(good); end
    ID(:,j) = fillna(col);
    colq = IQ(:,j); goodq = find(~isnan(colq),1,'last');
    if ~isempty(goodq), colq(goodq+1:end) = colq(goodq); end
    IQ(:,j) = fillna(colq);
end
P.ID_LUT = ID;  P.IQ_LUT = IQ;

% ---- reference cycle -----------------------------------------------------
P.wm_ref_time = (0:1:20).';
P.wm_ref_data = P.wm_max*[0 .2 .4 .6 .8 1 1 1 .8 .6 .6 .6 .8 1 1 .8 .5 .3 .1 0 0].';
end

function v = fillna(v)
bad = isnan(v);
if all(bad), v(:) = 0; return, end
idx = find(~bad);
v(bad) = interp1(idx, v(idx), find(bad), 'nearest', 'extrap');
end

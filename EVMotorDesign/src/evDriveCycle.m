function res = evDriveCycle(mot, cycleName, map)
%EVDRIVECYCLE  Energy consumption and duty over a standard-shaped drive cycle.
%
%   res = evDriveCycle(mot) runs the synthetic urban cycle.
%   res = evDriveCycle(mot, name) with name 'urban' | 'suburban' | 'highway'.
%
%   The cycles are representative trapezoidal approximations of WLTC class 1-3
%   phases, scaled to the vehicle's top speed. They exercise the motor model
%   over a realistic duty so that the RMS torque and the cycle-average
%   efficiency can be compared against the S1 rating.

arguments
    mot struct
    cycleName (1,:) char = 'urban'
    map struct = evEfficiencyMap(mot)
end
veh = mot.req.vehicle;

[t, v] = cycleProfile(cycleName, veh.vmax);           % s, km/h
dt = t(2)-t(1);
vms = v/3.6;
acc = [diff(vms)/dt; 0];

F = 0.5*veh.rho*veh.Cd*veh.Af*vms.^2 + veh.Crr*veh.m*veh.g*(vms>0.1) ...
    + veh.lambda_rot*veh.m*acc;
Tm = F*veh.rw./(veh.gr) ./ ternaryVec(F>=0, veh.eta_dl, 1/veh.eta_dl);
nm = vms/veh.rw*veh.gr*30/pi;

% clip to the envelope
Tlim = interp1(map.env.n_rpm, map.env.T_max_Nm, min(nm, max(map.env.n_rpm)), 'linear','extrap');
Tm = max(min(Tm, Tlim), -Tlim);

eta = interp2(map.N, map.TT, map.eta, min(nm,max(map.n_rpm)), abs(Tm), 'linear', NaN);
eta(isnan(eta)) = 0.85;
Pmech = Tm.*nm*pi/30;
Pelec = Pmech./eta.*(Pmech>=0) + Pmech.*eta.*(Pmech<0)*0.9;   % 90 % regen recovery

res.cycle = cycleName;
res.t = t; res.v_kmh = v; res.n_rpm = nm; res.T_Nm = Tm;
res.eta = eta; res.P_mech_W = Pmech; res.P_elec_W = Pelec;
res.distance_km = trapz(t, vms)/1000;
res.energy_Wh   = trapz(t, Pelec)/3600;
res.consumption_Wh_per_km = res.energy_Wh/max(res.distance_km,eps);
res.T_rms_Nm = sqrt(mean(Tm.^2));
res.T_rms_vs_S1 = res.T_rms_Nm/mot.req.T_cont_Nm;
res.eta_cycle = trapz(t, max(Pmech,0))/max(trapz(t, max(Pelec,0)),eps);
res.thermallyOK = res.T_rms_vs_S1 <= 1.0;
end

function [t, v] = cycleProfile(name, vmax)
switch lower(name)
    case 'urban',    seg = [0 0; 15 30; 40 30; 55 0; 65 0; 80 45; 110 45; 125 0; 135 0];
    case 'suburban', seg = [0 0; 25 60; 90 60; 105 35; 140 35; 165 70; 220 70; 240 0];
    case 'highway',  seg = [0 0; 35 90; 60 100; 250 100; 275 80; 320 95; 360 0];
    otherwise, error('evDriveCycle:cycle','Unknown cycle "%s".', name);
end
seg(:,2) = min(seg(:,2), vmax);
t = (0:0.1:seg(end,1)).';
v = interp1(seg(:,1), seg(:,2), t, 'pchip');
v = max(v, 0);
end

function y = ternaryVec(c, a, b)
y = c*a + (~c)*b;
end

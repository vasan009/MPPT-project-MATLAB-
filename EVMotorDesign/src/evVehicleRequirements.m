function req = evVehicleRequirements(veh)
%EVVEHICLEREQUIREMENTS  Traction requirements from vehicle-level specification.
%
%   req = evVehicleRequirements(veh) converts a vehicle specification into the
%   traction-motor requirements used to size a machine in the 1 kW - 50 kW band
%   (e-scooter / e-rickshaw / L7e quadricycle / light city EV).
%
%   veh fields (defaults applied by evDefaultVehicle if missing):
%     m         [kg]    kerb + payload mass
%     Cd        [-]     aerodynamic drag coefficient
%     Af        [m^2]   frontal area
%     Crr       [-]     rolling resistance coefficient
%     rho       [kg/m3] air density
%     g         [m/s2]  gravity
%     rw        [m]     loaded wheel radius
%     gr        [-]     total gear ratio (motor rev per wheel rev)
%     eta_dl    [-]     driveline efficiency
%     vmax      [km/h]  top speed requirement
%     vgrade    [km/h]  speed to be held on the gradeability requirement
%     grade     [%]     gradeability requirement
%     t0_60     [s]     0 -> vacc acceleration time requirement
%     vacc      [km/h]  acceleration target speed
%     lambda_rot[-]     rotating-mass factor (1.03..1.10)
%
%   req fields: per-requirement wheel force / motor torque / motor speed /
%   shaft power, plus the governing (worst case) values.
%
%   See also EVMOTORSIZING, EVOPERATINGENVELOPE.

arguments
    veh struct = evDefaultVehicle()
end
veh = evDefaultVehicle(veh);          % fill any missing fields

kmh2ms = 1/3.6;
w2rpm  = 30/pi;

% ---- helper closures -----------------------------------------------------
Fdrag  = @(v) 0.5*veh.rho*veh.Cd*veh.Af*v.^2;
Froll  = @(v,th) veh.Crr*veh.m*veh.g*cos(th);
Fgrad  = @(th)   veh.m*veh.g*sin(th);
% wheel force -> motor torque / speed
T_mot  = @(F)   F*veh.rw/(veh.gr*veh.eta_dl);
w_mot  = @(v)   v/veh.rw*veh.gr;                       % rad/s

% ---- 1. Top speed on level road -----------------------------------------
v1  = veh.vmax*kmh2ms;
F1  = Fdrag(v1) + Froll(v1,0);
req.topSpeed = pack(F1, T_mot(F1), w_mot(v1), v1);

% ---- 2. Gradeability -----------------------------------------------------
th  = atan(veh.grade/100);
v2  = veh.vgrade*kmh2ms;
F2  = Fdrag(v2) + Froll(v2,th) + Fgrad(th);
req.grade = pack(F2, T_mot(F2), w_mot(v2), v2);

% ---- 3. Startup on grade (creep, v ~ 0) ---------------------------------
F3  = Froll(0,th) + Fgrad(th);
req.gradeStart = pack(F3, T_mot(F3), w_mot(0.1), 0.1);

% ---- 4. Acceleration 0 -> vacc ------------------------------------------
% Constant-power approximation with resistive work integrated over the ramp.
vacc = veh.vacc*kmh2ms;
Pkin = veh.lambda_rot*veh.m*vacc^2/(2*veh.t0_60);        % mean kinetic power
Pres = (Fdrag(vacc/sqrt(3)) + Froll(vacc/2,0))*vacc/2;   % mean resistive power
P4   = (Pkin + Pres)/veh.eta_dl;
F4   = P4/max(vacc,eps)*2;                               % force at vacc/2
req.accel = pack(F4, T_mot(F4), w_mot(vacc), vacc);
req.accel.P_shaft = P4;                                  % power is the binding term here

% ---- Governing values ----------------------------------------------------
cases = {'topSpeed','grade','gradeStart','accel'};
Tall  = cellfun(@(c) req.(c).T_mot,   cases);
Pall  = cellfun(@(c) req.(c).P_shaft, cases);
Nall  = cellfun(@(c) req.(c).n_mot,   cases);

[req.T_peak_Nm, iT] = max(Tall);
[req.P_peak_W , iP] = max(Pall);
req.n_max_rpm   = max(Nall);
req.n_base_rpm  = req.P_peak_W/req.T_peak_Nm*(30/pi);    % corner point
req.T_cont_Nm   = 0.45*req.T_peak_Nm;                    % S1 rating rule of thumb
req.P_cont_W    = 0.55*req.P_peak_W;
req.governingTorqueCase = cases{iT};
req.governingPowerCase  = cases{iP};
req.CPSR        = req.n_max_rpm/max(req.n_base_rpm,eps); % constant-power speed ratio
req.vehicle     = veh;

end
% -------------------------------------------------------------------------
function s = pack(F, T, w, v)
s.F_wheel  = F;
s.T_mot    = T;
s.w_mot    = w;
s.n_mot    = w*30/pi;
s.v_ms     = v;
s.v_kmh    = v*3.6;
s.P_shaft  = T*w;
end

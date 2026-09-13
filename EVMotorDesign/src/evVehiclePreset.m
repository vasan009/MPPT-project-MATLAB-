function veh = evVehiclePreset(name)
%EVVEHICLEPRESET  Vehicle presets spanning the 1 kW - 50 kW traction band.
%
%   veh = evVehiclePreset(name) with name one of:
%     'escooter'    ~1-3 kW    L1e electric scooter
%     'erickshaw'   ~4-8 kW    L5e three-wheeler
%     'quadricycle' ~10-15 kW  L7e heavy quadricycle (default)
%     'citycar'     ~30-50 kW  M1 A-segment city car
%
%   evVehiclePreset() with no argument lists the available names.

if nargin == 0
    disp({'escooter','erickshaw','quadricycle','citycar'}'); return
end

switch lower(name)
    case 'escooter'
        veh = struct('name','E-scooter (L1e)','m',180,'Cd',0.9,'Af',0.6, ...
            'Crr',0.014,'rw',0.23,'gr',4.5,'vmax',60,'vgrade',15,'grade',15, ...
            't0_60',7,'vacc',40,'eta_dl',0.93);
    case 'erickshaw'
        veh = struct('name','E-rickshaw (L5e)','m',750,'Cd',1.1,'Af',2.2, ...
            'Crr',0.016,'rw',0.30,'gr',9.0,'vmax',50,'vgrade',12,'grade',18, ...
            't0_60',12,'vacc',35,'eta_dl',0.92);
    case 'quadricycle'
        veh = evDefaultVehicle();
    case 'citycar'
        veh = struct('name','City car (M1, A-segment)','m',1250,'Cd',0.30,'Af',2.2, ...
            'Crr',0.010,'rw',0.30,'gr',8.5,'vmax',140,'vgrade',60,'grade',20, ...
            't0_60',9,'vacc',80,'eta_dl',0.96);
    otherwise
        error('evVehiclePreset:unknown','Unknown preset "%s".',name);
end
veh = evDefaultVehicle(veh);
end

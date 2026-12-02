function veh = evDefaultVehicle(veh)
%EVDEFAULTVEHICLE  Default light-EV specification; fills missing fields.
%
%   veh = evDefaultVehicle()      returns the reference L7e quadricycle.
%   veh = evDefaultVehicle(veh)   fills only the fields that are absent.
%
%   Presets are available through evVehiclePreset.

if nargin == 0 || isempty(veh), veh = struct(); end

d = struct( ...
    'name'      , 'Reference light EV (L7e)', ...
    'm'         , 650   , ...   % kg, kerb + 2 occupants
    'Cd'        , 0.36  , ...
    'Af'        , 1.9   , ...   % m^2
    'Crr'       , 0.012 , ...
    'rho'       , 1.225 , ...   % kg/m^3
    'g'         , 9.81  , ...
    'rw'        , 0.28  , ...   % m
    'gr'        , 7.5   , ...   % single-speed reduction
    'eta_dl'    , 0.95  , ...
    'vmax'      , 90    , ...   % km/h
    'vgrade'    , 30    , ...   % km/h
    'grade'     , 20    , ...   % %
    't0_60'     , 9     , ...   % s
    'vacc'      , 50    , ...   % km/h
    'lambda_rot', 1.06  );

f = fieldnames(d);
for k = 1:numel(f)
    if ~isfield(veh, f{k}) || isempty(veh.(f{k}))
        veh.(f{k}) = d.(f{k});
    end
end
end

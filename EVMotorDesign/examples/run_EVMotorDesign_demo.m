%% EV traction motor design demo - 1 kW to 50 kW
% Sizes a machine for each vehicle class, prints the requirements and design
% report, and plots the full characteristic set for the reference vehicle.
%
%   >> run_EVMotorDesign_demo

evAddPaths();

%% 1. Single design, full characteristics
veh = evVehiclePreset('quadricycle');
req = evVehicleRequirements(veh);
mot = evMotorSizing(req, struct('type','IPM','cooling','forced-air','Vdc',96));
map = evEfficiencyMap(mot);

evDesignReport(mot, map, 'print');
evPlotCharacteristics(mot, map);

%% 2. Sweep the whole 1 - 50 kW band
presets = {'escooter','erickshaw','quadricycle','citycar'};
T = table('Size',[numel(presets) 8], ...
    'VariableTypes',repmat({'double'},1,8), ...
    'VariableNames',{'P_peak_kW','T_peak_Nm','n_max_rpm','CPSR', ...
                     'mass_kg','Nm_per_kg','kW_per_kg','eta_peak_pct'}, ...
    'RowNames',presets);

for k = 1:numel(presets)
    r = evVehicleRequirements(evVehiclePreset(presets{k}));
    m = evMotorSizing(r);
    e = evEfficiencyMap(m, 60, 60);
    T{presets{k},:} = [r.P_peak_W/1e3, r.T_peak_Nm, r.n_max_rpm, r.CPSR, ...
                       m.mass_total_kg, m.torqueDensity_Nm_per_kg, ...
                       m.powerDensity_kW_per_kg, 100*e.eta_max];
end
disp('--- Design sweep across the traction band ---'); disp(T);

%% 3. Drive-cycle duty check
for c = {'urban','suburban','highway'}
    res = evDriveCycle(mot, c{1}, map);
    fprintf('%-9s : %5.1f Wh/km | T_rms %5.1f Nm (%3.0f %% of S1) | cycle eff %.1f %%\n', ...
        c{1}, res.consumption_Wh_per_km, res.T_rms_Nm, 100*res.T_rms_vs_S1, 100*res.eta_cycle);
end

%% 4. Build the Simulink drive model (requires Simulink)
try
    evBuildSimulinkModel(mot);
catch ME
    fprintf('Simulink model not built: %s\n', ME.message);
end

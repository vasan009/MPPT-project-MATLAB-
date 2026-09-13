%% Machine-type trade study for a fixed EV requirement
% Compares IPM, SPM, induction and synchronous reluctance machines against the
% same vehicle requirement, on the metrics that matter for traction.

evAddPaths();
req = evVehicleRequirements(evVehiclePreset('citycar'));
types = {'IPM','SPM','IM','SynRM'};

figure('Color','w','Name','Machine type comparison','Position',[100 100 1200 500]);
tl = tiledlayout(1,2,'TileSpacing','compact');

rows = cell(numel(types),1);
for k = 1:numel(types)
    m = evMotorSizing(req, struct('type',types{k},'cooling','water'));
    e = evEfficiencyMap(m, 80, 80);
    rows{k} = [m.mass_total_kg, m.torqueDensity_Nm_per_kg, m.saliencyRatio, ...
               m.fieldWeakeningRatio, 100*e.eta_max, m.mass_magnet_kg];
    nexttile(1); hold on; plot(e.env.n_rpm, e.env.T_max_Nm,'LineWidth',1.6);
    nexttile(2); hold on; plot(e.env.n_rpm, e.env.P_max_W/1e3,'LineWidth',1.6);
end
nexttile(1); xlabel('Speed [rpm]'); ylabel('Torque [Nm]'); legend(types); grid on;
title('Torque envelope');
nexttile(2); xlabel('Speed [rpm]'); ylabel('Power [kW]'); legend(types); grid on;
title('Power envelope');
title(tl, sprintf('%.0f kW / %.0f Nm requirement, water cooled', ...
    req.P_peak_W/1e3, req.T_peak_Nm));

Tcmp = array2table(vertcat(rows{:}), 'RowNames', types, ...
    'VariableNames', {'mass_kg','Nm_per_kg','saliency','Imax_over_Ich', ...
                      'eta_peak_pct','magnet_kg'});
disp(Tcmp);

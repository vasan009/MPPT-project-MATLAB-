function fig = evPlotCharacteristics(mot, map)
%EVPLOTCHARACTERISTICS  All EV-relevant characteristics of the designed motor.
%
%   fig = evPlotCharacteristics(mot) computes the efficiency map and plots the
%   full characteristic set on one tiled figure:
%     1  torque-speed and power-speed envelope (MTPA / FW / MTPV regions)
%     2  efficiency map with the envelope overlaid
%     3  loss breakdown versus speed at the continuous torque
%     4  dq current trajectory on the current-limit circle and voltage ellipses
%     5  torque versus current (Kt linearity, reluctance contribution)
%     6  back-EMF and terminal voltage versus speed
%     7  power factor and phase current versus speed
%     8  road-load match: vehicle tractive effort versus motor capability
%
%   fig = evPlotCharacteristics(mot, map) reuses a precomputed map.

arguments
    mot struct
    map struct = evEfficiencyMap(mot)
end
env = map.env;

fig = figure('Name', sprintf('EV traction motor characteristics - %s %.1f kW', ...
    mot.type, mot.req.P_peak_W/1e3), 'Color','w', 'Position',[60 40 1500 950]);
t = tiledlayout(fig, 3, 3, 'TileSpacing','compact', 'Padding','compact');
title(t, sprintf('%s, %d pole pairs, %g V DC link, %s cooled - %.1f kW peak / %.1f Nm', ...
    mot.type, mot.polePairs, mot.Vdc, mot.cooling, mot.req.P_peak_W/1e3, mot.req.T_peak_Nm));

% --- 1 envelope -----------------------------------------------------------
ax = nexttile(t); yyaxis(ax,'left');
plot(ax, env.n_rpm, env.T_max_Nm, 'LineWidth',1.8); hold(ax,'on');
yline(ax, mot.req.T_cont_Nm, '--', 'Continuous');
ylabel(ax,'Torque [Nm]');
yyaxis(ax,'right'); plot(ax, env.n_rpm, env.P_max_W/1e3, 'LineWidth',1.8);
ylabel(ax,'Power [kW]'); xlabel(ax,'Speed [rpm]');
xline(ax, env.n_base_rpm, ':k');
title(ax, sprintf('Envelope (base %.0f rpm, CPSR %.1f)', env.n_base_rpm, env.CPSR));
grid(ax,'on');

% --- 2 efficiency map -----------------------------------------------------
ax = nexttile(t);
lv = [70 80 85 88 90 92 93 94 95 96 97];
contourf(ax, map.N, map.TT, 100*map.eta, lv, 'ShowText','on'); hold(ax,'on');
plot(ax, env.n_rpm, env.T_max_Nm, 'k', 'LineWidth',2);
plot(ax, map.n_best_rpm, map.T_best_Nm, 'rp', 'MarkerFaceColor','r','MarkerSize',12);
colormap(ax, parula); cb = colorbar(ax); cb.Label.String = 'Efficiency [%]';
xlabel(ax,'Speed [rpm]'); ylabel(ax,'Torque [Nm]');
title(ax, sprintf('Efficiency map (peak %.1f %%)', 100*map.eta_max)); grid(ax,'on');

% --- 3 loss breakdown -----------------------------------------------------
ax = nexttile(t);
[~, iT] = min(abs(map.T_Nm - mot.req.T_cont_Nm));
L = [map.Pcu(iT,:); map.Pfe(iT,:); map.Pmech(iT,:); map.Pstray(iT,:)].';
L(isnan(L)) = 0;
area(ax, map.n_rpm, L); xlabel(ax,'Speed [rpm]'); ylabel(ax,'Loss [W]');
legend(ax, {'Copper','Iron','Friction + windage','Stray'}, 'Location','northwest');
title(ax, sprintf('Loss split at T = %.1f Nm (S1)', map.T_Nm(iT))); grid(ax,'on');

% --- 4 dq trajectory ------------------------------------------------------
ax = nexttile(t);
th = linspace(0,2*pi,361);
plot(ax, mot.Imax_A*cos(th), mot.Imax_A*sin(th), 'k--'); hold(ax,'on');
for nn = [0.5 1 2 3]*env.n_base_rpm
    w = mot.polePairs*nn*pi/30;
    idc = (-mot.lambda_m_Wb + (mot.Vmax_V/w)*cos(th))/mot.Ld_H;
    iqc = (mot.Vmax_V/w)*sin(th)/mot.Lq_H;
    plot(ax, idc, iqc, ':', 'DisplayName', sprintf('%.0f rpm', nn));
end
plot(ax, env.id_A, env.iq_A, 'r', 'LineWidth',2);
plot(ax, -mot.Ich_A, 0, 'bs', 'MarkerFaceColor','b');
xlabel(ax,'i_d [A]'); ylabel(ax,'i_q [A]');
axis(ax, [-1.3*mot.Imax_A 0.2*mot.Imax_A -0.1*mot.Imax_A 1.3*mot.Imax_A]);
title(ax,'Current-limit circle, voltage ellipses, operating locus'); grid(ax,'on');

% --- 5 torque vs current --------------------------------------------------
ax = nexttile(t);
is = linspace(0, mot.Imax_A, 200);
dL = mot.Lq_H - mot.Ld_H;
idl = (mot.lambda_m_Wb - sqrt(mot.lambda_m_Wb^2 + 8*dL^2*is.^2))/(4*max(dL,eps));
idl = max(min(idl,0), -is); iql = sqrt(max(is.^2-idl.^2,0));
Tpm  = 1.5*mot.polePairs*mot.lambda_m_Wb*iql;
Trel = 1.5*mot.polePairs*(mot.Ld_H-mot.Lq_H)*idl.*iql;
plot(ax, is, Tpm, '--', is, Trel, '-.', is, Tpm+Trel, 'LineWidth',1.6);
legend(ax, {'PM torque','Reluctance torque','Total (MTPA)'}, 'Location','northwest');
xlabel(ax,'Stator current |i_s| [A]'); ylabel(ax,'Torque [Nm]');
title(ax, sprintf('Torque vs current (K_t = %.3f Nm/A_{pk})', mot.Kt_Nm_per_Apk));
grid(ax,'on');

% --- 6 voltage vs speed ---------------------------------------------------
ax = nexttile(t);
bemf = sqrt(3)*mot.polePairs*mot.lambda_m_Wb*env.n_rpm*pi/30;
plot(ax, env.n_rpm, bemf, '--', env.n_rpm, sqrt(3)*env.Vph_V, 'LineWidth',1.6);
yline(ax, sqrt(3)*mot.Vmax_V, ':k', 'Inverter limit');
xlabel(ax,'Speed [rpm]'); ylabel(ax,'Line-line peak voltage [V]');
legend(ax, {'Open-circuit back-EMF','Terminal voltage'}, 'Location','northwest');
title(ax,'Voltage headroom'); grid(ax,'on');

% --- 7 current and power factor ------------------------------------------
ax = nexttile(t); yyaxis(ax,'left');
plot(ax, env.n_rpm, env.Is_A/sqrt(2), 'LineWidth',1.6); ylabel(ax,'Phase current [A rms]');
yyaxis(ax,'right'); plot(ax, env.n_rpm, abs(env.pf), 'LineWidth',1.6);
ylabel(ax,'Power factor [-]'); ylim(ax,[0 1]); xlabel(ax,'Speed [rpm]');
title(ax,'Current and power factor at the envelope'); grid(ax,'on');

% --- 8 road-load match ----------------------------------------------------
ax = nexttile(t);
veh = mot.req.vehicle;
v = linspace(0, veh.vmax*1.05, 200)/3.6;
grades = [0 5 10 20];
hold(ax,'on');
for gp = grades
    thg = atan(gp/100);
    F = 0.5*veh.rho*veh.Cd*veh.Af*v.^2 + veh.Crr*veh.m*veh.g*cos(thg) + veh.m*veh.g*sin(thg);
    plot(ax, v*3.6, F, '--', 'DisplayName', sprintf('%d %% grade', gp));
end
vmot = env.n_rpm*pi/30*veh.rw/veh.gr*3.6;
Ftr  = env.T_max_Nm*veh.gr*veh.eta_dl/veh.rw;
plot(ax, vmot, Ftr, 'k', 'LineWidth',2, 'DisplayName','Motor peak');
plot(ax, vmot, Ftr*mot.req.T_cont_Nm/mot.req.T_peak_Nm, 'k:', 'LineWidth',1.5, ...
    'DisplayName','Motor continuous');
xlim(ax,[0 veh.vmax*1.1]); xlabel(ax,'Vehicle speed [km/h]'); ylabel(ax,'Tractive force [N]');
legend(ax,'Location','northeast'); title(ax,'Road load vs traction capability'); grid(ax,'on');

% --- 9 design summary text -----------------------------------------------
ax = nexttile(t); axis(ax,'off');
txt = evDesignReport(mot, map, 'text');
text(ax, 0, 1, txt, 'VerticalAlignment','top', 'FontName','Consolas', 'FontSize',8, ...
    'Interpreter','none');
title(ax,'Design summary');
end

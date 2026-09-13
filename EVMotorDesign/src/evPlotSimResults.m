function fig = evPlotSimResults(out, mot)
%EVPLOTSIMRESULTS  Plot the results of a run of the Simulink traction drive.
%
%   fig = evPlotSimResults(out, mot) takes the output of sim() on the model
%   built by evBuildSimulinkModel and plots speed tracking, torque, the dq
%   currents and the operating points visited, overlaid on the analytical
%   envelope so the simulation can be checked against the design.

arguments
    out
    mot struct
end

[t, wm] = getSignal(out, 'wm');
[~, Te] = getSignal(out, 'Te');
[~, idq] = getSignal(out, 'idq');

n = wm*30/pi;
env = evOperatingEnvelope(mot);

fig = figure('Name','EV traction drive simulation','Color','w', ...
    'Position',[80 80 1200 760]);
tl = tiledlayout(fig, 2, 2, 'TileSpacing','compact','Padding','compact');
title(tl, sprintf('%s drive, %d pole pairs, %g V DC link', ...
    mot.type, mot.polePairs, mot.Vdc));

ax = nexttile(tl);
plot(ax, t, n, 'LineWidth',1.4); grid(ax,'on');
xlabel(ax,'Time [s]'); ylabel(ax,'Rotor speed [rpm]'); title(ax,'Speed');

ax = nexttile(tl);
plot(ax, t, Te, 'LineWidth',1.2); hold(ax,'on');
yline(ax, mot.req.T_peak_Nm, '--', 'Peak');
yline(ax, mot.req.T_cont_Nm, ':',  'Continuous');
grid(ax,'on'); xlabel(ax,'Time [s]'); ylabel(ax,'Torque [Nm]');
title(ax, sprintf('Torque (rms %.1f Nm)', sqrt(mean(Te.^2))));

ax = nexttile(tl);
if ~isempty(idq) && size(idq,2) >= 2
    plot(ax, t, idq(:,1), t, idq(:,2), 'LineWidth',1.2);
    legend(ax, {'i_d','i_q'}, 'Location','best');
else
    text(ax, 0.5, 0.5, 'no dq current logged', 'HorizontalAlignment','center');
end
grid(ax,'on'); xlabel(ax,'Time [s]'); ylabel(ax,'Current [A]');
title(ax,'dq currents');

ax = nexttile(tl);
plot(ax, env.n_rpm, env.T_max_Nm, 'k', 'LineWidth',2); hold(ax,'on');
plot(ax, n, Te, '.', 'MarkerSize',6);
grid(ax,'on'); xlabel(ax,'Speed [rpm]'); ylabel(ax,'Torque [Nm]');
legend(ax, {'Envelope','Simulated points'}, 'Location','northeast');
title(ax,'Operating points against the design envelope');
end

% -------------------------------------------------------------------------
function [t, y] = getSignal(out, name)
%GETSIGNAL  Fetch a logged signal from sim output, base workspace or struct.
t = []; y = [];
try
    if isa(out,'Simulink.SimulationOutput') && ismember(name, out.who)
        s = out.get(name);
    elseif isstruct(out) && isfield(out, name)
        s = out.(name);
    else
        s = evalin('base', name);
    end
    if isa(s,'timeseries')
        t = s.Time; y = squeeze(s.Data);
    else
        t = s.time;  y = squeeze(s.signals.values);
    end
    if size(y,1) == 1, y = y.'; end
catch
    warning('evPlotSimResults:missing','Signal "%s" was not logged.', name);
end
end

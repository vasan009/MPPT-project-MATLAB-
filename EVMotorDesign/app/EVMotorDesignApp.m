classdef EVMotorDesignApp < matlab.apps.AppBase
%EVMOTORDESIGNAPP  Interactive EV traction motor design and analysis app.
%
%   EVMotorDesignApp opens a UI that takes a vehicle specification, derives the
%   traction requirements, sizes a machine anywhere in the 1 kW - 50 kW band,
%   and shows the complete characteristic set (envelope, efficiency map, loss
%   split, dq trajectory, road-load match) with a one-click export to a
%   Simulink model and a text report.
%
%   Usage:  addpath(genpath('EVMotorDesign')); EVMotorDesignApp
%
%   The app is programmatic (no .mlapp binary), so it is fully reviewable in
%   version control and runs on any MATLAB R2021a or later.

    properties (Access = public)
        UIFigure       matlab.ui.Figure
        GridMain       matlab.ui.container.GridLayout
        Controls       matlab.ui.container.Panel
        Tabs           matlab.ui.container.TabGroup
    end

    properties (Access = private)
        F                       % struct of input field handles
        Axes  struct = struct() % struct of axes handles
        Mot   struct = struct()
        Map   struct = struct()
        Req   struct = struct()
        StatusLabel
        ReportArea
    end

    methods (Access = public)
        function app = EVMotorDesignApp()
            createComponents(app);
            registerApp(app, app.UIFigure);
            onDesign(app);
            if nargout == 0, clear app, end
        end

        function delete(app)
            delete(app.UIFigure);
        end
    end

    methods (Access = private)

        function createComponents(app)
            app.UIFigure = uifigure('Name','EV Traction Motor Design (1 - 50 kW)', ...
                'Position',[80 60 1480 920], 'Color','w');
            app.GridMain = uigridlayout(app.UIFigure, [1 2]);
            app.GridMain.ColumnWidth = {320, '1x'};

            % ---------------- controls -----------------------------------
            app.Controls = uipanel(app.GridMain,'Title','Specification');
            g = uigridlayout(app.Controls,[24 2]);
            g.RowHeight = repmat({24},1,24); g.ColumnWidth = {150,'1x'};

            r = 0;
            r = r+1; uilabel(g,'Text','Vehicle preset');
            app.F.preset = uidropdown(g,'Items',{'escooter','erickshaw','quadricycle','citycar'}, ...
                'Value','quadricycle','ValueChangedFcn',@(s,e)onPreset(app));

            fields = { ...
                'm',        'Mass [kg]',              650
                'Cd',       'Drag coefficient [-]',   0.36
                'Af',       'Frontal area [m^2]',     1.9
                'Crr',      'Rolling resistance [-]', 0.012
                'rw',       'Wheel radius [m]',       0.28
                'gr',       'Gear ratio [-]',         7.5
                'eta_dl',   'Driveline eff. [-]',     0.95
                'vmax',     'Top speed [km/h]',       90
                'grade',    'Gradeability [%]',       20
                'vgrade',   'Grade speed [km/h]',     30
                'vacc',     'Accel. target [km/h]',   50
                't0_60',    'Accel. time [s]',        9 };
            for k = 1:size(fields,1)
                r = r+1;
                uilabel(g,'Text',fields{k,2});
                app.F.(fields{k,1}) = uieditfield(g,'numeric','Value',fields{k,3});
            end

            r = r+1; uilabel(g,'Text','Machine type');
            app.F.type = uidropdown(g,'Items',{'IPM','SPM','IM','SynRM'},'Value','IPM');
            r = r+1; uilabel(g,'Text','Cooling');
            app.F.cooling = uidropdown(g,'Items',{'natural','forced-air','water'}, ...
                'Value','forced-air');
            r = r+1; uilabel(g,'Text','Pole pairs');
            app.F.p = uispinner(g,'Value',4,'Limits',[1 12],'Step',1);
            r = r+1; uilabel(g,'Text','Slots/pole/phase');
            app.F.q = uispinner(g,'Value',2,'Limits',[0.25 4],'Step',0.25);
            r = r+1; uilabel(g,'Text','DC link [V]');
            app.F.Vdc = uieditfield(g,'numeric','Value',96);

            r = r+1;
            uibutton(g,'Text','Design & analyse','ButtonPushedFcn',@(s,e)onDesign(app), ...
                'BackgroundColor',[0.20 0.45 0.75],'FontColor','w','FontWeight','bold');
            uibutton(g,'Text','Build Simulink model','ButtonPushedFcn',@(s,e)onBuildModel(app));

            r = r+1;
            uibutton(g,'Text','Save report','ButtonPushedFcn',@(s,e)onSaveReport(app));
            uibutton(g,'Text','Export to workspace','ButtonPushedFcn',@(s,e)onExport(app));

            r = r+1;
            app.StatusLabel = uilabel(g,'Text','Ready.','FontAngle','italic');
            app.StatusLabel.Layout.Column = [1 2];

            % ---------------- tabs ---------------------------------------
            app.Tabs = uitabgroup(app.GridMain);
            names = {'Envelope','Efficiency map','Losses','dq plane', ...
                     'Torque vs current','Voltage','Road load','Drive cycle'};
            keys  = {'env','eff','loss','dq','tq','volt','road','cycle'};
            for k = 1:numel(names)
                tab = uitab(app.Tabs,'Title',names{k});
                app.Axes.(keys{k}) = uiaxes(tab);
                app.Axes.(keys{k}).Units = 'normalized';
                app.Axes.(keys{k}).Position = [0.07 0.10 0.88 0.84];
            end
            tab = uitab(app.Tabs,'Title','Report');
            app.ReportArea = uitextarea(tab,'Editable','off','FontName','Consolas');
            app.ReportArea.Position = [10 10 900 820];
        end

        % ------------------------------------------------------------------
        function veh = collectVehicle(app)
            veh = evVehiclePreset(app.F.preset.Value);
            f = {'m','Cd','Af','Crr','rw','gr','eta_dl','vmax','grade','vgrade','vacc','t0_60'};
            for k = 1:numel(f), veh.(f{k}) = app.F.(f{k}).Value; end
        end

        function onPreset(app)
            veh = evVehiclePreset(app.F.preset.Value);
            f = {'m','Cd','Af','Crr','rw','gr','eta_dl','vmax','grade','vgrade','vacc','t0_60'};
            for k = 1:numel(f), app.F.(f{k}).Value = veh.(f{k}); end
            onDesign(app);
        end

        function onDesign(app)
            setStatus(app,'Sizing...');
            try
                veh = collectVehicle(app);
                app.Req = evVehicleRequirements(veh);
                opt = struct('type',app.F.type.Value,'cooling',app.F.cooling.Value, ...
                    'p',app.F.p.Value,'q',app.F.q.Value,'Vdc',app.F.Vdc.Value);
                app.Mot = evMotorSizing(app.Req, opt);
                app.Map = evEfficiencyMap(app.Mot, 90, 90);
                refreshPlots(app);
                app.ReportArea.Value = splitlines(evDesignReport(app.Mot, app.Map, 'text'));
                setStatus(app, sprintf('%.1f kW / %.1f Nm, %.1f kg, peak eff %.1f %% - %s', ...
                    app.Req.P_peak_W/1e3, app.Req.T_peak_Nm, app.Mot.mass_total_kg, ...
                    100*app.Map.eta_max, ternary(app.Mot.checks.allPass,'checks pass','review checks')));
            catch ME
                setStatus(app, ['Error: ' ME.message]);
                uialert(app.UIFigure, ME.message, 'Design failed');
            end
        end

        function refreshPlots(app)
            mot = app.Mot; map = app.Map; env = map.env;

            ax = app.Axes.env; cla(ax);
            yyaxis(ax,'left');  plot(ax, env.n_rpm, env.T_max_Nm,'LineWidth',1.8);
            ylabel(ax,'Torque [Nm]');
            yyaxis(ax,'right'); plot(ax, env.n_rpm, env.P_max_W/1e3,'LineWidth',1.8);
            ylabel(ax,'Power [kW]'); xlabel(ax,'Speed [rpm]'); grid(ax,'on');
            title(ax,sprintf('Envelope - base %.0f rpm, CPSR %.2f', env.n_base_rpm, env.CPSR));

            ax = app.Axes.eff; cla(ax);
            contourf(ax, map.N, map.TT, 100*map.eta, [70 80 85 88 90 92 93 94 95 96 97], ...
                'ShowText','on'); hold(ax,'on');
            plot(ax, env.n_rpm, env.T_max_Nm,'k','LineWidth',2);
            plot(ax, map.n_best_rpm, map.T_best_Nm,'rp','MarkerFaceColor','r','MarkerSize',12);
            xlabel(ax,'Speed [rpm]'); ylabel(ax,'Torque [Nm]'); grid(ax,'on');
            title(ax,sprintf('Efficiency map - peak %.1f %%',100*map.eta_max));

            ax = app.Axes.loss; cla(ax);
            [~,iT] = min(abs(map.T_Nm - mot.req.T_cont_Nm));
            Ls = [map.Pcu(iT,:); map.Pfe(iT,:); map.Pmech(iT,:); map.Pstray(iT,:)].';
            Ls(isnan(Ls)) = 0;
            area(ax, map.n_rpm, Ls); xlabel(ax,'Speed [rpm]'); ylabel(ax,'Loss [W]');
            legend(ax,{'Copper','Iron','Friction + windage','Stray'},'Location','northwest');
            title(ax,sprintf('Loss split at %.1f Nm', map.T_Nm(iT))); grid(ax,'on');

            ax = app.Axes.dq; cla(ax);
            th = linspace(0,2*pi,361);
            plot(ax, mot.Imax_A*cos(th), mot.Imax_A*sin(th),'k--'); hold(ax,'on');
            for nn = [0.5 1 2 3]*env.n_base_rpm
                w = mot.polePairs*nn*pi/30;
                plot(ax, (-mot.lambda_m_Wb + (mot.Vmax_V/w)*cos(th))/mot.Ld_H, ...
                         (mot.Vmax_V/w)*sin(th)/mot.Lq_H, ':');
            end
            plot(ax, env.id_A, env.iq_A,'r','LineWidth',2);
            xlabel(ax,'i_d [A]'); ylabel(ax,'i_q [A]'); grid(ax,'on');
            title(ax,'Current limit circle, voltage ellipses and operating locus');

            ax = app.Axes.tq; cla(ax);
            is = linspace(0, mot.Imax_A, 200); dL = mot.Lq_H - mot.Ld_H;
            idl = max(min((mot.lambda_m_Wb - sqrt(mot.lambda_m_Wb^2 + 8*dL^2*is.^2))/(4*max(dL,eps)),0),-is);
            iql = sqrt(max(is.^2-idl.^2,0));
            Tpm = 1.5*mot.polePairs*mot.lambda_m_Wb*iql;
            Trl = 1.5*mot.polePairs*(mot.Ld_H-mot.Lq_H)*idl.*iql;
            plot(ax, is, Tpm,'--', is, Trl,'-.', is, Tpm+Trl,'LineWidth',1.6);
            legend(ax,{'PM','Reluctance','Total'},'Location','northwest');
            xlabel(ax,'|i_s| [A]'); ylabel(ax,'Torque [Nm]'); grid(ax,'on');
            title(ax,'Torque production split');

            ax = app.Axes.volt; cla(ax);
            bemf = sqrt(3)*mot.polePairs*mot.lambda_m_Wb*env.n_rpm*pi/30;
            plot(ax, env.n_rpm, bemf,'--', env.n_rpm, sqrt(3)*env.Vph_V,'LineWidth',1.6);
            yline(ax, sqrt(3)*mot.Vmax_V,':k');
            legend(ax,{'Back-EMF','Terminal'},'Location','northwest');
            xlabel(ax,'Speed [rpm]'); ylabel(ax,'Line-line peak [V]'); grid(ax,'on');
            title(ax,'Voltage headroom against the DC link');

            ax = app.Axes.road; cla(ax); veh = mot.req.vehicle;
            v = linspace(0, veh.vmax*1.05, 200)/3.6; hold(ax,'on');
            for gp = [0 5 10 20]
                thg = atan(gp/100);
                plot(ax, v*3.6, 0.5*veh.rho*veh.Cd*veh.Af*v.^2 + ...
                    veh.Crr*veh.m*veh.g*cos(thg) + veh.m*veh.g*sin(thg), '--');
            end
            plot(ax, env.n_rpm*pi/30*veh.rw/veh.gr*3.6, ...
                 env.T_max_Nm*veh.gr*veh.eta_dl/veh.rw,'k','LineWidth',2);
            legend(ax,{'0 %','5 %','10 %','20 %','Motor peak'},'Location','northeast');
            xlabel(ax,'Speed [km/h]'); ylabel(ax,'Tractive force [N]'); grid(ax,'on');
            title(ax,'Road load versus traction capability');

            ax = app.Axes.cycle; cla(ax);
            res = evDriveCycle(mot,'urban',map);
            yyaxis(ax,'left');  plot(ax,res.t,res.v_kmh,'LineWidth',1.2); ylabel(ax,'Speed [km/h]');
            yyaxis(ax,'right'); plot(ax,res.t,res.T_Nm,'LineWidth',1.0);  ylabel(ax,'Torque [Nm]');
            xlabel(ax,'Time [s]'); grid(ax,'on');
            title(ax,sprintf('Urban cycle: %.0f Wh/km, T_{rms} %.1f Nm (%.0f %% of S1)', ...
                res.consumption_Wh_per_km, res.T_rms_Nm, 100*res.T_rms_vs_S1));
        end

        function onBuildModel(app)
            setStatus(app,'Building Simulink model...');
            try
                mdl = evBuildSimulinkModel(app.Mot);
                setStatus(app, sprintf('Model "%s" built.', mdl));
            catch ME
                setStatus(app, ['Model build failed: ' ME.message]);
                uialert(app.UIFigure, ME.message, 'Simulink');
            end
        end

        function onSaveReport(app)
            [f,p] = uiputfile('EVMotorDesignReport.txt','Save report');
            if isequal(f,0), return, end
            txt = evDesignReport(app.Mot, app.Map, 'text');
            fid = fopen(fullfile(p,f),'w'); fprintf(fid,'%s\n',txt); fclose(fid);
            setStatus(app, ['Report saved to ' fullfile(p,f)]);
        end

        function onExport(app)
            assignin('base','evRequirements',app.Req);
            assignin('base','evMotor',app.Mot);
            assignin('base','evMap',app.Map);
            setStatus(app,'Exported evRequirements, evMotor, evMap to the base workspace.');
        end

        function setStatus(app, s)
            app.StatusLabel.Text = s; drawnow limitrate;
        end
    end
end

function s = ternary(c,a,b)
if c, s = a; else, s = b; end
end

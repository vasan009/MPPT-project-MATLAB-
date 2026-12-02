function out = evDesignReport(mot, map, mode)
%EVDESIGNREPORT  Human-readable requirements + design report.
%
%   evDesignReport(mot)            prints the report to the command window.
%   txt = evDesignReport(mot, map, 'text') returns it as a char array.
%   evDesignReport(mot, map, 'file') writes EVMotorDesignReport.txt.

arguments
    mot struct
    map struct = struct()
    mode (1,:) char {mustBeMember(mode,{'print','text','file'})} = 'print'
end
req = mot.req; veh = req.vehicle;
L = {};

L{end+1} = sprintf('=== VEHICLE ===============================================');
L{end+1} = sprintf('  %s', veh.name);
L{end+1} = sprintf('  mass %.0f kg | Cd*Af %.2f m^2 | Crr %.3f | r_w %.3f m | ratio %.2f', ...
    veh.m, veh.Cd*veh.Af, veh.Crr, veh.rw, veh.gr);
L{end+1} = sprintf('=== REQUIREMENTS ==========================================');
L{end+1} = sprintf('  top speed   %5.0f km/h -> %6.1f Nm @ %6.0f rpm (%5.2f kW)', ...
    req.topSpeed.v_kmh, req.topSpeed.T_mot, req.topSpeed.n_mot, req.topSpeed.P_shaft/1e3);
L{end+1} = sprintf('  grade %2.0f %% @ %3.0f km/h -> %6.1f Nm @ %6.0f rpm (%5.2f kW)', ...
    veh.grade, req.grade.v_kmh, req.grade.T_mot, req.grade.n_mot, req.grade.P_shaft/1e3);
L{end+1} = sprintf('  grade start      -> %6.1f Nm (standstill)', req.gradeStart.T_mot);
L{end+1} = sprintf('  0-%2.0f km/h in %.1f s -> %6.1f Nm @ %6.0f rpm (%5.2f kW)', ...
    veh.vacc, veh.t0_60, req.accel.T_mot, req.accel.n_mot, req.accel.P_shaft/1e3);
L{end+1} = sprintf('  GOVERNING: %.1f Nm peak (%s), %.2f kW peak (%s)', ...
    req.T_peak_Nm, req.governingTorqueCase, req.P_peak_W/1e3, req.governingPowerCase);
L{end+1} = sprintf('  base %.0f rpm | max %.0f rpm | CPSR %.2f | S1 %.1f Nm / %.2f kW', ...
    req.n_base_rpm, req.n_max_rpm, req.CPSR, req.T_cont_Nm, req.P_cont_W/1e3);
L{end+1} = sprintf('=== MACHINE ===============================================');
L{end+1} = sprintf('  type %s | %d pole pairs | %d slots | %s cooling | Vdc %g V', ...
    mot.type, mot.polePairs, mot.slots, mot.cooling, mot.Vdc);
L{end+1} = sprintf('  D_rotor %.1f mm | bore %.1f mm | OD %.1f mm | stack %.1f mm | gap %.2f mm', ...
    1e3*mot.D_rotor_m, 1e3*mot.D_bore_m, 1e3*mot.D_outer_m, 1e3*mot.L_stack_m, 1e3*mot.airgap_m);
L{end+1} = sprintf('  turns/phase %d | lambda_m %.4f Wb | Kt %.3f Nm/Apk | Ke %.4f Vs/rad', ...
    mot.turnsPerPhase, mot.lambda_m_Wb, mot.Kt_Nm_per_Apk, mot.Ke_Vs_per_rad);
L{end+1} = sprintf('  Rs %.4f ohm | Ld %.3f mH | Lq %.3f mH | saliency %.2f | J %.4f kg m^2', ...
    mot.Rs_ohm, 1e3*mot.Ld_H, 1e3*mot.Lq_H, mot.saliencyRatio, mot.J_kgm2);
L{end+1} = sprintf('  I_peak %.0f A pk | I_cont %.0f A rms | J_s %.1f A/mm^2 | A %.0f kA/m | f_max %.0f Hz', ...
    mot.I_peak_A, mot.I_cont_rms_A, mot.J_rms_Apmm2, mot.Ac_achieved_Apm/1e3, mot.f_max_Hz);
L{end+1} = sprintf('  slot %.0f mm^2 (%.1f mm deep, %.1f mm available) | tooth %.1f mm | yoke %.1f mm', ...
    1e6*mot.slotArea_m2, 1e3*mot.slotHeight_m, 1e3*mot.slotHeightAvail_m, ...
    1e3*mot.toothWidth_m, 1e3*mot.yokeHeight_m);
L{end+1} = sprintf('  inverter %.1f kVA | corner %.0f rpm | capability %.1f kW', ...
    mot.inverter_kVA, mot.checks.n_base_rpm, mot.checks.P_capability_W/1e3);
L{end+1} = sprintf('  mass %.1f kg (Fe %.1f, Cu %.1f, PM %.2f) | %.2f Nm/kg | %.2f kW/kg', ...
    mot.mass_total_kg, mot.mass_steel_kg, mot.mass_copper_kg, mot.mass_magnet_kg, ...
    mot.torqueDensity_Nm_per_kg, mot.powerDensity_kW_per_kg);
L{end+1} = sprintf('  I_ch %.0f A (Imax/Ich = %.2f -> %s flux weakening)', mot.Ich_A, ...
    mot.fieldWeakeningRatio, ternary(mot.fieldWeakeningRatio>=1,'wide','limited'));
if ~isempty(fieldnames(map))
    L{end+1} = sprintf('=== PERFORMANCE ===========================================');
    L{end+1} = sprintf('  peak efficiency %.1f %% at %.0f rpm / %.1f Nm', ...
        100*map.eta_max, map.n_best_rpm, map.T_best_Nm);
    L{end+1} = sprintf('  efficiency at rated point %.1f %%', 100*map.eta_at_rated);
    L{end+1} = sprintf('  envelope: %.1f Nm to %.0f rpm, %.2f kW peak, CPSR %.2f', ...
        map.env.T_peak_Nm, map.env.n_rpm(end), map.env.P_peak_W/1e3, map.env.CPSR);
end
L{end+1} = sprintf('=== DESIGN CHECKS =========================================');
f = fieldnames(mot.checks);
f = f(cellfun(@(x) islogical(mot.checks.(x)), f));
f = setdiff(f, {'allPass'}, 'stable');
for k = 1:numel(f)
    L{end+1} = sprintf('  [%s] %s', ternary(mot.checks.(f{k}),'PASS','----'), f{k}); %#ok<AGROW>
end
if ~mot.checks.wideFieldWeakening
    L{end+1} = ['  NOTE: I_max/I_ch < 0.8, so flux weakening is shallow: the corner point', newline, ...
                '        sits near maximum speed and the drive over-delivers power. Raise', newline, ...
                '        the DC-link voltage, the rotor saliency, or lower the gear ratio.'];
end
L{end+1} = sprintf('  OVERALL: %s', ternary(mot.checks.allPass,'PASS','REVIEW REQUIRED'));

txt = strjoin(L, newline);
switch mode
    case 'print', disp(txt); if nargout, out = txt; end
    case 'text',  out = txt;
    case 'file'
        fn = fullfile(pwd,'EVMotorDesignReport.txt');
        fid = fopen(fn,'w'); fprintf(fid,'%s\n',txt); fclose(fid);
        fprintf('Report written to %s\n', fn);
        if nargout, out = fn; end
end
end

function s = ternary(c,a,b)
if c, s = a; else, s = b; end
end

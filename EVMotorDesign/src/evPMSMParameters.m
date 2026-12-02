function mot = evPMSMParameters(mot)
%EVPMSMPARAMETERS  Circuit parameters of a sized machine.
%
%   mot = evPMSMParameters(mot) takes a structure carrying the geometry, the
%   winding (turnsPerPhase, parallelPaths, slots, polePairs) and the loadings,
%   and appends everything the envelope, the efficiency map and the Simulink
%   model need: flux linkage, Rs, Ld, Lq, currents, slot geometry, inertia,
%   loss coefficients and masses.
%
%   The stator current follows from the electric loading set by the cooling
%   class,
%       I_rms = A * pi * D_bore / (6 * N),
%   so the winding window - not the torque demand - fixes the current. Torque
%   is then an output of the design and, to first order, independent of the
%   turn count: turns trade current against voltage and so set the corner
%   speed, exactly as they do in a real machine.
%
%   Conventions
%     - lambda_m is the peak fundamental PM (or rotor) flux linkage per phase;
%       a synchronous reluctance machine has lambda_m = 0.
%     - The d axis is the low-permeance axis, so Ld <= Lq for every type.
%     - Currents are peak (amplitude) values; Rs is the per-phase resistance.

mu0   = 4*pi*1e-7;
Tcu   = 100;                                      % design winding temperature
rhoCu = 1.724e-8*(1 + 0.00393*(Tcu - 20));

Dsi = mot.D_bore_m; L = mot.L_stack_m; p = mot.polePairs;
g   = mot.airgap_m; Q = mot.slots;     N = mot.turnsPerPhase;
kw  = mot.kw;       kc = 1.15;                    % Carter factor
lend = 1.2*pi*Dsi/(2*p);                          % end-winding length per side

% ---- flux linkage --------------------------------------------------------
if strcmpi(mot.type,'SynRM')
    mot.lambda_m_Wb = 0;
else
    mot.lambda_m_Wb = kw*N*mot.fluxPerPole_Wb;
end

% ---- current from the electric loading ----------------------------------
Irms = mot.Ac*pi*Dsi/(6*N);
Ipk  = Irms*sqrt(2);

% ---- slot geometry -------------------------------------------------------
Aslot  = 6*N*Irms/(Q*mot.kfill*mot.Jrms*1e6);     % copper area per slot
hslot  = sqrt(Aslot/0.45);                        % width/height ratio ~ 0.45
wslot  = 0.45*hslot;
wtooth = max(pi*Dsi/Q*mot.Bg/1.6, 1e-4);          % tooth sized for 1.6 T
hyoke  = mot.fluxPerPole_Wb/(2*1.5*L);            % yoke sized for 1.5 T
hAvail = (mot.D_outer_m - Dsi)/2 - hyoke;         % radial room for the slot

% ---- inductances ---------------------------------------------------------
% Magnetizing inductance from the fundamental airgap field of a three-phase
% winding:  L_m = (3/pi)*mu0*(kw*N)^2*D*L/(p^2*g_eff).
Lm  = @(ge) (3/pi)*mu0*(kw*N)^2*Dsi*L/(p^2*ge);
Lqm = Lm(kc*g*mot.kgap_q);                        % high-permeance axis
Ldm = Lm(kc*g*mot.kgap_d);                        % low-permeance axis
lamSlot = hslot/(3*max(wslot,1e-4));              % slot permeance coefficient
Lsig = 2*mu0*L*N^2/(p*max(Q/(6*p),1))*lamSlot + 0.3*mu0*lend*N^2/p;

mot.Ld_H = Ldm + Lsig;
mot.Lq_H = Lqm + Lsig;
mot.Lsigma_H = Lsig;
mot.saliencyRatio = mot.Lq_H/mot.Ld_H;

% ---- resistance ----------------------------------------------------------
% Path resistance over the number of parallel paths; the result is independent
% of how many paths are used, because the conductor area scales with them.
Acond = Irms/(mot.Jrms*1e6);
mot.Rs_ohm = rhoCu*N*2*(L + lend)/Acond;

mot.I_peak_A = Ipk;  mot.I_rms_A = Irms;  mot.Imax_A = Ipk;
mot.slotArea_m2 = Aslot;  mot.slotHeight_m = hslot;  mot.slotWidth_m = wslot;
mot.toothWidth_m = wtooth; mot.yokeHeight_m = hyoke; mot.slotHeightAvail_m = hAvail;
mot.conductorArea_mm2 = Acond*1e6;
mot.Ac_achieved_Apm = mot.Ac;
mot.J_rms_Apmm2 = mot.Jrms;

[mot.id_peak_A, mot.iq_peak_A] = evMTPA('current', p, mot.lambda_m_Wb, ...
                                        mot.Ld_H, mot.Lq_H, Ipk);

% ---- masses --------------------------------------------------------------
rhoFe = 7650; rhoCuM = 8960; rhoPM = 7500;
Vsteel = pi/4*(mot.D_outer_m^2 - Dsi^2)*L*0.55 + pi/4*mot.D_rotor_m^2*L*0.75;
Vcu    = 3*N*2*(L + lend)*Acond;
if any(strcmpi(mot.type,{'IPM','SPM'}))
    Vpm = 0.9*mot.fluxPerPole_Wb*2*p/1.15*3e-3;   % Br 1.15 T, 3 mm thick
else
    Vpm = 0;
end
mot.mass_steel_kg  = rhoFe*Vsteel;
mot.mass_copper_kg = rhoCuM*Vcu;
mot.mass_magnet_kg = rhoPM*Vpm;
mot.mass_total_kg  = 1.25*(mot.mass_steel_kg + mot.mass_copper_kg + mot.mass_magnet_kg);

% ---- mechanical ----------------------------------------------------------
mot.J_kgm2     = 0.5*(rhoFe*pi/4*mot.D_rotor_m^2*L*0.8)*(mot.D_rotor_m/2)^2;
mot.B_visc_Nms = 2e-5*mot.req.T_peak_Nm;
mot.Tfric_Nm   = 0.005*mot.req.T_peak_Nm;

% ---- loss coefficients (per kg of active steel, 1 T / 1 Hz reference) ----
mot.kh_W_per_kg = 0.02;
mot.ke_W_per_kg = 5e-5;
mot.kexc        = 1.2e-4;
mot.steelMassActive_kg = mot.mass_steel_kg;
mot.P_windage_ref_W    = 0.5e-3*mot.req.P_peak_W;   % at n_max
mot.P_stray_frac       = 0.01;                      % of shaft power
end

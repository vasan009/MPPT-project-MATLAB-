function map = evEfficiencyMap(mot, nSpeed, nTorque)
%EVEFFICIENCYMAP  Efficiency map over the torque-speed plane.
%
%   map = evEfficiencyMap(mot) evaluates, at every feasible point inside the
%   operating envelope, the current vector that meets the torque demand with
%   the lowest total electromagnetic loss (copper + iron), then the resulting
%   motoring efficiency.
%
%   Loss model
%     copper   1.5*Rs*|i_s|^2               (dq peak convention)
%     iron     Steinmetz on the stator steel mass, scaled by the actual stator
%              flux linkage, so flux weakening correctly reduces core loss:
%              P_fe = m_Fe*(kh*f*B^2 + ke*(f*B)^2 + kexc*(f*B)^1.5)
%     mech     Coulomb + viscous friction + windage (cubic in speed)
%     stray    a fixed fraction of shaft power
%
%   map fields: n_rpm, T_Nm, N, TT, eta, Pcu, Pfe, Pmech, Pstray, id_A, iq_A,
%   env, eta_max, n_best_rpm, T_best_Nm, eta_at_rated.

arguments
    mot struct
    nSpeed  (1,1) double = 120
    nTorque (1,1) double = 120
end

env = evOperatingEnvelope(mot, nSpeed);
n   = env.n_rpm(:).';
Tlim = env.T_max_Nm(:).';
T    = linspace(max(0.02*max(Tlim),0.1), max(Tlim), nTorque).';

p  = mot.polePairs; lam = mot.lambda_m_Wb;
Ld = mot.Ld_H; Lq = mot.Lq_H; Rs = mot.Rs_ohm;
Im = mot.Imax_A; Vm = mot.Vmax_V;
lamRef = max(hypot(lam + Ld*0, Lq*mot.iq_peak_A), eps);   % flux scaling reference

[N, TT] = meshgrid(n, T);
we = p*N*pi/30;  wm = N*pi/30;

eta = nan(size(TT)); Pcu = eta; Pfe = eta; Pmech = eta; Pstray = eta;
Id = eta; Iq = eta;
idGrid = linspace(-Im, 0, 300);

for j = 1:numel(n)
    w = we(1,j); wmech = wm(1,j);
    iqV = evIqVoltageLimit(idGrid, w, Vm, lam, Ld, Lq, Rs);
    for i = 1:numel(T)
        Tj = T(i);
        if Tj > Tlim(j), continue, end
        den = lam + (Ld - Lq)*idGrid;
        iqReq = Tj./(1.5*p*den);
        feasible = isfinite(iqReq) & iqReq > 0 & ...
                   hypot(idGrid, iqReq) <= Im & iqReq <= iqV;
        if ~any(feasible), continue, end
        idc = idGrid(feasible); iqc = iqReq(feasible);
        Is  = hypot(idc, iqc);
        pcu = 1.5*Rs*Is.^2;
        lamS = hypot(lam + Ld*idc, Lq*iqc);
        B    = lamS/lamRef;
        f    = w/(2*pi);
        pfe  = mot.steelMassActive_kg*( mot.kh_W_per_kg*f*B.^2 + ...
               mot.ke_W_per_kg*(f*B).^2 + mot.kexc*(f*B).^1.5 );
        [~, kbest] = min(pcu + pfe);

        pout = Tj*wmech;
        pme  = mot.Tfric_Nm*wmech + mot.B_visc_Nms*wmech^2 + ...
               mot.P_windage_ref_W*(n(j)/mot.req.n_max_rpm)^3;
        pst  = mot.P_stray_frac*pout;
        pin  = pout + pcu(kbest) + pfe(kbest) + pme + pst;

        eta(i,j)   = pout/max(pin, eps);
        Pcu(i,j)   = pcu(kbest); Pfe(i,j) = pfe(kbest);
        Pmech(i,j) = pme;        Pstray(i,j) = pst;
        Id(i,j)    = idc(kbest); Iq(i,j)  = iqc(kbest);
    end
end

map.n_rpm = n; map.T_Nm = T; map.N = N; map.TT = TT;
map.eta = eta; map.Pcu = Pcu; map.Pfe = Pfe; map.Pmech = Pmech; map.Pstray = Pstray;
map.id_A = Id; map.iq_A = Iq;
map.env = env; map.mot = mot;
[map.eta_max, idx] = max(eta(:));
map.n_best_rpm = N(idx); map.T_best_Nm = TT(idx);
map.eta_at_rated = interp2(N, TT, eta, mot.req.n_base_rpm, mot.req.T_cont_Nm, 'linear', NaN);
end

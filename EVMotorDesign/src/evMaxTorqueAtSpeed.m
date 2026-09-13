function [T, id, iq] = evMaxTorqueAtSpeed(mot, n_rpm, nGrid)
%EVMAXTORQUEATSPEED  Maximum torque available at one mechanical speed.
%
%   [T,id,iq] = evMaxTorqueAtSpeed(mot, n_rpm) maximises
%       Te = 1.5*p*(lambda_m*iq + (Ld - Lq)*id*iq)
%   over the d-axis current, subject to the current-limit circle |i_s| <= Imax
%   and the voltage limit |v_s| <= Vmax with the stator resistance included.
%   It therefore returns the MTPA point below base speed and the flux-weakened
%   or MTPV point above it, for PM, induction and reluctance parameter sets.

arguments
    mot struct
    n_rpm (1,1) double
    nGrid (1,1) double = 300
end

p = mot.polePairs; lam = mot.lambda_m_Wb;
Ld = mot.Ld_H; Lq = mot.Lq_H; Rs = mot.Rs_ohm;
Im = mot.Imax_A; Vm = mot.Vmax_V;
w  = p*max(n_rpm,1e-3)*pi/30;

idg = linspace(-Im, 0, nGrid);
iqg = min(sqrt(max(Im^2 - idg.^2, 0)), evIqVoltageLimit(idg, w, Vm, lam, Ld, Lq, Rs));
Tg  = 1.5*p*(lam*iqg + (Ld - Lq)*idg.*iqg);
[T, k] = max(Tg);

% local refinement
lo = idg(max(k-1,1)); hi = idg(min(k+1,nGrid));
idf = linspace(lo, hi, 60);
iqf = min(sqrt(max(Im^2 - idf.^2,0)), evIqVoltageLimit(idf, w, Vm, lam, Ld, Lq, Rs));
Tf  = 1.5*p*(lam*iqf + (Ld - Lq)*idf.*iqf);
[T2, k2] = max(Tf);
if T2 >= T, T = T2; id = idf(k2); iq = iqf(k2);
else,       id = idg(k);  iq = iqg(k);
end
T = max(T, 0);
end

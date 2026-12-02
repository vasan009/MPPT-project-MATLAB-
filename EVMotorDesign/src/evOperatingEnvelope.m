function env = evOperatingEnvelope(mot, nPts, nId)
%EVOPERATINGENVELOPE  Torque-speed capability under the current and voltage limits.
%
%   env = evOperatingEnvelope(mot) returns the maximum torque the machine can
%   produce at every speed, subject to
%       |i_s| <= Imax                        (inverter / thermal current limit)
%       |v_s| <= Vmax = Vdc/sqrt(3)          (SVPWM linear range)
%   with the full voltage equation, stator resistance included:
%       vd = Rs*id - we*Lq*iq
%       vq = Rs*iq + we*(Ld*id + lambda_m)
%       Te = 1.5*p*(lambda_m*iq + (Ld - Lq)*id*iq)
%
%   The solution is found by maximising torque over the d-axis current at each
%   speed, so it covers MTPA below base speed and flux weakening / MTPV above
%   it without needing a separate closed form per region, and it is valid for
%   PM, induction and reluctance parameter sets alike.
%
%   env fields: n_rpm, T_max_Nm, P_max_W, id_A, iq_A, Is_A, Vph_V, pf, mode,
%   n_base_rpm, CPSR.

arguments
    mot struct
    nPts (1,1) double = 400
    nId  (1,1) double = 400
end

p  = mot.polePairs;  lam = mot.lambda_m_Wb;
Ld = mot.Ld_H;       Lq  = mot.Lq_H;
Im = mot.Imax_A;     Vm  = mot.Vmax_V;   Rs = mot.Rs_ohm;

n  = linspace(1, 1.05*mot.req.n_max_rpm, nPts).';
we = p*n*pi/30;

idGrid = linspace(-Im, 0, nId);
T  = zeros(size(n)); id = T; iq = T;

for k = 1:numel(n)
    w = we(k);
    iqI = sqrt(max(Im^2 - idGrid.^2, 0));            % current-circle limit
    iqV = evIqVoltageLimit(idGrid, w, Vm, lam, Ld, Lq, Rs);
    iqk = min(iqI, iqV);
    Tk  = 1.5*p*(lam*iqk + (Ld - Lq)*idGrid.*iqk);
    [Tbest, j] = max(Tk);
    % local refinement around the best grid point
    lo = idGrid(max(j-1,1)); hi = idGrid(min(j+1,nId));
    idf = linspace(lo, hi, 60);
    iqf = min(sqrt(max(Im^2 - idf.^2,0)), evIqVoltageLimit(idf, w, Vm, lam, Ld, Lq, Rs));
    Tf  = 1.5*p*(lam*iqf + (Ld - Lq)*idf.*iqf);
    [Tbest2, j2] = max(Tf);
    if Tbest2 >= Tbest, Tbest = Tbest2; id(k) = idf(j2); iq(k) = iqf(j2);
    else,               id(k) = idGrid(j); iq(k) = iqk(j);
    end
    T(k) = max(Tbest, 0);
end

env.n_rpm    = n;
env.w_mech   = n*pi/30;
env.T_max_Nm = T;
env.P_max_W  = T.*env.w_mech;
env.id_A = id;  env.iq_A = iq;  env.Is_A = hypot(id, iq);
vd = Rs*id - we.*Lq.*iq;
vq = Rs*iq + we.*(Ld*id + lam);
env.Vph_V = hypot(vd, vq);
env.pf    = (vd.*id + vq.*iq)./max(env.Vph_V.*env.Is_A, eps);

% operating mode: on the current limit = MTPA, otherwise voltage limited
env.mode = repmat("FW", size(n));
env.mode(env.Is_A >= 0.999*Im & env.Vph_V <= 0.999*Vm) = "MTPA";
env.mode(env.Is_A <  0.999*Im & env.Vph_V >  0.99*Vm)  = "MTPV";

env.T_peak_Nm  = max(T);
i98 = find(T >= 0.98*env.T_peak_Nm, 1, 'last');
env.n_base_rpm = n(max(i98,1));
env.P_peak_W   = max(env.P_max_W);
env.n_maxP_rpm = n(find(env.P_max_W == env.P_peak_W, 1));
env.CPSR       = n(end)/max(env.n_base_rpm, eps);
end

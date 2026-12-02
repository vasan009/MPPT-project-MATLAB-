function [id, iq, Is] = evMTPA(target, p, lam, Ld, Lq, Imax)
%EVMTPA  Maximum-torque-per-ampere operating point.
%
%   [id,iq,Is] = evMTPA('current', p, lam, Ld, Lq, Is)  MTPA point on the
%   current circle of radius Is.
%   [id,iq,Is] = evMTPA('torque', p, lam, Ld, Lq, T)    smallest current that
%   produces torque T on the MTPA locus (NaN if T exceeds what Imax allows -
%   pass Imax as a 7th argument to bound the search).
%
%   The dq convention is the PM one: the d axis is the low-permeance axis, so
%   Ld <= Lq and the reluctance torque needs id < 0. A synchronous reluctance
%   machine is represented in the same convention with lam = 0.

dL = Lq - Ld;

switch lower(target)
    case 'current'
        Is = Imax;
        if abs(dL) < 1e-12
            id = 0; iq = Is;
        else
            id = (lam - sqrt(lam^2 + 8*dL^2*Is^2))/(4*dL);
            id = max(min(id, 0), -Is);
            iq = sqrt(max(Is^2 - id^2, 0));
        end

    case 'torque'
        Tref = Imax;                       % 6th argument carries the torque
        hi = 1e6;
        if abs(dL) < 1e-12
            iq = Tref/(1.5*p*lam); id = 0; Is = abs(iq); return
        end
        lo = 0;
        f = @(s) torqueAt(s, p, lam, Ld, Lq) - Tref;
        if f(hi) < 0, id = NaN; iq = NaN; Is = NaN; return, end
        for k = 1:80
            mid = 0.5*(lo+hi);
            if f(mid) < 0, lo = mid; else, hi = mid; end
        end
        Is = hi;
        [id, iq] = evMTPA('current', p, lam, Ld, Lq, Is);

    otherwise
        error('evMTPA:target','target must be ''current'' or ''torque''.');
end
end

function T = torqueAt(Is, p, lam, Ld, Lq)
[id, iq] = evMTPA('current', p, lam, Ld, Lq, Is);
T = 1.5*p*(lam*iq + (Ld - Lq)*id*iq);
end

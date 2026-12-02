function iq = evIqVoltageLimit(id, we, Vmax, lam, Ld, Lq, Rs)
%EVIQVOLTAGELIMIT  Largest q-axis current that respects the voltage limit.
%
%   Solves  (Rs*id - we*Lq*iq)^2 + (Rs*iq + we*(Ld*id + lam))^2 = Vmax^2
%   for iq at each element of id. Returns 0 where no real solution exists,
%   i.e. where the operating point is unreachable at that speed.

a = we^2*Lq^2 + Rs^2;
b = 2*Rs*we*(Ld*id + lam) - 2*Rs*we*Lq*id;
c = Rs^2*id.^2 + we^2*(Ld*id + lam).^2 - Vmax^2;
disc = b.^2 - 4*a.*c;
iq = zeros(size(id));
ok = disc >= 0;
iq(ok) = (-b(ok) + sqrt(disc(ok)))/(2*a);
iq = max(iq, 0);
end

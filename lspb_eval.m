function [s, sd, sdd] = lspb_eval(S, t)
% LSPB_EVAL  Quãng đường s(t), vận tốc, gia tốc của profile hình thang
if S.T <= 0, s = 0; sd = 0; sdd = 0; return; end
t = min(max(t, 0), S.T);
ta = S.ta; a = S.a; v = S.v; T = S.T;
if t < ta
    s = 0.5*a*t^2;              sd = a*t;         sdd = a;
elseif t <= T - ta
    s = 0.5*a*ta^2 + v*(t - ta); sd = v;           sdd = 0;
else
    tr = T - t;
    s = S.L - 0.5*a*tr^2;       sd = a*tr;        sdd = -a;
end
end

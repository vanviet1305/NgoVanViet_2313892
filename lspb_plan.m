function S = lspb_plan(L, vmax, amax)
% LSPB_PLAN  Profile vận tốc hình thang (trapezoidal / LSPB) cho quãng đường L >= 0
% Nếu L nhỏ, profile trở thành tam giác.
S.L = L; S.a = amax;
if L <= 0
    S.ta = 0; S.v = 0; S.T = 0; return;
end
if L < vmax^2/amax                  % profile tam giác
    S.ta = sqrt(L/amax); S.v = amax*S.ta; S.T = 2*S.ta;
else                                % profile hình thang
    S.ta = vmax/amax;    S.v = vmax;      S.T = L/vmax + S.ta;
end
end

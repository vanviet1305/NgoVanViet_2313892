function S = dh_symbolic(i, a, alpha, d, jt)
% DH_SYMBOLIC  Ma trận i-1Ai dạng ký hiệu (cell 4x4 chuỗi) theo Ch.4.3:
%   [ c_i  -s_i cα  s_i sα  a c_i ;  s_i  c_i cα  -c_i sα  a s_i ;  0  sα  cα  d ;  0 0 0 1 ]
%   Khớp quay: θ_i là biến (c_i = cos θ_i); khớp tịnh tiến: d_i là biến.
%   cα, sα được rút gọn khi α = 0, ±π/2, π; a, d bằng 0 thì ghi 0, khác 0 ghi a_i, d_i.
if nargin < 5, jt = 'R'; end
ci = sprintf('c%d', i); si = sprintf('s%d', i);
ca = cos(alpha); sa = sin(alpha);
cas = coef(ca, sprintf('cα%d', i)); sas = coef(sa, sprintf('sα%d', i));
as = ternary(abs(a) < 1e-12, '', sprintf('a%d', i));
if jt == 'P', ds = sprintf('d%d', i); else, ds = ternary(abs(d) < 1e-12, '0', sprintf('d%d', i)); end
S = cell(4,4);
S{1,1} = ci;                      S{1,2} = prod_str('-', si, cas);  S{1,3} = prod_str('+', si, sas);  S{1,4} = prod_str('+', as, ci);
S{2,1} = si;                      S{2,2} = prod_str('+', ci, cas);  S{2,3} = prod_str('-', ci, sas);  S{2,4} = prod_str('+', as, si);
S{3,1} = '0';                     S{3,2} = sas.str;                 S{3,3} = cas.str;                 S{3,4} = ds;
S{4,1} = '0'; S{4,2} = '0'; S{4,3} = '0'; S{4,4} = '1';
if jt == 'P'   % khớp tịnh tiến: θ cố định, hiển thị giá trị cos/sin cố định bằng ký hiệu cθ
    S = strrep(S, ci, sprintf('cθ%d', i)); S = strrep(S, si, sprintf('sθ%d', i));
end
end

function c = coef(v, name)
% Rút gọn hệ số cos/sin của α: 0, 1, -1 hoặc giữ ký hiệu
if abs(v) < 1e-9, c.k = 0; c.str = '0';
elseif abs(v - 1) < 1e-9, c.k = 1; c.str = '1';
elseif abs(v + 1) < 1e-9, c.k = -1; c.str = '-1';
else, c.k = 2; c.str = name;
end
end

function s = prod_str(sg, x, c)
% Chuỗi cho tích  (sg) x * c  với x là ký hiệu (hoặc rỗng = 0), c là hệ số đã rút gọn
if ischar(c), c = struct('k', 2, 'str', c); end
if isempty(x) || c.k == 0, s = '0'; return; end
neg = (sg == '-');
if c.k == -1, neg = ~neg; body = x;
elseif c.k == 1, body = x;
else, body = [x ' ' c.str];
end
if neg, s = ['-' body]; else, s = body; end
end

function r = ternary(cnd, a, b)
if cnd, r = a; else, r = b; end
end

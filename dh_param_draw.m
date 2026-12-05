function dh_param_draw(Hd, Ts, DH, q, jt, i)
% DH_PARAM_DRAW  Vẽ 4 thông số DH của khâu i ngay trên robot (Ch.4.3):
%   d_i : đoạn dọc z_{i-1} từ O_{i-1} tới D           (xanh dương)
%   a_i : đoạn dọc x_i từ D tới O_i                     (đỏ)
%   θ_i : cung quanh z_{i-1} tại D, từ x_{i-1} tới x_i   (cam)
%   α_i : cung quanh x_i tại O_i, từ z_{i-1} tới z_i     (tím)
if i < 1, set([Hd.d Hd.a Hd.th Hd.al], 'XData', nan, 'YData', nan, 'ZData', nan);
    set([Hd.td Hd.ta Hd.tth Hd.tal], 'String', ''); return; end
a = DH(i,1); al = DH(i,2); d = DH(i,3); th = DH(i,4);
if jt(i) == 'R', th = th + q(i); else, d = d + q(i); end
O0 = Ts(1:3,4,i); x0 = Ts(1:3,1,i); y0 = Ts(1:3,2,i); z0 = Ts(1:3,3,i);
O1 = Ts(1:3,4,i+1); x1 = Ts(1:3,1,i+1);
D = O0 + d*z0;
setl(Hd.d, [O0 D]);
setl(Hd.a, [D O1]);
r = 0.035;
t = linspace(0, th, 30);  arc = D + r*(x0*cos(t) + y0*sin(t));   setl(Hd.th, [D arc D]);
w = cross(x1, z0);
t = linspace(0, al, 30);  arc2 = O1 + r*(z0*cos(t) + w*sin(t));  setl(Hd.al, [O1 arc2 O1]);
set(Hd.td,  'Position', ((O0 + D)/2)' + [0.01 0 0], 'String', sprintf('d%d = %.3f', i, d));
set(Hd.ta,  'Position', ((D + O1)/2)' + [0 0 0.015], 'String', sprintf('a%d = %.3f', i, a));
set(Hd.tth, 'Position', (D + 1.3*r*x0)', 'String', sprintf('θ%d = %.1f°', i, rad2deg(th)));
set(Hd.tal, 'Position', (O1 + 1.3*r*z0)', 'String', sprintf('α%d = %.0f°', i, rad2deg(al)));
end

function setl(h, P)
set(h, 'XData', P(1,:), 'YData', P(2,:), 'ZData', P(3,:));
end

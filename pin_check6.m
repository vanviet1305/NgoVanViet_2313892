function r = pin_check6(TE, c, ETc_act, dpin, T_hole)
% PIN_CHECK6  So chân/tiếp điểm thật với lỗ/socket thật trong hệ lỗ {H} (z_H ngược hướng cắm)
%   e_max : lệch ngang lớn nhất chân - lỗ;  dphi: lệch góc quanh z_H;  tilt: lệch trục
%   pen   : độ ngập đầu chân qua mặt lỗ (>0 là đã vào);  depth: vị trí gốc linh kiện so với vị trí cắm xong
np = size(c.pins, 2);
Tc = TE * ETc_act;
tip = Tc * [c.pins + dpin; -c.len*ones(1, np); ones(1, np)];
rel = T_hole \ tip;
e = sqrt(sum((rel(1:2,:) - c.pins).^2, 1));
if c.sym == pi
    e2 = sqrt(sum((rel(1:2,:) + c.pins).^2, 1));
    if max(e2) < max(e), e = e2; end
end
Rr = T_hole(1:3,1:3).' * Tc(1:3,1:3);
dphi = atan2(Rr(2,1), Rr(1,1));
dphi = mod(dphi + c.sym/2, c.sym) - c.sym/2;
o = T_hole \ Tc(:,4);
r.e_max = max(e);
r.dphi = dphi;
r.tilt = acos(max(-1, min(1, Rr(3,3))));
r.pen = -mean(rel(3,:));                          % đầu chân dưới mặt lỗ bao nhiêu (m)
r.depth = o(3);
r.rho = max(sqrt(sum(c.pins.^2, 1)));
r.ok_pos = r.e_max <= c.c;
r.ok_ang = abs(dphi) <= c.c / max(r.rho, 1e-3);
r.ok_tilt = r.tilt * c.len <= c.c;
r.ok_depth = abs(r.depth) <= 0.1e-3;
r.ok = r.ok_pos && r.ok_ang && r.ok_tilt && r.ok_depth;
r.aligned = r.ok_pos && r.ok_ang && r.ok_tilt;
end

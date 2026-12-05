function I = comp_instance(P, c)
% COMP_INSTANCE  Một linh kiện cụ thể nằm trên khay
%   D     : ^slot T_C  (lệch vị trí ±dxy, lệch góc ±dth quanh trục đứng)
%   dpin  : 2 x np, sai lệch từng chân trong mặt x_C-y_C (chế tạo + chân cong)
%   bent  : true nếu có chân cong
E = P.tray.err; np = size(c.pins, 2);
if ~E.on      % điều kiện lý tưởng: nằm đúng ô, chân thẳng
    I.D = eye(4); I.dpin = zeros(2, np); I.bent = false; return;
end
I.D = transl_rotz([E.dxy*(2*rand(2,1) - 1); 0], E.dth*(2*rand - 1));
I.dpin = E.pin_sig*randn(2, np);
I.bent = false;
if c.type == 'V' && rand < E.p_bent
    j = randi(np); ang = 2*pi*rand; m = E.bent(1) + diff(E.bent)*rand;
    I.dpin(:,j) = I.dpin(:,j) + m*[cos(ang); sin(ang)];
    I.bent = true;
end
end

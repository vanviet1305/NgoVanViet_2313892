function Tg = comp_targets6(P, T_PCB)
% COMP_TARGETS6  Tư thế TCP (ma trận 4x4) cần đạt cho từng linh kiện, robot 6 bậc
%   ^0T_E* = ^0T_PCB  ^PCB T_C  (^E T_C)^-1
%   T_ins  : đã cắm xong;  T_app: lùi ra (len + d_app) dọc z_C;  T_ins_up: lùi xa hơn tới vùng an toàn
%   T_pick : gắp trên khay (linh kiện đứng, z_C hướng lên);  T_pick_up: nhấc lên z_safe
M = P.pcb_model; nc = numel(M.comp);
for i = 1:nc
    c = M.comp(i); ETc = etc_of(c);
    T_C = T_PCB * c.T;
    zc = T_C(1:3,3);
    T_ins = T_C / ETc;
    Tg(i).ref = c.ref; Tg(i).ETc = ETc; Tg(i).T_comp_pcb = T_C;
    Tg(i).T_ins = T_ins;
    Tg(i).T_app = shift(T_ins, (c.len + P.d_app)*zc);
    if c.type == 'V'
        Tg(i).T_ins_up = T_ins; Tg(i).T_ins_up(3,4) = P.z_safe;
    else
        Tg(i).T_ins_up = shift(T_ins, (c.len + 0.04)*zc);   % lùi ngang 4 cm khỏi socket
    end
    T_tray = transl_rotz([P.tray.slot_x(i); P.tray.slot_y; P.tray.z_seat], 0);
    Tg(i).T_comp_tray = T_tray;
    Tg(i).T_pick = T_tray / ETc;
    Tg(i).T_pick_up = Tg(i).T_pick; Tg(i).T_pick_up(3,4) = P.z_safe;
end
end

function T = shift(T, d)
T(1:3,4) = T(1:3,4) + d;
end

function M = pcb_model()
% PCB_MODEL  Mạch ESP32 Relay Node, bản lắp ráp hoàn chỉnh (robot 6 bậc)
%   - 5 linh kiện THT cắm thẳng đứng: J1, J2, D1, K1, C1
%   - 3 đầu cắm dây cắm NGANG vào socket góc vuông đã hàn sẵn ở 3 cạnh mạch:
%       P1 terminal plug-in 3 cực bước 5.08 mm (dây tải relay)  -> cạnh -x
%       P2 JST-XH 3 cực bước 2.5 mm (cảm biến)                   -> cạnh +y
%       P3 Dupont 4 chân bước 2.54 mm (UART nạp code)            -> cạnh -y
% Mỗi linh kiện có hệ {C}: z_C ngược hướng cắm (chân/tiếp điểm đi theo -z_C), thân nằm ở z_C >= 0.
%   c.T    : ^PCB T_C khi đã cắm xong
%   c.type : 'V' cắm thẳng đứng, 'H' cắm ngang
%   c.pins : tọa độ chân/tiếp điểm trong mặt x_C-y_C;  c.len: độ sâu cắm (m)
%   c.c    : khe hở mỗi bên giữa chân và lỗ (m). Linh kiện đứng: theo IPC-2222 mức B,
%            lỗ = đường chéo/đường kính chân + 0.20 mm  ->  c = 0.10 mm (J: chân vuông 0.64, D1: 0.5 vuông,
%            K1: chân dẹt ~1.0x0.5 (ước lượng), lỗ 1.3; C1: chân tròn 0.6, lỗ 0.8).
%            Connector ngang: vùng bắt nhờ mép vát dẫn hướng của socket (ước lượng 0.15-0.30 mm).
%   c.body = [rộng theo x_C, cao theo y_C], c.h: dài theo z_C
%   c.grip : bề rộng vật kẹp giữa 2 ngón;  c.hg: khoảng cách TCP -> gốc {C} dọc z_C
%   c.F    : lực cắm danh định (N)
mm = 1e-3;
M.size = [80 60]*mm; M.thick = 1.6*mm;
M.fid  = [3 3; 77 3; 3 57]'*mm;
M.smd  = [ 20 50 6.5 3.5 1.8;  50 52 3.0 1.4 1.1;  30 52 2.7 1.6 1.1;  55 24 2.0 1.25 0.6];
M.smd(:,1:5) = M.smd(:,1:5)*mm;
% socket góc vuông đã hàn sẵn (chỉ để vẽ và tính va chạm): [x y z dx dy dz] mm, hệ PCB
M.sockets = [ 6   33  5.0 12.0 16.0 10.0;      % S1 terminal 3P
             40   56  3.5 11.0  8.0  7.0;      % S2 JST-XH 3P
             66    4  2.5 11.0  8.0  5.0]*mm;  % S3 Dupont 4P
Rz = @(t) [cos(t) -sin(t) 0; sin(t) cos(t) 0; 0 0 1];
TV = @(x, y, rot) [Rz(deg2rad(rot)) [x; y; 0]*mm; 0 0 0 1];
TH = @(R, x, y, z) [R [x; y; z]*mm; 0 0 0 1];
R_mx = [0 0 -1; -1 0 0; 0 1 0];                   % z_C = -x_PCB, y_C = +z_PCB
R_py = [-1 0 0; 0 0 1; 0 1 0];                    % z_C = +y_PCB
R_my = [1 0 0; 0 0 -1; 0 1 0];                    % z_C = -y_PCB

hdr = ((1:15) - 8)*2.54;
C = struct('ref',{},'name',{},'type',{},'T',{},'pins',{},'len',{},'c',{},'body',{},'h',{}, ...
           'sym',{},'color',{},'grip',{},'hg',{},'F',{});
%          ref   tên                   loại  tư thế                    chân                       sâu  khe hở thân         dài  đx    màu               lực
C(1) = mk('J1', 'Header cái 1x15',     'V', TV(37.78, 12.0, 0),  [hdr; zeros(1,15)],          3.0, 0.0975, [38.1 2.54], 8.5,  pi,   [0.15 0.15 0.15], 5);
C(2) = mk('J2', 'Header cái 1x15',     'V', TV(37.78, 37.4, 0),  [hdr; zeros(1,15)],          3.0, 0.0975, [38.1 2.54], 8.5,  pi,   [0.15 0.15 0.15], 5);
C(3) = mk('D1', 'LED đỏ 5 mm',         'V', TV(10.0, 18.0, 0),   [1.27 -1.27; 0 0],           3.0, 0.096,  [5.8 5.8],   8.6,  2*pi, [0.85 0.10 0.10], 1);
C(4) = mk('K1', 'Relay SRD-05VDC',     'V', TV(66.0, 28.0, 90),  [-7 -5 -5 7 7; 0 -6 6 -6 6], 3.0, 0.09,   [19.2 15.6], 15.8, 2*pi, [0.20 0.35 0.75], 5);
C(5) = mk('C1', 'Tụ hóa 470uF/16V',    'V', TV(10.0, 50.0, 90),  [2.5 -2.5; 0 0],             3.0, 0.10,   [10 10],     16.0, 2*pi, [0.10 0.20 0.55], 2);
C(6) = mk('P1', 'Terminal plug 3P 5.08','H', TH(R_mx, 0, 33, 5.0), [-5.08 0 5.08; 0 0 0],     6.0, 0.30,   [15.2 9.0],  14.0, 2*pi, [0.10 0.55 0.25], 24);
C(7) = mk('P2', 'JST-XH 3P',           'H', TH(R_py, 40, 60, 3.5), [-2.5 0 2.5; 0 0 0],       5.0, 0.20,   [9.9 5.8],   10.0, 2*pi, [0.95 0.95 0.92], 8);
C(8) = mk('P3', 'Dupont 1x4',          'H', TH(R_my, 66, 0, 2.5),  [-3.81 -1.27 1.27 3.81; 0 0 0 0], 6.0, 0.15, [10.2 2.6], 14.0, 2*pi, [0.10 0.10 0.10], 7);
M.comp = C;

    function c = mk(ref, name, type, T, pins, len, cl, body, h, sym, col, F)
        c.ref = ref; c.name = name; c.type = type; c.T = T;
        c.pins = pins*mm; c.len = len*mm; c.c = cl*mm;
        c.body = body(:)*mm; c.h = h*mm; c.sym = sym; c.color = col; c.F = F;
        if type == 'V'
            c.grip = c.body(2); c.hg = c.h - 3*mm;      % kẹp 2 mặt bên hẹp, cách đỉnh thân 3 mm
        else
            c.grip = c.body(1); c.hg = c.h - 4*mm;      % kẹp 2 mặt bên theo x_C, ở phần đuôi đầu cắm
        end
    end
end

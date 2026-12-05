function [B, names] = env_boxes(P, T_PCB, obst)
% ENV_BOXES  Vật cản dạng hộp thẳng trục (AABB), mỗi hàng [cx cy cz hx hy hz]
%   obst : struct mảng (T, c) các linh kiện đang nằm yên (trên khay hoặc đã cắm) là vật cản
if nargin < 3, obst = struct('T', {}, 'c', {}); end
M = P.pcb_model;
B = zeros(0,6); names = {};
[B, names] = addbox(B, names, P.fixture.c, P.fixture.size, 'băng chuyền');
pc = T_PCB * [M.size(:)/2; -M.thick/2; 1];
[B, names] = addbox(B, names, pc(1:3), [M.size(:) + 0.004; M.thick], 'tấm mạch');
zb = pc(3) - M.thick/2;
[B, names] = addbox(B, names, [pc(1:2); (0.04 + zb)/2], [M.size(:) - 0.01; zb - 0.04], 'bàn nâng');
for k = 1:size(M.sockets, 1)
    s = M.sockets(k,:); T = T_PCB * [eye(3) s(1:3)'; 0 0 0 1];
    [B, names] = addbox(B, names, T(1:3,4), abs(T_PCB(1:3,1:3))*s(4:6)', sprintf('socket %d', k));
end
[B, names] = addbox(B, names, P.tray.c, P.tray.size, 'khay');
[B, names] = addbox(B, names, P.cam.pos, [0.06 0.06 0.05], 'camera trên');
dp = P.cam.pole - P.cam.pos(1:2);
[B, names] = addbox(B, names, [(P.cam.pole + P.cam.pos(1:2))/2; P.cam.pos(3) + 0.035], [abs(dp) + 0.03; 0.02], 'tay đỡ camera');
[B, names] = addbox(B, names, [P.cam.pole; P.cam.pos(3)/2 + 0.02], [0.04; 0.04; P.cam.pos(3) + 0.04], 'cột camera');
[B, names] = addbox(B, names, P.traycam.pos, [0.06 0.06 0.05], 'camera khay');
[B, names] = addbox(B, names, [P.traycam.pole; P.traycam.pos(3)/2 + 0.02], [0.04; 0.04; P.traycam.pos(3) + 0.04], 'cột camera khay');
dp = P.traycam.pole - P.traycam.pos(1:2);
[B, names] = addbox(B, names, [(P.traycam.pole + P.traycam.pos(1:2))/2; P.traycam.pos(3) + 0.035], [abs(dp) + 0.03; 0.02], 'tay đỡ camera khay');
[B, names] = addbox(B, names, P.upcam.pos + [0; 0; 0.02], [0.05; 0.05; 0.04], 'camera nhìn lên');
[B, names] = addbox(B, names, [P.bin(1:2); P.bin(3)/2 + 0.002], [0.08; 0.08; P.bin(3)], 'thùng loại');
yd = P.pcb.origin(2) + P.conv.dy_div + M.size(2)/2;
[B, names] = addbox(B, names, [P.reject.x_body; yd; 0.06], [0.09; 0.03; 0.04], 'xi lanh gạt NG');
[B, names] = addbox(B, names, P.reject.table_c, P.reject.table_size, 'bàn mạch NG');
pn = P.calib.pin;
[B, names] = addbox(B, names, [pn(1:2); pn(3)/2], [0.014; 0.014; pn(3)], 'mũi chuẩn');
for i = 1:numel(obst)
    c = obst(i).c; T = obst(i).T;
    ctr = T * [0; 0; c.h/2; 1];
    ext = abs(T(1:3,1:3)) * [c.body; c.h];
    [B, names] = addbox(B, names, ctr(1:3), ext, c.ref);
end
end

function [B, names] = addbox(B, names, c, s, nm)
B = [B; c(:)' s(:)'/2];
names{end+1} = nm;
end

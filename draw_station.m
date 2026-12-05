function H = draw_station(ax, P, nb)
% DRAW_STATION  Vẽ trạm: bàn, băng chuyền (chốt chặn, bàn nâng, má kẹp), các tấm mạch (lỗ, socket,
% fiducial, SMD), khay, 3 camera, thùng loại, robot 6 bậc và các linh kiện động.
%   nb : số tấm mạch trên băng. Mỗi tấm là một hgtransform H.board(j) vẽ ở tư thế danh định ^0T_PCB0;
%        update_station đặt H.board(j).Matrix = dịch băng * lệch thực * hạ/nâng.
if nargin < 3, nb = 1; end
M = P.pcb_model; nc = numel(M.comp);
T0 = transl_rotz(P.pcb.origin, P.pcb.rot);
cla(ax); hold(ax, 'on');
try, ax.Interactions = []; catch, end
try, disableDefaultInteractivity(ax); catch, end
axis(ax, 'equal'); grid(ax, 'on'); box(ax, 'on');
xl = [-0.15 0.75]; yl = [-0.66 0.70];
xlim(ax, xl); ylim(ax, yl); zlim(ax, [0 0.90]);
view(ax, 35, 25); xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)'); zlabel(ax, 'Z (m)');
H.ax = ax; H.P = P; H.nb = nb; H.T0 = T0;
% mặt bàn
patch(ax, 'XData', xl([1 2 2 1]), 'YData', yl([1 1 2 2]), 'ZData', [0 0 0 0], ...
      'FaceColor', [0.93 0.93 0.93], 'EdgeColor', 'none');
% băng chuyền
fx = P.fixture;
cube(ax, fx.c - [0; 0; 0.002], 0, fx.size - [0; 0; 0.004], [0.55 0.55 0.6], 1);
cube(ax, [fx.c(1:2); 2*fx.c(3) - 0.001], 0, [fx.size(1) - 0.02; fx.size(2) - 0.01; 0.002], [0.18 0.18 0.2], 1);
[xr, yr, zr] = cylinder(0.02, 16);
for yy = fx.c(2) + [-1 1]*fx.size(2)/2
    surf(ax, fx.c(1) + fx.size(1)/2*(2*zr - 1), yy + xr, fx.c(3) + yr, 'FaceColor', [0.4 0.4 0.45], 'EdgeColor', 'none');
end
quiver3(ax, fx.c(1) + 0.09, -0.50, 0.045, 0, 0.18, 0, 0, 'Color', [0.1 0.4 0.9], 'LineWidth', 2, 'MaxHeadSize', 0.8);
text(ax, fx.c(1) + 0.09, -0.40, 0.06, 'băng chuyền', 'Color', [0.1 0.4 0.9], 'FontSize', 8);
% bàn nâng (đẩy mạch lên khỏi mặt băng), chốt chặn, má kẹp
H.liftT = patch(ax, 'Vertices', nan(8,3), 'Faces', box_faces(), 'FaceColor', [0.45 0.5 0.6], 'EdgeColor', [0.25 0.3 0.35]);
H.stop = patch(ax, 'Vertices', nan(8,3), 'Faces', box_faces(), 'FaceColor', [0.85 0.1 0.1], 'EdgeColor', [0.4 0 0]);
H.clampL = patch(ax, 'Vertices', nan(8,3), 'Faces', box_faces(), 'FaceColor', [0.95 0.55 0.1], 'EdgeColor', [0.5 0.3 0]);
H.clampR = patch(ax, 'Vertices', nan(8,3), 'Faces', box_faces(), 'FaceColor', [0.95 0.55 0.1], 'EdgeColor', [0.5 0.3 0]);
set_clamp(H, P, T0, false, true);
% các tấm mạch (+ linh kiện đã cắm của tấm đó, vẽ trong hệ danh định)
H.board = gobjects(1, nb); H.bcp = gobjects(nb, nc); H.bpin = gobjects(1, nb); H.bset = false(1, nb);
for j = 1:nb
    H.board(j) = hgtransform('Parent', ax);
    draw_board(H.board(j), P, T0);
    for i = 1:nc
        H.bcp(j,i) = patch('Parent', H.board(j), 'Vertices', nan(8,3), 'Faces', box_faces(), ...
            'FaceColor', M.comp(i).color, 'EdgeColor', [0.05 0.05 0.05]);
    end
    H.bpin(j) = line('Parent', H.board(j), 'XData', nan, 'YData', nan, 'ZData', nan, 'Color', [0.75 0.75 0.78], 'LineWidth', 1.2);
end
% khay linh kiện + camera khay
cube(ax, P.tray.c, 0, P.tray.size, [0.75 0.65 0.45], 1);
for k = 1:numel(P.tray.slot_x)
    text(ax, P.tray.slot_x(k), P.tray.slot_y - 0.045, 0.025, M.comp(k).ref, 'FontSize', 7, 'HorizontalAlignment', 'center');
end
cam_on_pole(ax, P.traycam.pos, P.traycam.pole, P.tray.z_seat, 0.06, 'camera khay');
% camera trên (định vị mạch)
cam_on_pole(ax, P.cam.pos, P.cam.pole, P.pcb.origin(3), 0.05, 'camera trên');
% camera nhìn lên (soi chân)
uc = P.upcam.pos;
cube(ax, uc + [0; 0; 0.02], 0, [0.05; 0.05; 0.04], [0.15 0.15 0.18], 1);
[xc, yc, zc] = cylinder(0.012, 16);
surf(ax, uc(1) + xc, uc(2) + yc, uc(3) + 0.04 + 0.01*zc, 'FaceColor', [0.2 0.4 0.9], 'EdgeColor', 'none');
for a2 = [1 1; 1 -1; -1 -1; -1 1]'
    line(ax, uc(1) + [0 0.02*a2(1)], uc(2) + [0 0.02*a2(2)], [uc(3) + 0.05, P.upcam.z_tcp - 0.03], ...
         'Color', [0.3 0.5 1], 'LineStyle', ':');
end
text(ax, uc(1) + 0.04, uc(2), 0.06, 'camera nhìn lên', 'Color', [0.2 0.4 0.9], 'FontSize', 8);
% cơ cấu gạt mạch NG (xi lanh khí nén phía -x cuối băng) + bàn chứa mạch NG (phía +x)
rj = P.reject; yd = P.pcb.origin(2) + P.conv.dy_div + M.size(2)/2; zb0 = 2*fx.c(3);
cube(ax, rj.table_c, 0, rj.table_size, [0.85 0.35 0.30], 1);
text(ax, rj.table_c(1), rj.table_c(2) + 0.08, 0.06, 'bàn mạch NG', 'Color', [0.7 0.1 0.1], 'FontSize', 8, 'HorizontalAlignment', 'center');
cube(ax, [rj.x_body; yd; zb0 + 0.012], 0, [0.09; 0.03; 0.024], [0.55 0.58 0.62], 1);     % thân xi lanh
H.rod = patch(ax, 'Vertices', nan(8,3), 'Faces', box_faces(), 'FaceColor', [0.8 0.8 0.82], 'EdgeColor', [0.4 0.4 0.4]);
H.plate = patch(ax, 'Vertices', nan(8,3), 'Faces', box_faces(), 'FaceColor', [0.95 0.75 0.10], 'EdgeColor', [0.5 0.35 0]);
H.yd = yd; H.zb0 = zb0;
% mũi chuẩn hiệu chuẩn TCP (cột + đỉnh nhọn)
pn = P.calib.pin;
cube(ax, [pn(1:2); (pn(3) - 0.012)/2], 0, [0.012; 0.012; pn(3) - 0.012], [0.45 0.45 0.5], 1);
[xc2, yc2, zc2] = cylinder([0.004 0], 12);
surf(ax, pn(1) + xc2, pn(2) + yc2, pn(3) - 0.012 + 0.012*zc2, 'FaceColor', [0.85 0.75 0.2], 'EdgeColor', 'none');
text(ax, pn(1), pn(2) - 0.03, pn(3) + 0.02, 'mũi chuẩn', 'FontSize', 7, 'Color', [0.4 0.4 0.4]);
% thùng loại (hộp hở miệng)
bc = P.bin; bs = 0.08; bh = bc(3);
cube(ax, [bc(1:2); 0.001], 0, [bs; bs; 0.002], [0.5 0.1 0.1], 1);
for s = [1 -1]
    cube(ax, [bc(1) + s*bs/2; bc(2); bh/2], 0, [0.003; bs; bh], [0.75 0.2 0.2], 0.6);
    cube(ax, [bc(1); bc(2) + s*bs/2; bh/2], 0, [bs; 0.003; bh], [0.75 0.2 0.2], 0.6);
end
text(ax, bc(1), bc(2) + 0.06, bh + 0.02, 'thùng loại', 'Color', [0.7 0.1 0.1], 'FontSize', 8, 'HorizontalAlignment', 'center');
% robot
H.rob = draw_robot(ax, P);
light(ax, 'Position', [0.6 -1.0 1.5], 'Style', 'infinite');
H.trace = plot3(ax, nan, nan, nan, '-', 'Color', [0.8 0.1 0.6], 'LineWidth', 1);
% linh kiện động (trên khay / trên tay / đã cắm trên mạch đang lắp)
H.body = gobjects(1, nc); H.pins = gobjects(1, nc);
for i = 1:nc
    H.body(i) = patch(ax, 'Vertices', nan(8,3), 'Faces', box_faces(), 'FaceColor', M.comp(i).color, 'EdgeColor', [0.05 0.05 0.05]);
    H.pins(i) = plot3(ax, nan, nan, nan, '-', 'Color', [0.75 0.75 0.78], 'LineWidth', 1.5);
end
% linh kiện trong thùng loại
H.nbinmax = 12; H.binb = gobjects(1, H.nbinmax);
for k = 1:H.nbinmax
    H.binb(k) = patch(ax, 'Vertices', nan(8,3), 'Faces', box_faces(), 'FaceColor', [0.5 0.5 0.5], 'EdgeColor', [0.05 0.05 0.05]);
end
H.title = title(ax, '');
end

function cam_on_pole(ax, pos, pole, zt, hw, lbl)
cube(ax, pos, 0, [0.06; 0.06; 0.05], [0.15 0.15 0.15], 1);
line(ax, pole(1)*[1 1], pole(2)*[1 1], [0 pos(3) + 0.035], 'Color', [0.4 0.4 0.4], 'LineWidth', 4);
line(ax, [pole(1) pos(1)], [pole(2) pos(2)], (pos(3) + 0.035)*[1 1], 'Color', [0.4 0.4 0.4], 'LineWidth', 3);
for s = [1 1; 1 -1; -1 -1; -1 1]'
    line(ax, pos(1) + [0 hw*s(1)], pos(2) + [0 hw*s(2)], [pos(3) - 0.025 zt], 'Color', [0.3 0.5 1], 'LineStyle', ':');
end
text(ax, pos(1), pos(2), pos(3) + 0.07, lbl, 'Color', [0.2 0.4 0.9], 'FontSize', 8, 'HorizontalAlignment', 'center');
end

function cube(par, c, yaw, sz, col, alpha)
[V, Fc] = box_vertices(c, yaw, sz);
patch('Parent', par, 'Vertices', V, 'Faces', Fc, 'FaceColor', col, 'FaceAlpha', alpha, 'EdgeColor', col*0.6);
end

function draw_board(par, P, T_PCB)
% tấm mạch + lỗ (linh kiện đứng) + socket (connector nằm ngang) + fiducial + SMD
M = P.pcb_model; nc = numel(M.comp);
pcbc = T_PCB * [M.size(:)/2; -M.thick/2; 1];
patch('Parent', par, 'Vertices', box_vertices(pcbc(1:3), atan2(T_PCB(2,1), T_PCB(1,1)), [M.size(:); M.thick]), ...
      'Faces', box_faces(), 'FaceColor', [0.05 0.45 0.20], 'EdgeColor', [0.02 0.25 0.1]);
X = []; Y = []; Z = [];
for i = 1:nc
    c = M.comp(i);
    if c.type == 'V'
        Th = T_PCB * c.T;
        h = Th * [c.pins; 1e-4*ones(1, size(c.pins,2)); ones(1, size(c.pins,2))];
        X = [X h(1,:)]; Y = [Y h(2,:)]; Z = [Z h(3,:)]; %#ok<AGROW>
    end
end
line('Parent', par, 'XData', X, 'YData', Y, 'ZData', Z, 'LineStyle', 'none', 'Marker', 'o', 'MarkerSize', 3, ...
     'MarkerFaceColor', [0.85 0.7 0.3], 'MarkerEdgeColor', [0.4 0.3 0.1]);
for k = 1:size(M.sockets, 1)
    s = M.sockets(k,:); pc = T_PCB * [s(1:3)'; 1];
    patch('Parent', par, 'Vertices', box_vertices(pc(1:3), atan2(T_PCB(2,1), T_PCB(1,1)), s(4:6)'), ...
          'Faces', box_faces(), 'FaceColor', [0.92 0.92 0.88], 'EdgeColor', [0.3 0.3 0.3]);
end
f = T_PCB * [M.fid; 1e-4*ones(1,3); ones(1,3)];
line('Parent', par, 'XData', f(1,:), 'YData', f(2,:), 'ZData', f(3,:), 'LineStyle', 'none', 'Marker', 'o', ...
     'MarkerSize', 6, 'MarkerFaceColor', [0.95 0.75 0.3], 'MarkerEdgeColor', 'k');
for j = 1:size(M.smd,1)
    s = M.smd(j,:); pc = T_PCB * [s(1); s(2); s(5)/2; 1];
    patch('Parent', par, 'Vertices', box_vertices(pc(1:3), 0, [s(3); s(4); s(5)]), 'Faces', box_faces(), ...
          'FaceColor', [0.2 0.2 0.2], 'EdgeColor', 'none');
end
end

function Fc = box_faces()
[~, Fc] = box_vertices([0 0 0], 0, [1 1 1]);
end

function C = calib_station(P, real)
% CALIB_STATION  Lắp đặt trạm (sinh sai lệch so với bản vẽ) + hiệu chuẩn và dạy hệ tọa độ cho robot.
%   real = true : lắp đặt có sai lệch, mọi phép đo có nhiễu;  false: lý tưởng (mọi thứ đúng bản vẽ)
%
%   B1. Hiệu chuẩn TCP (4 điểm): chạm đỉnh mũi chuẩn với 4 hướng tay kẹp khác nhau
%         p_k = p_tip - R_k*delta  (p_k: vị trí TCP robot ghi nhận, delta: TCP thật lệch so với bản vẽ)
%         -> bình phương tối thiểu cho [p_tip; delta]
%   B2. Hiệu chuẩn camera - robot (3 camera): robot đưa dấu chuẩn (gắn trên mặt bích, vị trí biết chính
%         xác nhờ gia công) tới lưới 3x3x2 điểm,
%         camera đo dấu chuẩn trong hệ camera -> khớp SVD -> ^0T_cam ước lượng
%   B3. Dạy hệ tọa độ khay và bàn nâng (3 điểm): chạm gốc, 1 điểm trên trục x, 1 điểm trong mặt phẳng
%   Kết quả dùng khi vận hành (sim6): sai số TCP còn lại, sai số còn lại của từng camera, hệ khay / bàn nâng.
if nargin < 2, real = true; end
M = P.pcb_model; I4 = eye(4); C.real = real;
Rd = [1 0 0; 0 -1 0; 0 0 -1];                  % tay kẹp hướng xuống
u = @(a) (2*rand(size(a)) - 1).*a;             % đều trong [-a, a]
if real, sg = 1; else, sg = 0; end
rep = @() sg*rep_err(P.robot.rep);
tn  = @() sg*P.calib.touch_sig*randn(3,1);

%% ---------- B0. Lắp đặt: thế giới thật khác bản vẽ ----------
C.delta = sg*u(P.install.tcp);                                       % TCP thật - TCP bản vẽ (hệ E)
T0 = transl_rotz(P.pcb.origin, P.pcb.rot);
cT = [P.tray.c(1:2); P.tray.c(3) + P.tray.size(3)/2];
C.Tdev_tray = about(cT, sg*u([P.install.fix_xy; P.install.fix_xy]), sg*u(P.install.fix_th));
C.Tdev_lift = about(T0(1:3,4), sg*u([P.install.fix_xy; P.install.fix_xy]), sg*u(P.install.fix_th));
Rup = eye(3);
Tcam_nom = {[P.cam.R P.cam.pos; 0 0 0 1], [P.cam.R P.traycam.pos; 0 0 0 1], [Rup P.upcam.pos; 0 0 0 1]};
camName = {'Camera trên (định vị mạch)', 'Camera khay', 'Camera nhìn lên (soi chân)'};
for k = 1:3
    ax = randn(3,1); ax = ax/norm(ax);
    Rdev = axang(ax, sg*u(P.install.cam_th));
    C.Tcam_true{k} = [Rdev sg*u(P.install.cam_xyz*[1;1;1]); 0 0 0 1] * Tcam_nom{k};
end

%% ---------- B1. Hiệu chuẩn TCP ----------
th = P.calib.tcp_tilt;
Rk = {Rd*rotx(th), Rd*rotx(-th), Rd*roty(th), Rd*roty(-th)};
A = zeros(12, 6); b = zeros(12, 1); C.tcp_touch = cell(1, 4);
for k = 1:4
    p_act = P.calib.pin;                                             % TCP thật chạm đỉnh mũi chuẩn
    p_bel = p_act - Rk{k}*C.delta + rep() + tn();                    % robot ghi nhận (theo TCP bản vẽ)
    A(3*k-2:3*k, :) = [eye(3) -Rk{k}]; b(3*k-2:3*k) = p_bel;
    C.tcp_touch{k} = [Rk{k} p_bel; 0 0 0 1];
end
x = A \ b; C.delta_est = x(4:6);
C.dt = C.delta - C.delta_est;                                        % sai số TCP còn lại (hệ E)
C.Ttcp = [eye(3) C.dt; 0 0 0 1];                                     % TCP thật = TCP robot tin * Ttcp

%% ---------- B2. Hiệu chuẩn camera - robot ----------
cen = {[T0(1:2,4) + T0(1:2,1:2)*M.size(:)/2; T0(3,4) + 0.03], ...
       [P.tray.c(1:2); P.tray.z_seat + 0.04], ...
       [P.upcam.pos(1:2); P.upcam.z_tcp]};
dz = {[0 0.03], [0 0.03], [-0.01 0.01]};
g = linspace(-P.calib.span, P.calib.span, P.calib.n_grid);
C.E = cell(1, 3); C.cam_err = zeros(1, 3); C.cam_pts = cell(1, 3);
for k = 1:3
    Bp = []; Yc = [];
    for z = dz{k}
        for gx = g
            for gy = g
                pb = cen{k} + [gx; gy; z];                           % vị trí dấu chuẩn robot tin
                xa = pb + rep();                                     % vị trí thật (dấu chuẩn trên mặt bích)
                y = C.Tcam_true{k} \ [xa; 1];
                Yc = [Yc, y(1:3) + sg*P.calib.cam_sig(k)*randn(3,1)]; %#ok<AGROW>
                Bp = [Bp, pb]; %#ok<AGROW>
            end
        end
    end
    [R, t] = fit_rigid_transform(Yc, Bp);
    Test = [R t; 0 0 0 1];
    C.E{k} = Test / C.Tcam_true{k};                                  % điểm thật x -> robot "thấy" E*x
    x0 = [cen{k}; 1]; e = C.E{k}*x0 - x0;
    C.cam_err(k) = norm(e(1:3)); C.cam_pts{k} = Bp;
end
C.E_top = C.E{1}; C.E_tray = C.E{2}; C.E_up = C.E{3};

%% ---------- B3. Dạy hệ tọa độ khay và bàn nâng ----------
% khay: gốc = góc (-x,-y) mặt trên khay; bàn nâng: gốc = góc mạch (chốt tựa trên bàn nâng)
xT = P.tray.c(1) - P.tray.size(1)/2 + 0.01; yT = P.tray.c(2) - P.tray.size(2)/2 + 0.01;
Ftray_nom = transl_rotz([xT; yT; cT(3)], 0);
fr = {Ftray_nom, T0}; Tdev = {C.Tdev_tray, C.Tdev_lift}; Lx = [0.30 0.08]; Ly = [0.08 0.06];
C.F_est = cell(1, 2); C.F_true = cell(1, 2); C.fix_err = zeros(2, 2); C.fix_pts = cell(1, 2);
for k = 1:2
    Ft = Tdev{k} * fr{k}; C.F_true{k} = Ft;
    loc = [0 Lx(k) 0; 0 0 Ly(k); 0 0 0; 1 1 1];
    pa = Ft * loc;                                                   % 3 điểm thật được chạm
    pr = zeros(3, 3);
    for j = 1:3, pr(:,j) = pa(1:3,j) - Rd*C.dt + rep() + tn(); end   % robot ghi nhận
    ex = (pr(:,2) - pr(:,1))/norm(pr(:,2) - pr(:,1));
    ez = cross(ex, pr(:,3) - pr(:,1)); ez = ez/norm(ez);
    ey = cross(ez, ex);
    C.F_est{k} = [ex ey ez pr(:,1); 0 0 0 1];
    D = C.F_est{k} \ Ft;
    C.fix_err(k,:) = [norm(D(1:2,4)), abs(atan2(D(2,1), D(1,1)))];
    C.fix_pts{k} = pr;
end
C.Ttray_est = C.F_est{1}; C.Tlift_est = C.F_est{2};

%% ---------- Nghiệm thu ----------
um = @(v) sprintf('%.0f µm', 1e6*v); mm = @(v) sprintf('%.2f mm', 1e3*v);
C.table = {};
okT = norm(C.dt) <= P.calib.tol_tcp;
C.table(end+1,:) = {'TCP (tâm kẹp)', mm(norm(C.delta)), mm(norm(C.delta_est)), um(norm(C.dt)), um(P.calib.tol_tcp), okT};
okC = false(1, 3);
for k = 1:3
    dpos = norm(C.Tcam_true{k}(1:3,4) - Tcam_nom{k}(1:3,4));
    okC(k) = C.cam_err(k) <= P.calib.tol_cam(k);
    C.table(end+1,:) = {camName{k}, mm(dpos), '-', um(C.cam_err(k)), um(P.calib.tol_cam(k)), okC(k)};
end
fn = {'Hệ tọa độ khay', 'Hệ tọa độ bàn nâng'}; okF = false(1, 2);
for k = 1:2
    d0 = Tdev{k} * fr{k}; dd = fr{k} \ d0;
    okF(k) = C.fix_err(k,1) <= P.calib.tol_fix && C.fix_err(k,2) <= P.calib.tol_fix_th;
    C.table(end+1,:) = {fn{k}, sprintf('%.2f mm, %.2f°', 1e3*norm(dd(1:2,4)), rad2deg(abs(atan2(dd(2,1), dd(1,1))))), '-', ...
        sprintf('%.0f µm, %.3f°', 1e6*C.fix_err(k,1), rad2deg(C.fix_err(k,2))), ...
        sprintf('%.1f mm, %.1f°', 1e3*P.calib.tol_fix, rad2deg(P.calib.tol_fix_th)), okF(k)};
end
C.ok = okT && all(okC) && all(okF);
C.anim = calib_anim(P, C, Rk, cen, dz, g);
end

%% ---------------------------------------------------------------
function A = calib_anim(P, C, Rk, cen, dz, g)
% Chuỗi chuyển động minh họa quy trình (theo tư thế robot tin, quỹ đạo khớp có kiểm tra va chạm)
Rd = [1 0 0; 0 -1 0; 0 0 -1]; T0 = transl_rotz(P.pcb.origin, P.pcb.rot);
B = env_boxes(P, T0);
W = {}; L = {};
for k = 1:4                                                          % B1: TCP
    Tt = [Rk{k} P.calib.pin; 0 0 0 1];
    Tu = Tt; Tu(1:3,4) = Tu(1:3,4) + 0.04*Tt(1:3,3)*(-1);
    W(end+1:end+2) = {Tu, Tt}; L(end+1:end+2) = {sprintf('B1 TCP: chạm mũi chuẩn, hướng %d/4', k)};
end
nm = {'B2 camera trên', 'B2 camera khay', 'B2 camera nhìn lên'};
for k = 1:3                                                          % B2: 3 camera (lưới 3x3, 2 độ cao)
    for z = dz{k}
        for gx = g
            for gy = g
                W{end+1} = [Rd cen{k} + [gx; gy; z]; 0 0 0 1]; L{end+1} = nm{k}; %#ok<AGROW>
            end
        end
    end
end
nmF = {'B3 dạy khay', 'B3 dạy bàn nâng'};
for k = 1:2                                                          % B3: 3 điểm mỗi đồ gá
    for j = 1:3
        Tt = [Rd C.fix_pts{k}(:,j); 0 0 0 1]; Tu = Tt; Tu(3,4) = Tu(3,4) + 0.04;
        W(end+1:end+2) = {Tu, Tt}; L(end+1:end+2) = {sprintf('%s: điểm %d/3', nmF{k}, j)};
    end
end
q = ik_pick6([Rd P.home; 0 0 0 1], P, P.q_ref0);
A.q = q; A.lbl = {'Vị trí chờ'}; A.t = 0; dtv = 0.04;
for w = 1:numel(W)
    [path, ok] = plan_joint_path6(q, W{w}, P, B);
    if ~ok
        [qf, okf] = ik_pick6(W{w}, P, q);
        if ~okf, continue; end
        [Tq, Cq] = quintic_time(q, zeros(P.n,1), qf, zeros(P.n,1), P, 0.3);
        path.Cs = {Cq}; path.Ts = Tq;
    end
    for tt = [dtv:dtv:sum(path.Ts), sum(path.Ts)]
        q = path_eval(path, tt);
        A.q(:,end+1) = q; A.lbl{end+1} = L{w}; A.t(end+1) = A.t(end) + dtv; %#ok<AGROW>
    end
end
end

function T = about(c, dxy, dth)
% dời dxy + xoay dth quanh trục z đi qua điểm c (sai lệch lắp đặt đồ gá)
Tc = [eye(3) c(:); 0 0 0 1];
T = Tc * transl_rotz([dxy(:); 0], dth) / Tc;
end

function e = rep_err(r)
v = randn(3,1); e = r*rand^(1/3)*v/norm(v);
end

function R = rotx(a), R = [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)]; end
function R = roty(a), R = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)]; end
function R = axang(k, a)
K = [0 -k(3) k(2); k(3) 0 -k(1); -k(2) k(1) 0];
R = eye(3) + sin(a)*K + (1 - cos(a))*K*K;
end

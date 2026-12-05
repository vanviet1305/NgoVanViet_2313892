function [L, R] = sim6(P, verbose, stopFcn)
% SIM6  Mô phỏng dây chuyền lắp ráp module ESP32 Relay với robot 6 bậc R-RRR-RR
%   Mỗi mạch: chờ mạch -> nâng & kẹp -> camera trên định vị (mạch dừng lệch)
%   Mỗi linh kiện (8): chụp khay -> đến khay -> hạ gắp -> kẹp -> nâng -> đến camera nhìn lên -> soi chân
%       (chân cong -> thùng loại -> gắp linh kiện khác)
%       -> đến mạch -> tiếp cận -> cắm (cảm biến lực; kẹt -> lùi lên -> dời theo xoắn ốc nhỏ -> cắm lại, tối đa 4 lần)
%       (cắm 5 lần vẫn kẹt -> rút -> thùng loại -> gắp linh kiện khác; 2 linh kiện kẹt ở cùng vị trí -> mạch NG)
%       -> nhả -> rút
%   Hết linh kiện: về chờ -> hạ bàn nâng, nhả mạch -> mạch ra, mạch sau vào.
if nargin < 2, verbose = false; end
if nargin < 3, stopFcn = []; end
M = P.pcb_model; nc = numel(M.comp); C = P.conv; nb = C.nb;
dt = P.dt; dec = P.dec;
ST = {'KHỞI ĐỘNG','CHỜ MẠCH','NÂNG & KẸP MẠCH','ĐỊNH VỊ MẠCH','CHỤP KHAY','ĐẾN KHAY','HẠ GẮP','KẸP', ...
      'NÂNG','ĐẾN CAMERA','SOI CHÂN','ĐẾN THÙNG LOẠI','BỎ LINH KIỆN','ĐẾN MẠCH','TIẾP CẬN','CẮM', ...
      'LÙI & DÒ XOẮN ỐC','NHẢ','RÚT LÊN','VỀ CHỜ','NHẢ MẠCH','MẠCH RA','HOÀN THÀNH','RÚT (HỎNG)'};
S.START=1; S.WAITB=2; S.CLAMP=3; S.LOCATE=4; S.SHOT=5; S.TOTRAY=6; S.DOWN=7; S.GRIP=8; S.LIFT=9;
S.TOCAM=10; S.INSP=11; S.TOBIN=12; S.DROP=13; S.TOBOARD=14; S.APP=15; S.INS=16; S.BACK=17;
S.RELEASE=18; S.RETRACT=19; S.HOME=20; S.UNCLAMP=21; S.OUT=22; S.DONE=23; S.RETFAIL=24;
JOINT = [S.TOTRAY S.TOCAM S.TOBIN S.TOBOARD S.HOME];
CART  = [S.DOWN S.LIFT S.APP S.INS S.BACK S.RETRACT S.RETFAIL];

T0 = transl_rotz(P.pcb.origin, P.pcb.rot);                 % tư thế danh định của mạch tại trạm
Rdown = [1 0 0; 0 -1 0; 0 0 -1];
T_home = [Rdown P.home; 0 0 0 1];
q = ik_pick6(T_home, P, P.q_ref0);
T_cam = [Rdown [P.upcam.pos(1:2); P.upcam.z_tcp]; 0 0 0 1];
T_bin = [Rdown [P.bin(1:2); P.bin(3) + 0.12]; 0 0 0 1];

nmax = ceil(P.Tmax*nb/dt) + 1; nf = ceil(nmax/dec);
F.t = zeros(1,nf); F.q = zeros(P.n,nf); F.st = zeros(1,nf); F.ci = zeros(1,nf);
F.grip = false(1,nf); F.carry = zeros(1,nf); F.placed = false(nc,nf); F.intray = true(nc,nf);
F.io = zeros(10,nf); F.xb = zeros(nb,nf); F.push = zeros(1,nf); F.yb = zeros(nb,nf); F.bi = zeros(1,nf); F.F = zeros(1,nf); F.ik = ones(nc,nf);
F.nbin = zeros(1,nf); F.lift = zeros(1,nf); F.p = zeros(3,nf);

io = struct('reject', false, 'pcb', false, 'start', false, 'clamp', false, 'grip', false, 'cam', false, 'done', false, ...
            'entry', false, 'stop', true, 'conv', true);
res = repmat(struct('ok', false, 'e_max', nan, 'dphi', nan, 'tilt', nan, 'depth', nan, 'tries', 0, ...
                    'rej_bent', 0, 'rej_jam', 0, 'gx', nan, 'F_max', 0, 't_done', nan, 'skipped', false), nb, nc);
b = 1; yb = C.dy_in*ones(1, nb); out = false(1, nb); rel = false(1, nb);
xb = zeros(1, nb); jr = 0; t_push0 = 0; push = 0;   % gạt NG: mạch đang gạt, thời điểm bắt đầu, độ duỗi xi lanh 0..1
t_arr = nan(1, nb); t_rel = nan(1, nb); ng = false(1, nb);
Ttrue = cell(1, nb); Hoff = cell(1, nb); Hdc = cell(1, nb);
% Sai số của robot: độ lặp lại (mỗi lần tiếp cận một khác) + sai số hiệu chuẩn camera-robot (cố định cả lần chạy)
% Kết quả lắp đặt + hiệu chuẩn (calib_station): thế giới thật lệch bản vẽ, robot dùng giá trị đã hiệu chuẩn
if isfield(P, 'cal') && ~isempty(P.cal), cal = P.cal; else, cal = calib_identity(); end
erep = zeros(3,1);
for j = 1:nb      % tư thế thực khi mạch dừng ở chốt chặn (lệch do quán tính, khe hở dẫn hướng)
    if P.pcb.err.on
        Ttrue{j} = cal.Tdev_lift * T0 * transl_rotz([P.pcb.err.dxy*(2*rand(2,1) - 1); 0], P.pcb.err.dth*(2*rand - 1));
    else
        Ttrue{j} = cal.Tdev_lift * T0;
    end
end
Tmeas = cell(1, nb); loc_err = zeros(2, nb);
inst = cell(nb, nc); Tpl = cell(nb, nc); binT = {}; binC = [];
placed = false(1, nc); intray = true(1, nc); lifted = false;
grip = false; carry = 0; i = 0; t_st = 0; st = S.START; seg = []; n_via = 0;
jamfail = zeros(1, nc);   % số linh kiện đã hỏng do KẸT tại mỗi vị trí (chân cong không tính)
 kins = ones(1, nc); I = []; ETa = []; ETe = []; Tk = struct(); ksp = 0;
dropReason = ''; Fz = 0; Fmax = 0; ev = {}; logev = @(t, s) sprintf('%7.2f s  %s', t, s);
dmin = inf; detmin = inf; use_v = zeros(P.n,1); qlim_ok = true;
Tm = T0; obst = struct('T', {}, 'c', {}); B = env_boxes(P, T0, tray_obst());
k = 0; kf = 0; ncart = 0;

while k < nmax
    k = k + 1; t = (k-1)*dt;
    if ~isempty(stopFcn) && mod(k, 2000) == 0     % cho phép bấm Dừng trong lúc tính
        drawnow; if stopFcn(), break; end
    end
    tau = t - t_st; qd = zeros(P.n,1); Fz = 0;
    % ---------- băng chuyền ----------
    for j = 1:nb
        if out(j), continue; end
        if j < b || rel(j)
            if ng(j), tgt = C.dy_div; else, tgt = C.dy_out; end
        elseif j == b, tgt = 0; elseif j == b + 1, tgt = C.dy_q; else, tgt = C.dy_in; end
        if j > 1 && ~out(j-1), tgt = min(tgt, yb(j-1) - C.gap); end
        if tgt > yb(j), yb(j) = min(yb(j) + C.v*dt, tgt); end
        if ~ng(j) && yb(j) >= C.dy_out - 1e-9, out(j) = true; end
        if ng(j) && rel(j) && jr == 0 && abs(yb(j) - C.dy_div) < 1e-9 && xb(j) == 0
            jr = j; t_push0 = t;                  % mạch NG tới cơ cấu gạt: DO_REJECT = 1
            ev{end+1} = logev(t, sprintf('Mạch %d (NG) tới cơ cấu gạt: DO_REJECT = 1, đẩy sang bàn NG', j));
        end
    end
    % xi lanh gạt NG: duỗi (đẩy mạch sang bàn NG) rồi thu về
    if jr > 0
        tp = t - t_push0; Tp = P.reject.t_push;
        if tp <= Tp, push = 0.5 - 0.5*cos(pi*tp/Tp); else, push = max(0, 0.5 + 0.5*cos(pi*(tp - Tp)/Tp)); end
        xb(jr) = max(xb(jr), push*P.reject.stroke - 0.025);   % tấm đẩy chạm mép mạch sau 25 mm hành trình
        if tp >= Tp, out(jr) = true; end              % mạch đã nằm trên bàn NG
        if tp >= 2*Tp, jr = 0; push = 0; end
    end
    io.reject = jr > 0 && (t - t_push0) <= P.reject.t_push;
    io.pcb = b <= nb && abs(yb(b)) < 1e-9;
    io.entry = b + 1 <= nb && abs(yb(b+1) - C.dy_q) < 1e-9;
    io.stop = ~(b > 1 && ~out(b-1) && yb(b-1) < 0.08);

    % ---------- máy trạng thái ----------
    switch st
        case S.START
            if tau >= P.t_start, io.start = true; st = S.WAITB; t_st = t; ev{end+1} = logev(t, 'DI_START = 1: bắt đầu'); end
        case S.WAITB
            if io.pcb
                st = S.CLAMP; t_st = t; io.clamp = true; io.done = false; t_arr(b) = t;
                placed = false(1,nc); intray = true(1,nc); jamfail(:) = 0;
                for ii = 1:nc, inst{b,ii} = {comp_instance(P, M.comp(ii))}; end   % khay mới được nạp
                ev{end+1} = logev(t, sprintf('Mạch %d/%d chạm chốt chặn: nâng bàn, DO_CLAMP = 1', b, nb));
            end
        case S.CLAMP
            if tau >= P.t_clamp
                lifted = true; st = S.LOCATE; t_st = t; io.cam = true;
                % sai lệch cụm lỗ (camera chỉ thấy fiducial, không thấy lệch này)
                Hoff{b} = zeros(2, nc);
                if P.pcb.err.on
                    Hoff{b} = P.pcb.hole_sig*randn(2, nc);
                    bad = rand(1, nc) < P.pcb.p_misdrill;
                    ang = 2*pi*rand(1, nc);
                    Hoff{b}(:, bad) = P.pcb.misdrill*[cos(ang(bad)); sin(ang(bad))];
                end
                % dung sai đường kính lỗ khoan (chỉ lỗ của linh kiện đứng; socket là chi tiết đúc)
                isV = [M.comp.type] == 'V';
                Hdc{b} = zeros(1, nc);
                if P.pcb.err.on, Hdc{b}(isV) = rand(1, sum(isV))*P.pcb.hole_dtol/2; end   % lỗ >= lỗ nhỏ nhất theo IPC
            end
        case S.LOCATE
            if tau >= P.t_locate
                [Tm, info] = locate_pcb(P, Ttrue{b}); Tm = cal.E_top * Tm; Tmeas{b} = Tm; io.cam = false;   % + sai số hiệu chuẩn camera
                loc_err(:,b) = [info.err; info.err_th];
                d0 = Ttrue{b}(1:3,4) - T0(1:3,4); th0 = atan2(Ttrue{b}(2,1), Ttrue{b}(1,1));
                ev{end+1} = logev(t, sprintf('Camera trên: mạch lệch (%.2f, %.2f) mm, %.2f°; sai số đo %.1f µm, %.3f°', ...
                    1e3*d0(1), 1e3*d0(2), rad2deg(th0), 1e6*info.err, rad2deg(info.err_th)));
                obst = struct('T', {}, 'c', {}); B = env_boxes(P, Tm, tray_obst());
                i = 1; st = S.SHOT; t_st = t;
            end
        case S.SHOT    % camera khay chụp, sinh linh kiện cụ thể, tính tư thế gắp
            if tau >= P.traycam.t
                c = M.comp(i);
                if numel(inst{b,i}) < kins(i), inst{b,i}{kins(i)} = comp_instance(P, c); intray(i) = true; end
                I = inst{b,i}{kins(i)};
                T_slot = slot_T(i);
                [Tpick, ETa] = grasp_model(P, c, T_slot, I, cal.E_tray, cal.Ttcp);
                ev{end+1} = logev(t, sprintf('Camera khay: %s lệch (%.1f, %.1f) mm, %.1f° trong ô', c.ref, ...
                    1e3*I.D(1,4), 1e3*I.D(2,4), rad2deg(atan2(I.D(2,1), I.D(1,1)))));
                inst{b,i}{kins(i)}.ETa = ETa;
                res(b,i).gx = ETa(1,4);
                Tk.pick = Tpick; Tk.pick_up = Tpick; Tk.pick_up(3,4) = P.z_safe;
                [st, t_st, seg, n_via, ev] = start_joint(S.TOTRAY, t, q, Tk.pick_up, P, B, n_via, ev, logev);
            end
        case S.TOCAM
        case S.INSP
            if tau >= P.upcam.t_insp
                c = M.comp(i);
                [ETe, info] = upcam_inspect(P, c, ETa, I);
                % camera đo linh kiện trong hệ robot (đã hiệu chuẩn) -> quy về TCP robot tin: bù luôn sai số TCP
                TEb = fk_robot(q, P); ETe = TEb \ (cal.E_up * TEb * cal.Ttcp * ETe);
                if info.reject
                    res(b,i).rej_bent = res(b,i).rej_bent + 1; dropReason = 'bent';
                    ev{end+1} = logev(t, sprintf('Soi chân %s: chân lệch %.2f mm khỏi vị trí chuẩn -> CHÂN CONG, bỏ vào thùng loại', c.ref, 1e3*max(info.resid)));
                    [st, t_st, seg, n_via, ev] = start_joint(S.TOBIN, t, q, T_bin, P, B, n_via, ev, logev);
                else
                    ev{end+1} = logev(t, sprintf('Soi chân %s: lệch trong kẹp %+.2f mm, chân đạt -> bù', c.ref, 1e3*ETa(1,4)));
                    Tk = ins_poses(P, cbel(c, i), Tm, ETe, 0, Tk);
                    ksp = 0; Fmax = 0;
                    [st, t_st, seg, n_via, ev] = start_joint(S.TOBOARD, t, q, Tk.up, P, B, n_via, ev, logev);
                end
            end
        case S.GRIP
            if tau >= P.t_grip
                grip = true; carry = i; intray(i) = false; io.grip = true; st = S.LIFT; t_st = t;
                B = env_boxes(P, Tm, [obst tray_obst()]);
                seg = cart_seg(fk_robot(q, P), Tk.pick_up, P.vz_max, P.az_max);
            end
        case S.DROP
            if tau >= P.t_rel
                TE = fk_robot(q, P); Tc = TE * ETa; Tc(3,4) = P.bin(3) + 0.003*numel(binT);
                binT{end+1} = Tc; binC(end+1) = i;
                grip = false; carry = 0; io.grip = false; kins(i) = kins(i) + 1;
                if strcmp(dropReason, 'jam'), jamfail(i) = jamfail(i) + 1; end
                if strcmp(dropReason, 'jam') && jamfail(i) >= P.max_attempts
                    % mạch NG: dừng lắp ngay, không cắm các vị trí còn lại (tránh tốn linh kiện, thời gian),
                    % đưa mạch ra để chuyển sang trạm sửa / phân loại
                    ng(b) = true; [res(b,i:nc).skipped] = deal(true);
                    ev{end+1} = logev(t, sprintf('%s kẹt không cắm được %d lần: mạch %d NG -> dừng lắp, %d vị trí chưa cắm, đưa mạch ra', ...
                        M.comp(i).ref, jamfail(i), b, nc - i + 1));
                    i = nc; io.cam = false;
                    [st, t_st, seg, n_via, ev] = start_joint(S.HOME, t, q, T_home, P, B, n_via, ev, logev);
                else
                    st = S.SHOT; t_st = t; io.cam = true;
                end
            end
        case S.RELEASE
            if tau >= P.t_rel
                c = M.comp(i); TE = TEact(fk_robot(q, P));   % tư thế THẬT của TCP
                Tpl{b,i} = TE * ETa; placed(i) = true; grip = false; carry = 0; io.grip = false;
                obst(end+1) = struct('T', Tpl{b,i}, 'c', c); res(b,i).t_done = t;
                pc = pin_check6(TE, cact(b, i), ETa, I.dpin, Thole(b, i));
                res(b,i).ok = pc.ok; res(b,i).e_max = pc.e_max; res(b,i).dphi = pc.dphi;
                res(b,i).tilt = pc.tilt; res(b,i).depth = pc.depth; res(b,i).F_max = Fmax;
                ev{end+1} = logev(t, sprintf('Cắm %s: e_max = %.1f µm (c = %.0f µm), %d lần cắm lại, F_max = %.1f N -> %s', ...
                    c.ref, 1e6*pc.e_max, 1e6*cact(b, i).c, res(b,i).tries, Fmax, ternary(pc.ok, 'ĐẠT', 'KHÔNG ĐẠT')));
                st = S.RETRACT; t_st = t;
                seg = cart_seg(TE, Tk.up, P.vz_max, P.az_max);
            end
        case S.UNCLAMP
            if tau >= P.t_clamp
                rel(b) = true; t_rel(b) = t; lifted = false; io.clamp = false;
                ev{end+1} = logev(t, sprintf('Hạ bàn nâng, nhả mạch %d%s', b, ternary(ng(b), ' (NG)', ' (OK)')));
                b = b + 1; placed = false(1,nc); intray = true(1,nc); kins(:) = 1;
                if b <= nb, st = S.WAITB; else, st = S.OUT; end
                t_st = t;
            end
        case S.OUT
            if all(out), st = S.DONE; ev{end+1} = logev(t, sprintf('Hoàn thành %d mạch', nb)); end
        case S.DONE
            break;
    end

    % ---------- chuyển động ----------
    if any(st == JOINT) && ~isempty(seg)
        [q, qd, done] = path_eval(seg, tau);
        if mod(k, 10) == 0, dmin = min(dmin, collision_check(q, P, B)); end
        if done
            seg = [];
            switch st
                case S.TOTRAY, st = S.DOWN; t_st = t; seg = cart_seg(fk_robot(q, P), Tk.pick, P.vz_max, P.az_max);
                case S.TOCAM, st = S.INSP; t_st = t; io.cam = true;
                case S.TOBIN, st = S.DROP; t_st = t;
                case S.TOBOARD, st = S.APP; t_st = t; erep = rep_err(); seg = cart_seg(fk_robot(q, P), Tk.app, P.vz_max, P.az_max);
                case S.HOME, st = S.UNCLAMP; t_st = t; io.done = true;
            end
        end
    elseif any(st == JOINT) && isempty(seg)
        % không lập được quỹ đạo: dừng tại chỗ (đã ghi nhật ký)
    elseif any(st == CART) && ~isempty(seg)
        [s, sd] = lspb_eval(seg.S, tau);
        pd = seg.p0 + seg.u*s; vd = [seg.u*sd; zeros(3,1)];
        [TE, Ts] = fk_robot(q, P);
        e = [pd - TE(1:3,4); orient_err(TE(1:3,1:3), seg.R)];
        J = zeros(6, P.n);
        for jj = 1:P.n
            zj = Ts(1:3,3,jj); pjj = Ts(1:3,4,jj); J(:,jj) = [cross(zj, TE(1:3,4) - pjj); zj];
        end
        dJ = det(J); detmin = min(detmin, abs(dJ));
        v = vd + P.K*e;
        if abs(dJ) < P.det_min, qd = J.'*((J*J.' + P.lambda^2*eye(6)) \ v); else, qd = J \ v; end
        sc = max(abs(qd)./P.qdmax); if sc > 1, qd = qd/sc; end
        q = q + qd*dt;
        if st == S.INS            % ---- mô hình tiếp xúc + cảm biến lực ----
            c = M.comp(i); TEn = fk_robot(q, P);
            pc = pin_check6(TEact(TEn), cact(b, i), ETa, I.dpin, Thole(b, i));
            if pc.pen > 0
                if pc.aligned, Fz = c.F*min(1, pc.pen/0.5e-3); else, Fz = P.force.k_jam*pc.pen; end
            end
            Fmax = max(Fmax, Fz);
            Flim = max(P.force.margin*c.F, c.F + 3);
            if Fz > Flim
                ksp = ksp + 1; res(b,i).tries = ksp;
                if ksp <= P.retry.n
                    if ksp == 1
                        ev{end+1} = logev(t, sprintf('Cắm %s: lực %.1f N > %.1f N -> KẸT (chân lệch %.0f µm), lùi lên, dời theo xoắn ốc nhỏ và cắm lại', ...
                            c.ref, Fz, Flim, 1e6*pc.e_max));
                    end
                    Tk = ins_poses(P, cbel(c, i), Tm, ETe, ksp, Tk); erep = rep_err();
                    st = S.BACK; t_st = t; seg = cart_seg(TEn, Tk.app, P.vz_max, P.az_max);
                else
                    res(b,i).rej_jam = res(b,i).rej_jam + 1; dropReason = 'jam';
                    ev{end+1} = logev(t, sprintf('Cắm %s: cắm %d lần vẫn kẹt -> rút ra, bỏ linh kiện', c.ref, P.retry.n + 1));
                    st = S.RETFAIL; t_st = t; seg = cart_seg(TEn, Tk.up, P.vz_max, P.az_max);
                end
                tau = 0;
            end
        end
        if ~isempty(seg) && tau >= seg.S.T
            % kết thúc đoạn thẳng: chờ sai số CLIK hội tụ rồi chuyển trạng thái
            TEn = fk_robot(q, P);
            if norm(seg.p1 - TEn(1:3,4)) < 2e-6 || tau > seg.S.T + 0.3
                seg = [];
                switch st
                    case S.DOWN, st = S.GRIP; t_st = t;
                    case S.LIFT, [st, t_st, seg, n_via, ev] = start_joint(S.TOCAM, t, q, T_cam, P, B, n_via, ev, logev);
                    case S.APP, st = S.INS; t_st = t; seg = cart_seg(TEn, Tk.ins, P.v_ins, P.a_ins);
                    case S.BACK, st = S.INS; t_st = t; seg = cart_seg(TEn, Tk.ins, P.v_ins, P.a_ins);
                    case S.INS, st = S.RELEASE; t_st = t;
                    case S.RETRACT, [st, t_st, seg, n_via, ev] = next_comp(t, q, n_via, ev);
                    case S.RETFAIL, [st, t_st, seg, n_via, ev] = start_joint(S.TOBIN, t, q, T_bin, P, B, n_via, ev, logev);
                end
            end
        end
    end
    if any(st == [S.TOCAM S.INSP S.SHOT]), io.cam = any(st == [S.INSP S.SHOT]); end
    use_v = max(use_v, abs(qd)./P.qdmax);
    qlim_ok = qlim_ok && all(q >= P.qmin - 1e-6 & q <= P.qmax + 1e-6);

    % ---------- ghi log ----------
    if mod(k-1, dec) == 0 && kf < nf
        kf = kf + 1;
        TE = fk_robot(q, P);
        F.t(kf) = t; F.q(:,kf) = q; F.st(kf) = st; F.ci(kf) = i; F.grip(kf) = grip; F.carry(kf) = carry;
        F.placed(:,kf) = placed'; F.intray(:,kf) = intray';
        F.io(:,kf) = [io.entry; io.pcb; io.start; io.conv; io.stop; io.clamp; io.cam; io.grip; io.done; io.reject];
        F.xb(:,kf) = xb'; F.push(kf) = push;
        F.yb(:,kf) = yb'; F.bi(kf) = b; F.F(kf) = Fz; F.ik(:,kf) = kins'; F.nbin(kf) = numel(binT);
        if st == S.CLAMP, lf = min(1, tau/P.t_clamp); elseif st == S.UNCLAMP, lf = max(0, 1 - tau/P.t_clamp); else, lf = double(lifted); end
        F.lift(kf) = lf;
        F.p(:,kf) = TE(1:3,4);
    end
end
fn = fieldnames(F);
for m = 1:numel(fn), F.(fn{m}) = F.(fn{m})(:,1:kf); end
L.F = F; L.ST = ST; L.P = P; L.ev = ev; L.T0 = T0; L.T_PCB = T0; L.Ttrue = Ttrue; L.Tmeas = Tmeas;
L.xb_final = xb; L.inst = inst; L.Hoff = Hoff; L.Hdc = Hdc; L.cal = cal; L.Tpl = Tpl; L.binT = binT; L.binC = binC; L.ng = ng;

% ---------- chỉ số ----------
R.res = res; R.nb = nb; R.ng = ng; R.loc_err = loc_err;
okm = reshape([res.ok], nb, nc);
R.n_ok = sum(okm(:)); R.rate = R.n_ok/(nb*nc);
R.fpy = sum(okm(:) & reshape([res.tries], [], 1) == 0 & reshape([res.rej_bent], [], 1) == 0 & reshape([res.rej_jam], [], 1) == 0)/(nb*nc);
R.n_bent = sum([res.rej_bent]); R.n_jamrej = sum([res.rej_jam]); R.n_retry = sum([res.tries] > 0);
R.n_ng = sum(ng); R.n_skip = sum([res.skipped]);
R.t_board = t_rel - t_arr; R.t_cycle = mean(R.t_board(~isnan(R.t_board)));
if nb >= 2, R.takt = mean(diff(t_rel)); else, R.takt = R.t_board(1) + abs(C.dy_q)/C.v; end
R.thr = 3600/R.takt; R.t_total = max(F.t);
R.dcoll_min = dmin; R.detJ_min = detmin; R.use_v = use_v; R.qlim_ok = qlim_ok; R.n_via = n_via;
R.F_max = max([res.F_max]);
% phân rã thời gian theo nhóm trạng thái
grp = {'Chờ mạch / băng chuyền', [S.START S.WAITB S.UNCLAMP S.OUT S.DONE]; 'Nâng, kẹp, định vị mạch', [S.CLAMP S.LOCATE]; ...
       'Chụp khay + gắp', [S.SHOT S.DOWN S.GRIP S.LIFT]; 'Soi chân (camera nhìn lên)', S.INSP; ...
       'Di chuyển khớp', [S.TOTRAY S.TOCAM S.TOBOARD S.HOME]; 'Tiếp cận + cắm + cắm lại', [S.APP S.INS S.BACK]; ...
       'Nhả + rút', [S.RELEASE S.RETRACT]; 'Xử lý lỗi (thùng loại)', [S.TOBIN S.DROP S.RETFAIL]};
dtf = dt*dec; R.cat_name = grp(:,1)';
R.t_cat = cellfun(@(g) dtf*sum(ismember(F.st, g)), grp(:,2))';
L.R = R;
if verbose, fprintf('%s\n', ev{:}); end

%% ----- hàm lồng -----
    function O = tray_obst()
        O = struct('T', {}, 'c', {});
        for ii = 1:nc
            if intray(ii), O(end+1) = struct('T', slot_T(ii), 'c', M.comp(ii)); end %#ok<AGROW>
        end
    end
    function cb = cbel(cc, ii)
        % tư thế linh kiện trên mạch mà ROBOT dùng: theo file thiết kế, hoặc theo điểm đã dạy (^PCB T_C)
        cb = cc;
        if isfield(P, 'taught') && ~isempty(P.taught) && ~isempty(P.taught.T{ii}), cb.T = P.taught.T{ii}; end
    end
    function T = TEact(TEb)
        % TCP thật = sai số lặp lại * TCP robot tin * sai số TCP còn lại sau hiệu chuẩn
        T = [eye(3) erep; 0 0 0 1] * TEb * cal.Ttcp;
    end
    function e = rep_err()
        % độ lặp lại ±rep: điểm ngẫu nhiên đều trong khối cầu bán kính rep
        e = zeros(3,1);
        if P.pcb.err.on
            u = randn(3,1); e = P.robot.rep*rand^(1/3)*u/norm(u);
        end
    end
    function cc = cact(bb, ii)
        cc = M.comp(ii); cc.c = cc.c + Hdc{bb}(ii);
    end
    function T = Thole(bb, ii)
        T = Ttrue{bb} * M.comp(ii).T * [eye(3) [Hoff{bb}(:, ii); 0]; 0 0 0 1];
    end
    function T = slot_T(ii)
        T = cal.Tdev_tray * transl_rotz([P.tray.slot_x(ii); P.tray.slot_y; P.tray.z_seat], 0);   % ô khay thật
    end
    function [st2, tst2, seg2, nv2, ev2] = next_comp(tt, qq, nv, evv)
        st2 = S.SHOT; tst2 = tt; seg2 = []; nv2 = nv; ev2 = evv;
        while true
            i = i + 1;
            if i > nc
                [st2, tst2, seg2, nv2, ev2] = start_joint(S.HOME, tt, qq, T_home, P, B, nv, evv, logev);
                return;
            end
            break;
        end
        io.cam = true;
    end
end

function [st, t_st, seg, n_via, ev] = start_joint(st_new, t, q, Tf, P, B, n_via, ev, logev)
[seg, ok, info] = plan_joint_path6(q, Tf, P, B);
st = st_new; t_st = t;
if ~ok
    if exist('OCTAVE_VERSION','builtin'), save('-v7','/tmp/fail.mat','q','Tf','B'); end
    ev{end+1} = logev(t, sprintf('Không tìm được quỹ đạo không va chạm (d = %.1f mm)', 1e3*info.dmin)); seg = [];
elseif info.via > 0
    n_via = n_via + 1;
    ev{end+1} = logev(t, sprintf('Tránh va chạm: thêm điểm trung gian ở z = %.2f m', info.via));
end
end

function seg = cart_seg(T0, T1, vmax, amax)
% Đoạn thẳng trong không gian thao tác: vị trí đi thẳng, hướng giữ bằng hướng đích
seg.p0 = T0(1:3,4); seg.p1 = T1(1:3,4); seg.R = T1(1:3,1:3);
Ls = norm(seg.p1 - seg.p0);
if Ls > 0, seg.u = (seg.p1 - seg.p0)/Ls; else, seg.u = zeros(3,1); end
seg.S = lspb_plan(Ls, vmax, amax);
end

function Tk = ins_poses(P, c, Tm, ETe, ksp, Tk)
% Tư thế cắm theo ^E T_C đo được; ksp > 0 (cắm lại lần ksp): dời theo điểm thứ ksp của xoắn ốc nhỏ
% (Archimedes bước đều: r_k = c*sqrt(k/pi), góc sqrt(4*pi*k) -> các điểm cách nhau ~c)
off = [0; 0];
if ksp > 0
    r = c.c*sqrt(ksp/pi); ang = sqrt(4*pi*ksp);
    off = r*[cos(ang); sin(ang)];
end
T_C = Tm * c.T * [eye(3) [off; 0]; 0 0 0 1];
zc = T_C(1:3,3);
Tk.ins = T_C / ETe;
Tk.app = Tk.ins; Tk.app(1:3,4) = Tk.ins(1:3,4) + (c.len + P.d_app)*zc;
if ksp == 0
    if c.type == 'V'
        Tk.up = Tk.ins; Tk.up(3,4) = P.z_safe;
    else
        Tk.up = Tk.ins; Tk.up(1:3,4) = Tk.ins(1:3,4) + (c.len + 0.04)*zc;
    end
end
end

function cal = calib_identity()
% chưa hiệu chuẩn / lý tưởng: thế giới đúng bản vẽ, robot biết chính xác
I4 = eye(4);
cal = struct('Tdev_tray', I4, 'Tdev_lift', I4, 'E_top', I4, 'E_tray', I4, 'E_up', I4, 'Ttcp', I4, 'ok', true, 'real', false);
end

function r = ternary(c, a, b)
if c, r = a; else, r = b; end
end

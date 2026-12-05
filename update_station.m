function update_station(H, L, kf, ntrace)
% UPDATE_STATION  Cập nhật robot, băng chuyền, bàn nâng, các tấm mạch và linh kiện tại khung hình kf
if nargin < 4, ntrace = 120; end
P = H.P; F = L.F; M = P.pcb_model; nc = numel(M.comp); T0 = H.T0;
q = F.q(:,kf); ci = min(max(F.ci(kf), 1), nc); bi = F.bi(kf); nb = size(F.yb, 1);
TE = update_arm(H, q, F.grip(kf), M.comp(ci).grip);

% ---- tư thế các tấm mạch: dịch băng * lệch thực (xuất hiện dần trong 40 mm cuối) * nâng/hạ
Mb = cell(1, nb); Ml = cell(1, nb);
for j = 1:min(H.nb, nb)
    dy = F.yb(j,kf);
    xbj = 0; if isfield(F, 'xb'), xbj = F.xb(j,kf); end
    vis = dy > P.conv.dy_in + 1e-6 && (dy < P.conv.dy_out - 1e-6 || xbj > 0);
    E = L.Ttrue{j} / T0;                                         % lệch thực so với danh định
    s = min(1, max(0, 1 + dy/0.04)); if dy > 0, s = 1; end
    E = interp_T(eye(4), E, s);
    if j == bi, lf = F.lift(kf); else, lf = 0; end
    Ml{j} = L.Ttrue{j} / T0;                                     % tư thế lúc được nâng & kẹp (khi cắm)
    Mb{j} = makehgtform('translate', [xbj dy -P.lift*(1 - lf)]) * E;
    set(H.board(j), 'Matrix', Mb{j}, 'Visible', onoff(vis));
    % linh kiện đã cắm của các tấm đã lắp xong: vẽ trong hệ danh định của tấm (một lần)
    if j < bi
        X = []; Y = []; Z = [];
        for i = 1:nc
            Tp = L.Tpl{j,i};
            if isempty(Tp), continue; end
            [V, x, y, z] = comp_shape(M.comp(i), Ml{j} \ Tp, inst_dpin(L, j, i));
            set(H.bcp(j,i), 'Vertices', V); X = [X; x]; Y = [Y; y]; Z = [Z; z]; %#ok<AGROW>
        end
        set(H.bpin(j), 'XData', X, 'YData', Y, 'ZData', Z);

    elseif j >= bi
        set(H.bcp(j,:), 'Vertices', nan(8,3)); set(H.bpin(j), 'XData', nan, 'YData', nan, 'ZData', nan);
    end
end
% xi lanh gạt NG: cần + tấm đẩy
if isfield(H, 'plate')
    ps = 0; if isfield(F, 'push'), ps = F.push(kf); end
    xr0 = P.reject.x_body + 0.045; xpl = xr0 + 0.005 + ps*P.reject.stroke;
    set(H.rod, 'Vertices', box_vertices([(xr0 + xpl)/2; H.yd; H.zb0 + 0.012], 0, [max(xpl - xr0, 0.002); 0.008; 0.008]));
    set(H.plate, 'Vertices', box_vertices([xpl + 0.003; H.yd; H.zb0 + 0.012], 0, [0.006; 0.07; 0.02]));
end
% bàn nâng và má kẹp, chốt chặn tại trạm
if bi <= nb, Tb = Mb{bi} * T0; lf = F.lift(kf); else, Tb = makehgtform('translate', [0 0 -P.lift]) * T0; lf = 0; end
zb = 2*P.fixture.c(3); zt = P.pcb.origin(3) - M.thick - P.lift*(1 - lf);
pc = T0 * [M.size(:)/2; 0; 1];
set(H.liftT, 'Vertices', box_vertices([pc(1:2); (zb + zt)/2 - 0.0005], 0, [M.size(:) - 0.012; max(zt - zb, 0.001)]));
set_clamp(H, P, Tb, F.io(6,kf) > 0, F.io(5,kf) > 0);

% ---- linh kiện động của tấm đang lắp
for i = 1:nc
    c = M.comp(i); I = cur_inst(L, bi, i, F.ik(i,kf)); dp = [];
    if ~isempty(I), dp = I.dpin; end
    if F.carry(kf) == i && ~isempty(I) && isfield(I, 'ETa') && ~isempty(I.ETa)
        T = TE * I.ETa;
    elseif F.placed(i,kf) && bi <= nb && ~isempty(L.Tpl{bi,i})
        T = Mb{bi} / Ml{bi} * L.Tpl{bi,i};
    elseif F.intray(i,kf)
        T = transl_rotz([P.tray.slot_x(i); P.tray.slot_y; P.tray.z_seat], 0);
        if isfield(L, 'cal') && isfield(L.cal, 'Tdev_tray'), T = L.cal.Tdev_tray * T; end
        if ~isempty(I), T = T * I.D; end
    else
        T = [];
    end
    if isempty(T)
        set(H.body(i), 'Vertices', nan(8,3)); set(H.pins(i), 'XData', nan, 'YData', nan, 'ZData', nan);
    else
        [V, X, Y, Z] = comp_shape(c, T, dp);
        set(H.body(i), 'Vertices', V); set(H.pins(i), 'XData', X, 'YData', Y, 'ZData', Z);
    end
end
% ---- thùng loại
nbin = min(F.nbin(kf), H.nbinmax);
for k = 1:H.nbinmax
    if k <= nbin
        c = M.comp(L.binC(k));
        set(H.binb(k), 'Vertices', comp_shape(c, L.binT{k}), 'FaceColor', c.color);
    else
        set(H.binb(k), 'Vertices', nan(8,3));
    end
end
k0 = max(1, kf - ntrace);
set(H.trace, 'XData', F.p(1,k0:kf), 'YData', F.p(2,k0:kf), 'ZData', F.p(3,k0:kf));
set(H.title, 'String', sprintf('t = %.2f s  |  mạch %d/%d  |  %s  |  linh kiện %d/%d: %s', F.t(kf), ...
    min(bi, P.conv.nb), P.conv.nb, L.ST{F.st(kf)}, ci, nc, M.comp(ci).ref));
end

function I = cur_inst(L, b, i, k)
I = [];
if b <= size(L.inst, 1) && ~isempty(L.inst{b,i}) && k <= numel(L.inst{b,i}), I = L.inst{b,i}{k}; end
end

function dp = inst_dpin(L, b, i)
dp = [];
if b <= size(L.inst, 1) && ~isempty(L.inst{b,i}), dp = L.inst{b,i}{end}.dpin; end
end

function T = interp_T(A, B, s)
% nội suy tư thế phẳng (dời + xoay quanh z)
th = s*atan2(B(2,1), B(1,1)); T = transl_rotz(s*B(1:3,4), th);
T = A*T;
end

function s = onoff(v)
if v, s = 'on'; else, s = 'off'; end
end

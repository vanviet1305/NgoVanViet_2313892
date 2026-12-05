function pcb_gui()
% PCB_GUI  Giao diện trạm robot 6 bậc R-RRR-RR cắm linh kiện THT + connector ngang lên mạch ESP32 Relay Node
%   Tab 0: Hiệu chuẩn & dạy (lắp đặt, hiệu chuẩn TCP, camera-robot, dạy hệ tọa độ khay / bàn nâng, nghiệm thu)
%   Tab 1: Mô phỏng (cảnh toàn trạm + cảnh phóng to vị trí cắm, đèn I/O)
%   Tab 2: Động học - Điều khiển khớp (bảng DH, thanh trượt từng khớp, ma trận 0Tx / i-1Ai, Jacobian)
%   Tab 3: Kết quả từng linh kiện     Tab 4: Nhật ký sự kiện
P0 = station_params(); M = P0.pcb_model; nc = numel(M.comp);
T_PCB0 = transl_rotz(P0.pcb.origin, P0.pcb.rot);
Tg0 = comp_targets6(P0, T_PCB0);
B0 = env_boxes(P0, T_PCB0);
T_home = [1 0 0 P0.home(1); 0 -1 0 P0.home(2); 0 0 -1 P0.home(3); 0 0 0 1];
qK = ik_pick6(T_home, P0, P0.q_ref0);                   % cấu hình đang hiển thị ở tab động học
L = []; Cal = []; stopFlag = false; ioPrev = []; stPrev = ''; tKin = tic;
PK = P0;                 % mô hình động học của tab Ch.4 (bảng DH có thể sửa)
selK = 0;                % khâu đang chọn để vẽ thông số DH

fig = uifigure('Name', 'Robot cắm linh kiện THT - ESP32 Relay Node', 'Position', [20 20 1500 900]);
g = uigridlayout(fig, [1 2]); g.ColumnWidth = {300, '1x'};

%% ================= bảng điều khiển bên trái =================
pn = uipanel(g, 'Title', 'Điều khiển mô phỏng');
gl = uigridlayout(pn, [21 2]); gl.RowHeight = [repmat({26}, 1, 9), repmat({22}, 1, 10), {26, '1x'}];
gl.RowSpacing = 5; gl.ColumnWidth = {'1x', 110};
uilabel(gl, 'Text', 'Tốc độ phát lại');
ddSp = uidropdown(gl, 'Items', {'0.5x', '1x', '2x', '4x'}, 'Value', '1x');
uilabel(gl, 'Text', 'Vận tốc cắm (mm/s)');
spV = uispinner(gl, 'Limits', [2 40], 'Step', 2, 'Value', 1e3*P0.v_ins);
uilabel(gl, 'Text', 'Số mạch trên băng');
spN = uispinner(gl, 'Limits', [1 10], 'Step', 1, 'Value', P0.conv.nb, 'RoundFractionalValues', 'on');
uilabel(gl, 'Text', 'Vận tốc băng (mm/s)');
spB = uispinner(gl, 'Limits', [50 500], 'Step', 50, 'Value', 1e3*P0.conv.v);
uilabel(gl, 'Text', 'Điều kiện làm việc');
ddTr = uidropdown(gl, 'Items', {'Thực tế', 'Lý tưởng'}, 'Value', 'Thực tế', 'ValueChangedFcn', @(~,~) invalidateCal());
uilabel(gl, 'Text', 'Tỉ lệ chân cong (%)');
spBent = uispinner(gl, 'Limits', [0 50], 'Step', 5, 'Value', 100*P0.tray.err.p_bent);
uilabel(gl, 'Text', 'Tọa độ linh kiện');
ddSrc = uidropdown(gl, 'Items', {'File thiết kế', 'Điểm đã dạy'}, 'Value', 'File thiết kế');
btRun = uibutton(gl, 'Text', '▶ Chạy mô phỏng', 'FontWeight', 'bold', 'ButtonPushedFcn', @onRun, 'Enable', 'off');
btRun.Layout.Column = [1 2];
uibutton(gl, 'Text', '■ Dừng', 'ButtonPushedFcn', @(~,~) setStop());
uibutton(gl, 'Text', '↻ Phát lại', 'ButtonPushedFcn', @onReplay);
lampName = {'DI_ENTRY (mạch ở chốt chờ)', 'DI_POS (mạch ở trạm)', 'DI_START', 'DO_CONV (motor băng)', ...
            'DO_STOP (chốt chặn)', 'DO_CLAMP (kẹp mạch)', 'DO_CAM', 'DO_GRIP (tay kẹp)', 'DO_DONE (xong mạch)', ...
            'DO_REJECT (gạt mạch NG)'};
nL = numel(lampName); lp = gobjects(1, nL);
for j = 1:nL
    uilabel(gl, 'Text', lampName{j}, 'FontSize', 11); lp(j) = uilamp(gl, 'Color', [0.5 0.5 0.5]);
end
lbSt = uilabel(gl, 'Text', 'Trạng thái: -', 'FontWeight', 'bold'); lbSt.Layout.Column = [1 2];
taRes = uitextarea(gl, 'Editable', 'off', 'FontName', 'Consolas', 'FontSize', 10.5);
taRes.Layout.Column = [1 2];

%% ================= các tab =================
tg = uitabgroup(g);
% --- Tab 0: Hiệu chuẩn & dạy hệ tọa độ (làm trước khi vận hành)
tC = uitab(tg, 'Title', 'Hiệu chuẩn & dạy');
gc = uigridlayout(tC, [4 2]); gc.ColumnWidth = {'1x', 560}; gc.RowHeight = {32, 30, 205, '1x'};
axC = uiaxes(gc); axC.Layout.Row = [1 4]; axC.Layout.Column = 1;
HC = draw_station(axC, P0, 1);
set(HC.board(1), 'Visible', 'off');             % chưa có mạch khi hiệu chuẩn
disableDefaultInteractivity(axC);
xlim(axC, [-0.15 0.75]); ylim(axC, [-0.45 0.70]); zlim(axC, [0 0.85]); view(axC, 35, 25);
update_arm(HC, qK, false, 0.01);
gcb = uigridlayout(gc, [1 2]); gcb.Padding = [0 0 0 0]; gcb.Layout.Row = 1; gcb.Layout.Column = 2;
uibutton(gcb, 'Text', '⚙ Lắp đặt + hiệu chuẩn + dạy', 'FontWeight', 'bold', 'ButtonPushedFcn', @onCalib);
uibutton(gcb, 'Text', '↻ Xem lại quá trình', 'ButtonPushedFcn', @(~,~) playCalib());
lbC = uilabel(gc, 'Text', 'Chưa hiệu chuẩn: bấm "Lắp đặt + hiệu chuẩn + dạy" trước khi chạy mô phỏng', ...
              'FontWeight', 'bold', 'FontColor', [0.75 0.1 0.1], 'WordWrap', 'on');
lbC.Layout.Row = 2; lbC.Layout.Column = 2;
tbC = uitable(gc, 'ColumnName', {'Hạng mục', 'Lắp lệch so với bản vẽ', 'Ước lượng', 'Sai số còn lại', 'Ngưỡng', 'Kết quả'}, ...
              'RowName', {}, 'FontSize', 11);
tbC.Layout.Row = 3; tbC.Layout.Column = 2;
% --- Dạy điểm lần đầu: jog robot ôm linh kiện trên MẠCH MẪU rồi lưu (lưu theo hệ mạch ^PCB T_C)
pT = uipanel(gc, 'Title', 'Dạy điểm lần đầu (mạch mẫu trên bàn nâng; robot cầm linh kiện mẫu đã soi camera nhìn lên)');
pT.Layout.Row = 4; pT.Layout.Column = 2;
gt = uigridlayout(pT, [7 6]); gt.RowHeight = [repmat({26}, 1, 6), {'1x'}]; gt.RowSpacing = 4;
gt.ColumnWidth = {95, 40, 40, 95, 40, '1x'};
uilabel(gt, 'Text', 'Điểm cần dạy');
ddP = uidropdown(gt, 'Items', {M.comp.ref}); ddP.Layout.Column = [2 3];
uibutton(gt, 'Text', 'Tới gần', 'Tooltip', 'Di chuyển nhanh tới gần linh kiện (còn lệch vài mm), sau đó jog tinh', ...
         'ButtonPushedFcn', @(~,~) teachNear());
btSave = uibutton(gt, 'Text', '💾 Lưu điểm', 'FontWeight', 'bold', 'ButtonPushedFcn', @(~,~) teachSave());
btSave.Layout.Column = [5 6];
jn = {'x', 'rx'; 'y', 'ry'; 'z', 'rz'};
for rr = 1:3
    for cc = 1:2
        kk = rr + 3*(cc - 1);
        uilabel(gt, 'Text', ['Jog ' jn{rr,cc}], 'HorizontalAlignment', 'right');
        uibutton(gt, 'Text', '−', 'ButtonPushedFcn', @(~,~) teachJog(kk, -1));
        bp = uibutton(gt, 'Text', '+', 'ButtonPushedFcn', @(~,~) teachJog(kk, +1));
        if cc == 2, bp.Layout.Column = 6; end
    end
end
uilabel(gt, 'Text', 'Bước (mm / °)');
spT = uispinner(gt, 'Limits', [0.01 10], 'Step', 0.01, 'Value', 0.5); spT.Layout.Column = [2 3];
lbDev = uilabel(gt, 'Text', 'Lệch so với linh kiện (qua kính lúp): -', 'FontWeight', 'bold'); lbDev.Layout.Column = [4 6];
uibutton(gt, 'Text', 'Đi tới điểm đã lưu', 'ButtonPushedFcn', @(~,~) teachGoto());
bx = uibutton(gt, 'Text', 'Xóa điểm', 'ButtonPushedFcn', @(~,~) teachDel()); bx.Layout.Column = [2 3];
ba = uibutton(gt, 'Text', 'Tự dạy cả 8 điểm (mô phỏng người vận hành)', 'ButtonPushedFcn', @(~,~) teachAuto());
ba.Layout.Column = [4 6];
tbT = uitable(gt, 'ColumnName', {'Linh kiện', 'Đã dạy', 'Lệch vị trí so với thiết kế (mm)', 'Lệch góc (°)', 'Thời điểm'}, ...
              'RowName', {}, 'FontSize', 10.5);
tbT.Layout.Row = 7; tbT.Layout.Column = [1 6];
fTP = fullfile(fileparts(mfilename('fullpath')), 'taught_points.mat');
TP = struct('T', {cell(1, nc)}, 'when', {repmat({''}, 1, nc)});
if exist(fTP, 'file'), try, S0 = load(fTP); TP = S0.TP; catch, end, end
qC = qK; Tm_gold = [];        % cấu hình robot ở tab hiệu chuẩn; tư thế mạch mẫu do camera đo
showTaught();
% --- Tab 1: Mô phỏng
t1 = uitab(tg, 'Title', 'Mô phỏng');
g1 = uigridlayout(t1, [1 2]); g1.ColumnWidth = {'2x', '1x'};
axM = uiaxes(g1); axZ = uiaxes(g1);
HM0 = draw_station(axM, P0, P0.conv.nb);
update_arm(HM0, qK, false, 0.01);        % robot ở vị trí chờ trước khi chạy
disableDefaultInteractivity(axM); disableDefaultInteractivity(axZ);

% --- Tab 2: Động học - Điều khiển khớp
tK = uitab(tg, 'Title', 'Động học - Điều khiển khớp');
gk = uigridlayout(tK, [3 2]); gk.ColumnWidth = {'1x', 520}; gk.RowHeight = {250, 262, '1x'};
axK = uiaxes(gk); axK.Layout.Row = [1 2]; axK.Layout.Column = 1;
HK = draw_station(axK, P0, 1);
set(HK.board(1), 'Matrix', eye(4));             % mạch ở tư thế danh định, đã nâng & kẹp
set_clamp(HK, P0, T_PCB0, true, true);
zt = P0.pcb.origin(3) - M.thick; pcm = T_PCB0 * [M.size(:)/2; 0; 1];
set(HK.liftT, 'Vertices', box_vertices([pcm(1:2); (zt + 2*P0.fixture.c(3))/2], 0, [M.size(:) - 0.012; zt - 2*P0.fixture.c(3)]));
disableDefaultInteractivity(axK);              % tắt datatip/hover: tránh vẽ lại liên tục khi di chuột
xlim(axK, [-0.15 0.62]); ylim(axK, [-0.40 0.55]); zlim(axK, [0 0.80]); view(axK, 40, 22);
fc = [0.85 0.1 0.1; 0.1 0.65 0.1; 0.1 0.3 0.9];
HK.frames = gobjects(P0.n + 1, 3); HK.flabel = gobjects(1, P0.n + 1);
for k = 1:P0.n + 1
    for a = 1:3
        HK.frames(k,a) = plot3(axK, nan, nan, nan, '-', 'Color', fc(a,:), 'LineWidth', 1.5);
    end
    HK.flabel(k) = text(axK, 0, 0, 0, sprintf('{%d}', k - 1), 'FontSize', 9, 'Interpreter', 'none');
end
Hd.d  = plot3(axK, nan, nan, nan, '-', 'Color', [0.1 0.3 0.9], 'LineWidth', 4);
Hd.a  = plot3(axK, nan, nan, nan, '-', 'Color', [0.9 0.1 0.1], 'LineWidth', 4);
Hd.th = plot3(axK, nan, nan, nan, '-', 'Color', [0.95 0.55 0.0], 'LineWidth', 2.5);
Hd.al = plot3(axK, nan, nan, nan, '-', 'Color', [0.55 0.1 0.75], 'LineWidth', 2.5);
Hd.td  = text(axK, 0, 0, 0, '', 'Color', [0.1 0.3 0.9], 'FontWeight', 'bold', 'Interpreter', 'none');
Hd.ta  = text(axK, 0, 0, 0, '', 'Color', [0.9 0.1 0.1], 'FontWeight', 'bold', 'Interpreter', 'none');
Hd.tth = text(axK, 0, 0, 0, '', 'Color', [0.85 0.45 0.0], 'FontWeight', 'bold', 'Interpreter', 'none');
Hd.tal = text(axK, 0, 0, 0, '', 'Color', [0.55 0.1 0.75], 'FontWeight', 'bold', 'Interpreter', 'none');
for i = 1:nc
    [Vc, Xc, Yc, Zc] = comp_shape(M.comp(i), transl_rotz([P0.tray.slot_x(i); P0.tray.slot_y; P0.tray.z_seat], 0));
    set(HK.body(i), 'Vertices', Vc); set(HK.pins(i), 'XData', Xc, 'YData', Yc, 'ZData', Zc);
end
% bảng DH
pDH = uipanel(gk, 'Title', 'Bảng DH: sửa trực tiếp a, α, d, θ; bấm vào một hàng để vẽ thông số khâu đó');
pDH.Layout.Row = 1; pDH.Layout.Column = 2;
gdh = uigridlayout(pDH, [2 2]); gdh.RowHeight = {'1x', 26}; gdh.ColumnWidth = {'1x', 170};
tbDH = uitable(gdh, 'ColumnName', {'i', 'a_i (m)', 'α_i (°)', 'd_i (m)', 'θ_i (°)', 'Biến khớp'}, 'RowName', {}, ...
               'ColumnEditable', [false true true true true false], ...
               'CellEditCallback', @onDHEdit, 'CellSelectionCallback', @onDHSelect);
tbDH.Layout.Column = [1 2];
lbDH = uilabel(gdh, 'Text', 'Bảng DH đang là bản thiết kế', 'FontSize', 11);
uibutton(gdh, 'Text', 'Khôi phục DH thiết kế', 'ButtonPushedFcn', @(~,~) resetDH());
% điều khiển từng khớp
pJ = uipanel(gk, 'Title', 'Điều khiển từng khớp');
pJ.Layout.Row = 2; pJ.Layout.Column = 2;
gj = uigridlayout(pJ, [8 3]); gj.ColumnWidth = {115, '1x', 90}; gj.RowHeight = repmat({24}, 1, 8); gj.RowSpacing = 3; gj.Padding = [8 4 8 4];
sl = gobjects(1, P0.n); ef = gobjects(1, P0.n);
for j = 1:P0.n
    lim = rad2deg([P0.qmin(j) P0.qmax(j)]);
    uilabel(gj, 'Text', P0.jname{j});
    sl(j) = uislider(gj, 'Limits', lim, 'Value', rad2deg(qK(j)), 'MajorTicks', [], ...
                     'ValueChangingFcn', @(s,e) setJoint(j, e.Value, 'slider'), ...
                     'ValueChangedFcn',  @(s,e) setJoint(j, e.Value, 'slider'));
    ef(j) = uieditfield(gj, 'numeric', 'Limits', lim, 'Value', rad2deg(qK(j)), 'ValueDisplayFormat', '%.2f°', ...
                        'ValueChangedFcn', @(s,e) setJoint(j, e.Value, 'edit'));
end
uibutton(gj, 'Text', 'Về vị trí chờ', 'ButtonPushedFcn', @(~,~) goHome());
ddT = uidropdown(gj, 'Items', [strcat({'Gắp '}, {M.comp.ref}), strcat({'Cắm '}, {M.comp.ref}), {'Camera nhìn lên', 'Thùng loại'}]);
uibutton(gj, 'Text', 'Đi tới (IK)', 'ButtonPushedFcn', @(~,~) goTarget());
lbK = uilabel(gj, 'Text', '', 'FontSize', 11, 'WordWrap', 'on'); lbK.Layout.Row = 8; lbK.Layout.Column = [1 3];
% ma trận biến đổi
pM = uipanel(gk, 'Title', 'Ma trận biến đổi');
pM.Layout.Row = 3; pM.Layout.Column = 2;
gm = uigridlayout(pM, [3 2]); gm.RowHeight = {26, '1x', 20}; gm.ColumnWidth = {'1x', 130};
gm.RowSpacing = 4; gm.Padding = [6 4 6 4];
matItems = {'⁰T₁', '⁰T₂', '⁰T₃', '⁰T₄', '⁰T₅', '⁰T₆ (TCP)', '⁰A₁', '¹A₂', '²A₃', '³A₄', '⁴A₅', '⁵A₆', '⁰T_PCB (danh định)'};
ddM = uidropdown(gm, 'Items', matItems, 'Value', '⁰T₆ (TCP)', 'ValueChangedFcn', @(~,~) refreshK(''));
ddF = uidropdown(gm, 'Items', {'Dạng số', 'Dạng ký hiệu'}, 'Value', 'Dạng số', 'ValueChangedFcn', @(~,~) showForm());
tbM = uitable(gm, 'ColumnName', {'cột 1', 'cột 2', 'cột 3', 'cột 4'}, 'RowName', {'1', '2', '3', '4'}, 'FontSize', 11);
tbM.Layout.Row = 2; tbM.Layout.Column = [1 2];
tbS = uitable(gm, 'ColumnName', {'cột 1', 'cột 2', 'cột 3', 'cột 4'}, 'RowName', {'1', '2', '3', '4'}, 'FontSize', 10, 'Visible', 'off');
tbS.Layout.Row = 2; tbS.Layout.Column = [1 2]; tbS.ColumnWidth = {125, 125, 62, 'auto'};
lbS = uilabel(gm, 'Text', '', 'FontSize', 11); lbS.Layout.Row = 3; lbS.Layout.Column = [1 2];
% jog theo không gian thao tác (dưới khung 3D)
pI = uipanel(gk, 'Title', 'Jog đầu kẹp theo không gian thao tác');
pI.Layout.Row = 3; pI.Layout.Column = 1;
gi = uigridlayout(pI, [1 2]); gi.ColumnWidth = {175, '1x'};
gjog = uigridlayout(gi, [7 3]); gjog.Layout.Row = 1; gjog.Layout.Column = 1; gjog.ColumnWidth = {44, '1x', 44}; gjog.RowHeight = repmat({24}, 1, 7); gjog.RowSpacing = 4;
jogName = {'x', 'y', 'z', 'rx', 'ry', 'rz'};
for jj0 = 1:6
    uibutton(gjog, 'Text', '−', 'ButtonPushedFcn', @(~,~) jog(jj0, -1));
    uilabel(gjog, 'Text', jogName{jj0}, 'HorizontalAlignment', 'center');
    uibutton(gjog, 'Text', '+', 'ButtonPushedFcn', @(~,~) jog(jj0, +1));
end
uilabel(gjog, 'Text', 'bước');
spJog = uispinner(gjog, 'Limits', [0.1 50], 'Step', 1, 'Value', 5);
uilabel(gjog, 'Text', 'mm, °');

t2 = uitab(tg, 'Title', 'Kết quả từng linh kiện');
g2 = uigridlayout(t2, [1 1]);
tb = uitable(g2, 'ColumnName', {'Mạch', 'Linh kiện', 'Kiểu', 'lệch trong kẹp Δx (mm)', 'loại chân cong', ...
                               'e_max (µm)', 'khe hở c (µm)', 'Δφ (°)', 'số lần cắm lại', 'loại do kẹt', 'F_max (N)', 'Kết quả'}, 'RowName', {});
t3 = uitab(tg, 'Title', 'Nhật ký sự kiện');
g3 = uigridlayout(t3, [1 1]);
taEv = uitextarea(g3, 'Editable', 'off', 'FontName', 'Consolas');

refreshK('');
xlim(axK, [-0.15 0.62]); ylim(axK, [-0.40 0.55]); zlim(axK, [0 0.80]); view(axK, 40, 22);

%% ================= callback: mô phỏng =================
    function setStop(), stopFlag = true; end

    function invalidateCal()
        Cal = []; btRun.Enable = 'off'; tbC.Data = {};
        lbC.Text = 'Đổi điều kiện làm việc: cần lắp đặt + hiệu chuẩn lại'; lbC.FontColor = [0.75 0.1 0.1];
    end

    function onCalib(~, ~)
        isReal = strcmp(ddTr.Value, 'Thực tế');
        lbC.Text = 'Đang lắp đặt và hiệu chuẩn...'; lbC.FontColor = [0.2 0.2 0.2]; drawnow;
        Cal = calib_station(P0, isReal);
        D = Cal.table; D(:,6) = cellfun(@(v) ifc(v, 'ĐẠT', 'KHÔNG ĐẠT'), D(:,6), 'UniformOutput', false);
        tbC.Data = D;
        if Cal.ok
            lbC.Text = sprintf('NGHIỆM THU ĐẠT (%s): có thể chạy mô phỏng', ddTr.Value); lbC.FontColor = [0 0.55 0];
            btRun.Enable = 'on';
        else
            lbC.Text = 'NGHIỆM THU KHÔNG ĐẠT: kiểm tra lắp đặt và hiệu chuẩn lại (bấm lại nút)'; lbC.FontColor = [0.75 0.1 0.1];
            btRun.Enable = 'off';
        end
        playCalib();
    end

    %% ---------- dạy điểm lần đầu ----------
    function ok = teachReady()
        ok = ~isempty(Cal) && Cal.ok;
        if ~ok, lbDev.Text = 'Cần hiệu chuẩn (nghiệm thu đạt) trước khi dạy điểm'; return; end
        if isempty(Tm_gold)                        % đặt mạch mẫu lên bàn nâng, camera trên đo
            Tg = Cal.Tdev_lift * T_PCB0;
            Tm_gold = Cal.E_top * locate_pcb(P0, Tg);
            set(HC.board(1), 'Visible', 'on', 'Matrix', Cal.Tdev_lift);
            for ii = 1:nc
                set(HC.bcp(1,ii), 'Vertices', comp_shape(M.comp(ii), T_PCB0 * M.comp(ii).T));
            end
        end
    end

    function Tt = trueGrasp(ii)
        % tư thế TCP THẬT cần đạt để ôm đúng linh kiện ii trên mạch mẫu
        Tt = (Cal.Tdev_lift * T_PCB0 * M.comp(ii).T) / etc_of(M.comp(ii));
    end

    function showDev()
        ii = find(strcmp({M.comp.ref}, ddP.Value));
        TEa = fk_robot(qC, P0) * Cal.Ttcp;          % TCP thật
        D = trueGrasp(ii) \ TEa;
        r = P0.teach.eye_res;
        dp = round(1e3*D(1:3,4)/ (1e3*r)) * r;    % qua kính lúp chỉ thấy tới ~0.02 mm
        ang = acos(max(-1, min(1, (trace(D(1:3,1:3)) - 1)/2)));
        lbDev.Text = sprintf('Lệch nhìn thấy: [%.2f %.2f %.2f] mm, %.2f°', 1e3*dp, rad2deg(ang));
        update_arm(HC, qC, true, M.comp(ii).grip);
    end

    function teachNear()
        if ~teachReady(), return; end
        ii = find(strcmp({M.comp.ref}, ddP.Value)); tg.SelectedTab = tC;
        e = randn(3,1); e = e/norm(e);
        Tn = trueGrasp(ii) / Cal.Ttcp * [eye(3) P0.teach.near_p*(2*rand(3,1) - 1); 0 0 0 1];
        Tn(1:3,1:3) = Tn(1:3,1:3) * expm_rot(e, P0.teach.near_th*(2*rand - 1));
        Tn(1:3,4) = Tn(1:3,4) - 0.003*Tn(1:3,3);  % dừng cao hơn 3 mm theo trục kẹp
        [q, ok] = ik_pick6(Tn, P0, qC, B0);
        if ok, qC = q; showDev(); else, lbDev.Text = 'Không tới được (IK)'; end
    end

    function teachJog(k, sgn)
        if ~teachReady(), return; end
        T = fk_robot(qC, P0); stp = spT.Value;
        if k <= 3
            T(k,4) = T(k,4) + sgn*stp*1e-3;
        else
            e = zeros(3,1); e(k-3) = 1;
            T(1:3,1:3) = expm_rot(e, sgn*deg2rad(stp)) * T(1:3,1:3);
        end
        [q, ok] = ik_pick6(T, P0, qC);
        if ok && norm(q - qC) < 0.5, qC = q; showDev(); else, lbDev.Text = 'Jog: ngoài vùng làm việc / giới hạn khớp'; end
    end

    function teachSave()
        if ~teachReady(), return; end
        ii = find(strcmp({M.comp.ref}, ddP.Value));
        % robot cầm LINH KIỆN MẪU đã soi qua camera nhìn lên (biết ^E T_C, gồm cả sai số TCP)
        % -> lưu tư thế linh kiện theo hệ mạch do camera trên đo: ^PCB T_C = (^0T_PCB)^-1 ^0T_E ^E T_C
        TP.T{ii} = Tm_gold \ (fk_robot(qC, P0) * Cal.Ttcp) * etc_of(M.comp(ii));
        TP.when{ii} = datestr(now, 'HH:MM:SS');
        saveTP(); showTaught();
        lbDev.Text = sprintf('Đã lưu điểm %s', M.comp(ii).ref);
    end

    function teachAuto()
        if ~teachReady(), return; end
        for ii = 1:nc                              % người vận hành căn qua kính lúp: còn lệch ~0.04 mm, ~0.1°
            e = randn(3,1); e = e/norm(e);
            Ta = trueGrasp(ii) * [expm_rot(e, P0.teach.op_sig_th*randn) P0.teach.op_sig_p*randn(3,1); 0 0 0 1];
            TP.T{ii} = Tm_gold \ Ta * etc_of(M.comp(ii));
            TP.when{ii} = datestr(now, 'HH:MM:SS');
        end
        saveTP(); showTaught(); lbDev.Text = 'Đã tự dạy 8 điểm (có sai số căn chỉnh của người vận hành)';
    end

    function teachGoto()
        if ~teachReady(), return; end
        ii = find(strcmp({M.comp.ref}, ddP.Value));
        if isempty(TP.T{ii}), lbDev.Text = 'Điểm này chưa được dạy'; return; end
        [q, ok] = ik_pick6(Tm_gold * TP.T{ii} / etc_of(M.comp(ii)), P0, qC, B0);
        if ok, qC = q; tg.SelectedTab = tC; showDev(); end
    end

    function teachDel()
        ii = find(strcmp({M.comp.ref}, ddP.Value));
        TP.T{ii} = []; TP.when{ii} = ''; saveTP(); showTaught();
    end

    function saveTP()
        try, save(fTP, 'TP'); catch, end
    end

    function showTaught()
        D = cell(nc, 5);
        for ii = 1:nc
            D{ii,1} = M.comp(ii).ref;
            if isempty(TP.T{ii})
                D(ii,2:5) = {'chưa', [], [], ''};
            else
                E = M.comp(ii).T \ TP.T{ii};
                D(ii,2:5) = {'rồi', round(1e3*norm(E(1:3,4)), 3), ...
                    round(rad2deg(acos(max(-1, min(1, (trace(E(1:3,1:3)) - 1)/2)))), 3), TP.when{ii}};
            end
        end
        tbT.Data = D;
    end

    function playCalib()
        if isempty(Cal), return; end
        tg.SelectedTab = tC; stopFlag = false; set(HC.board(1), 'Visible', 'off'); Tm_gold = [];
        A = Cal.anim; t0c = tic; k = 1; nK = size(A.q, 2); spd = 2;
        while k <= nK
            if isStopped(), break; end
            update_arm(HC, A.q(:,k), false, 0.01);
            title(axC, sprintf('%s   (t = %.1f s)', A.lbl{k}, A.t(k)), 'FontSize', 10);
            drawnow limitrate;
            kt = 1 + floor(toc(t0c)*spd/0.04);
            if kt <= k, pause(max(0, k*0.04/spd - toc(t0c))); k = k + 1; else, k = kt; end
        end
        qC = A.q(:,end); update_arm(HC, qC, false, 0.01);
        title(axC, 'Hoàn tất hiệu chuẩn và dạy hệ tọa độ - có thể dạy điểm linh kiện', 'FontSize', 10);
    end
    % Lưu ý: KHÔNG dùng @() stopFlag (hàm ẩn danh chụp giá trị stopFlag lúc tạo -> luôn false).
    % Hàm lồng isStopped đọc giá trị stopFlag hiện tại.
    function s = isStopped(), s = stopFlag || ~isvalid(fig); end


    function onRun(~, ~)
        if isempty(Cal) || ~Cal.ok
            taRes.Value = {'Chưa hiệu chuẩn / nghiệm thu không đạt: vào tab "Hiệu chuẩn & dạy".'}; return;
        end
        P = P0; P.cal = Cal; P.v_ins = spV.Value/1e3;
        if strcmp(ddSrc.Value, 'Điểm đã dạy')
            if any(cellfun(@isempty, TP.T))
                taRes.Value = {'Chưa dạy đủ 8 điểm: vào tab "Hiệu chuẩn & dạy" để dạy hoặc chọn "File thiết kế".'}; return;
            end
            P.taught = TP;
        end
        P.conv.nb = spN.Value; P.conv.v = spB.Value/1e3;
        isReal = strcmp(ddTr.Value, 'Thực tế');
        P.tray.err.on = isReal; P.pcb.err.on = isReal; P.tray.err.p_bent = spBent.Value/100;
        stopFlag = false;
        btRun.Enable = 'off'; taRes.Value = {'Đang tính toán... (bấm ■ Dừng để hủy)'}; drawnow;
        try
            [L, R] = sim6(P, false, @isStopped);
        catch err
            taRes.Value = {['Lỗi: ' err.message]}; btRun.Enable = 'on'; return;
        end
        btRun.Enable = 'on';
        if stopFlag, taRes.Value = {'Đã dừng tính toán.'}; L = []; return; end
        taRes.Value = strsplit(print_pcb_results(R, P), newline);
        taEv.Value = L.ev;
        D = cell(R.nb*nc, 12);
        for bb = 1:R.nb
            for ii = 1:nc
                r = R.res(bb,ii); c = M.comp(ii);
                if r.skipped, kq = 'BỎ (mạch NG)'; else, kq = ifc(r.ok, 'ĐẠT', 'KHÔNG'); end
                D((bb-1)*nc + ii,:) = {sprintf('%d', bb), c.ref, ifc(c.type == 'V', 'đứng', 'ngang'), 1e3*r.gx, ...
                    r.rej_bent, 1e6*r.e_max, 1e6*c.c, rad2deg(r.dphi), r.tries, r.rej_jam, r.F_max, kq};
            end
        end
        tb.Data = D;
        onReplay();
    end

    function onReplay(~, ~)
        if isempty(L), return; end
        stopFlag = false; ioPrev = -ones(nL, 1); stPrev = '';
        if tg.SelectedTab ~= tK, tg.SelectedTab = t1; end
        sp = str2double(strrep(ddSp.Value, 'x', ''));
        animate_pcb(L, axM, axZ, sp, @isStopped, @onFrame);
        if stopFlag && isvalid(fig), lbSt.Text = [lbSt.Text '  (đã dừng)']; end
    end

    function onFrame(kf)
        v = L.F.io(:,kf);
        for jj = 1:min(nL, numel(v))                 % chỉ cập nhật đèn khi đổi trạng thái (uilamp vẽ chậm)
            if v(jj) ~= ioPrev(jj)
                lp(jj).Color = ifc(v(jj) > 0, [0 0.85 0], [0.5 0.5 0.5]); ioPrev(jj) = v(jj);
            end
        end
        txt = sprintf('Mạch %d/%d: %s', min(L.F.bi(kf), L.P.conv.nb), L.P.conv.nb, L.ST{L.F.st(kf)});
        if ~strcmp(txt, stPrev), lbSt.Text = txt; stPrev = txt; end
        if tg.SelectedTab == tK && toc(tKin) > 0.25        % tab động học bám theo robot, tối đa 4 lần/s
            tKin = tic;
            qK = L.F.q(:,kf); refreshK('');
        end
    end

%% ================= callback: động học - điều khiển khớp =================
    function setJoint(j, val, src)
        qK(j) = deg2rad(val);
        refreshK(src, j);
    end

    function goHome()
        [q, ok] = ik_pick6(T_home, PK, qK);
        if ok, qK = q; end
        refreshK('');
        lbK.Text = 'Đã về vị trí chờ';
    end

    function goTarget()
        k = find(strcmp(ddT.Items, ddT.Value));
        Rd = [1 0 0; 0 -1 0; 0 0 -1];
        if k <= nc, T = Tg0(k).T_pick;
        elseif k <= 2*nc, T = Tg0(k - nc).T_ins;
        elseif k == 2*nc + 1, T = [Rd [P0.upcam.pos(1:2); P0.upcam.z_tcp]; 0 0 0 1];
        else, T = [Rd [P0.bin(1:2); P0.bin(3) + 0.12]; 0 0 0 1];
        end
        [q, ok] = ik_pick6(T, PK, qK, B0);
        if ok
            qK = q; refreshK('');
            a = T(1:3,3);
            lbK.Text = sprintf('IK: %s, p = [%.4f, %.4f, %.4f] m, trục kẹp a = [%.2f, %.2f, %.2f]', ddT.Value, T(1,4), T(2,4), T(3,4), a);
        else
            lbK.Text = 'Không có nghiệm IK trong giới hạn khớp';
        end
    end

    function jog(k, sgn)
        T = fk_robot(qK, PK);
        stp = spJog.Value;
        if k <= 3
            T(k,4) = T(k,4) + sgn*stp*1e-3;
        else                                   % xoay quanh trục hệ gốc đi qua TCP
            e = zeros(3,1); e(k-3) = 1; th = sgn*deg2rad(stp);
            K = [0 -e(3) e(2); e(3) 0 -e(1); -e(2) e(1) 0];
            T(1:3,1:3) = (eye(3) + sin(th)*K + (1 - cos(th))*K*K) * T(1:3,1:3);
        end
        [q, ok] = ik_pick6(T, PK, qK);
        if ok && norm(q - qK) > 0.5, ok = false; end      % tránh nhảy sang nhánh nghiệm khác
        if ok
            qK = q; refreshK('');
            lbK.Text = sprintf('Jog %s %s%.1f: IK có nghiệm', jogName{k}, ifc(sgn > 0, '+', '−'), stp);
        else
            lbK.Text = sprintf('Jog %s: ngoài vùng làm việc hoặc vượt giới hạn khớp', jogName{k});
        end
    end

    function onDHEdit(~, evt)
        r = evt.Indices(1); c = evt.Indices(2); v = evt.NewData;
        if ~isnumeric(v) || ~isscalar(v) || isnan(v), refreshK(''); return; end
        switch c
            case 2, PK.DH(r,1) = v;
            case 3, PK.DH(r,2) = deg2rad(v);
            case 4, PK.DH(r,3) = v;
            case 5, qK(r) = deg2rad(v) - PK.DH(r,4);      % sửa θ_i = đặt giá trị biến khớp
        end
        PK.a1 = PK.DH(1,1); PK.d1 = PK.DH(1,3); PK.a2 = PK.DH(2,1); PK.a3 = PK.DH(3,1);
        PK.d4 = PK.DH(4,3); PK.d5 = PK.DH(5,3); PK.d6 = PK.DH(6,3);
        HK.P = PK; rebuildArm();
        same = isequal(PK.DH, P0.DH);
        lbDH.Text = ifc(same, 'Bảng DH đang là bản thiết kế', 'Đã sửa bảng DH: robot vẽ theo bảng mới');
        refreshK('');
    end

    function showForm()
        sym = strcmp(ddF.Value, 'Dạng ký hiệu');
        tbM.Visible = ifc(sym, 'off', 'on'); tbS.Visible = ifc(sym, 'on', 'off');
    end

    function rebuildArm()
        % dựng lại hình khối tay máy theo bảng DH hiện tại (độ dài khâu a_i, d_i thay đổi)
        delete(HK.rob.patches(isvalid(HK.rob.patches)));
        delete([HK.rob.tf HK.rob.fing]);
        HK.rob = draw_robot(axK, PK);
    end

    function onDHSelect(~, evt)
        if isempty(evt.Indices), return; end
        selK = evt.Indices(1,1); refreshK('');
    end

    function resetDH()
        PK = P0; HK.P = PK; rebuildArm(); lbDH.Text = 'Bảng DH đang là bản thiết kế'; refreshK('');
    end

    function refreshK(src, jskip)
        if nargin < 2, jskip = 0; end
        q = qK;
        [TE, Ts] = update_arm(HK, q, false, M.comp(1).grip);
        dh_param_draw(Hd, Ts, PK.DH, q, PK.jtype, selK);
        % đồng bộ thanh trượt và ô nhập
        for jj = 1:P0.n
            v = min(max(rad2deg(q(jj)), sl(jj).Limits(1)), sl(jj).Limits(2));
            if ~(strcmp(src, 'slider') && jj == jskip), sl(jj).Value = v; end
            if ~(strcmp(src, 'edit') && jj == jskip), ef(jj).Value = v; end
        end
        % bảng DH
        D = cell(P0.n, 6);
        for ii = 1:P0.n
            th = PK.DH(ii,4) + q(ii);
            D(ii,:) = {sprintf('%d', ii), PK.DH(ii,1), rad2deg(PK.DH(ii,2)), PK.DH(ii,3), rad2deg(th), sprintf('θ%d', ii)};
        end
        tbDH.Data = D;
        % ma trận được chọn
        k = find(strcmp(matItems, ddM.Value)); n = P0.n;
        if k <= n
            T = Ts(:,:,k+1);
        elseif k <= 2*n
            ii = k - n;
            T = dh_matrix(PK.DH(ii,1), PK.DH(ii,2), PK.DH(ii,3), PK.DH(ii,4) + q(ii));
        else
            T = T_PCB0;
        end
        % dạng ký hiệu
        if k <= n
            Ssym = repmat({''}, 4, 4); Ssym{1,1} = sprintf('= %s', strjoin(arrayfun(@(m) sprintf('%dA%d', m-1, m), 1:k, 'UniformOutput', false), ' · '));
            if k == n
                Ssym(1:3,3) = {'c1 s234 s5 + s1 c5 ... (a)'; 's1 s234 s5 − c1 c5 ...'; '−c234 s5 ...'};
                lbS.Text = '⁰T₆ = ⁰A₁·¹A₂·…·⁵A₆; cột 3 là trục kẹp a, cột 4 là vị trí TCP';
            else
                lbS.Text = sprintf('⁰T%d là tích %d ma trận DH (xem từng ma trận ⁱ⁻¹Aᵢ ở danh sách)', k, k);
            end
        elseif k <= 2*n
            Ssym = dh_symbolic(ii, PK.DH(ii,1), PK.DH(ii,2), PK.DH(ii,3), PK.jtype(ii));
            lbS.Text = sprintf('%dA%d: thay a%d, α%d, d%d, θ%d của hàng %d bảng DH vào ma trận DH tổng quát', ii-1, ii, ii, ii, ii, ii, ii);
        else
            Ssym = repmat({''}, 4, 4); Ssym{1,1} = 'từ 3 fiducial';
            lbS.Text = '⁰T_PCB: tư thế danh định của tấm mạch (khi chạy: đo bằng camera từ 3 fiducial)';
        end
        tbS.Data = Ssym;
        T(abs(T) < 1e-12) = 0;
        tbM.Data = round(T, 4);
    end
end

function R = expm_rot(e, th)
% ma trận quay quanh trục đơn vị e một góc th (Rodrigues)
K = [0 -e(3) e(2); e(3) 0 -e(1); -e(2) e(1) 0];
R = eye(3) + sin(th)*K + (1 - cos(th))*K*K;
end

function c = ifc(cond, a, b)
if cond, c = a; else, c = b; end
end

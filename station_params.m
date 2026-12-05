function P = station_params()
% STATION_PARAMS  Thông số trạm cắm linh kiện THT (bản lý tưởng, theo tài liệu đặc tả)
% Đơn vị: m, rad, s. Hệ base {0} đặt tại chân đế robot trên mặt bàn (z = 0).

%% ===== Robot 6 DOF R-RRR-RR =====
% Mở rộng từ R-RRR-R: giữ đế, vai, khuỷu; khớp 2,3,4 song song; cổ tay có 2 đoạn lệch d4, d5
% (d4 < 0: cổ tay lệch về phía -z3, chọn để trục dụng cụ nằm ngang xa kỳ dị cổ tay tại trạm)
% (không phải cổ tay cầu), khớp 6 xoay dụng cụ.
P.n  = 6;
P.a1 = 0.05; P.d1 = 0.30; P.a2 = 0.35; P.a3 = 0.30; P.d4 = -0.09; P.d5 = 0.09; P.d6 = 0.10;
P.DH = [P.a1  pi/2  P.d1  0;
        P.a2  0     0     0;
        P.a3  0     0     0;
        0     pi/2  P.d4  0;
        0    -pi/2  P.d5  0;
        0     0     P.d6  0];
P.jtype = 'RRRRRR';
P.jname = {'θ1 (đế)', 'θ2 (vai)', 'θ3 (khuỷu)', 'θ4 (cổ tay 1)', 'θ5 (cổ tay 2)', 'θ6 (xoay kẹp)'};
P.qmin   = deg2rad([-170; -30; -165; -270; -270; -360]);
P.qmax   = deg2rad([ 170; 150;    0;  270;  270;  360]);
P.qdmax  = deg2rad([ 250; 250;  300;  400;  400;  500]);
P.qddmax = deg2rad([1000; 1000; 1200; 1600; 1600; 2000]);
P.q_ref0 = deg2rad([35; 40; -100; -30; 90; 0]);  % cấu hình tham chiếu (khuỷu trên)
P.K      = diag([40 40 40 40 40 40]);              % độ lợi CLIK (3 vị trí + 3 hướng)
P.lambda = 0.02; P.det_min = 0.004;

%% ===== Trạm làm việc (mục 3.1) =====
%  Băng chuyền chạy dọc trục y0 qua x0 = 0.40 m; mạch dừng tại trạm nhờ chốt chặn rồi được kẹp.
%  Khung băng chuyền đóng vai trò đồ gá (mặt băng z = 0.04 m = mặt dưới tấm mạch).
P.fixture.c  = [0.40; 0.01; 0.020];  P.fixture.size = [0.12; 1.26; 0.04];
P.conv.nb    = 2;                     % số mạch chạy qua trạm trong một lần mô phỏng
P.conv.v     = 0.20;                  % vận tốc băng chuyền (m/s), chạy liên tục
P.conv.dy_in = -0.36;                 % độ dời y của mạch khi vừa vào băng (so với vị trí trạm)
P.conv.dy_q  = -0.20;                 % vị trí chờ (chốt chặn thứ 2) của mạch kế tiếp
P.conv.dy_out = 0.86;                 % mạch OK rời băng tại đây (sang máy kế tiếp)
% Cơ cấu gạt mạch NG: xi lanh khí nén ở cuối băng (phía -x) đẩy mạch NG sang bàn chứa NG (phía +x)
P.conv.dy_div  = 0.78;                % vị trí dừng của mạch NG trước cơ cấu gạt
P.reject.x_body = 0.285;              % tâm thân xi lanh (x)
P.reject.stroke = 0.225;              % hành trình tấm đẩy (m)
P.reject.t_push = 0.8;                % thời gian đẩy ra (s), thu về cũng 0.8 s
P.reject.table_c = [0.615; 0.55; 0.02]; P.reject.table_size = [0.15; 0.13; 0.04];   % bàn chứa mạch NG
P.conv.gap   = 0.10;                  % khoảng cách tối thiểu giữa 2 mạch liên tiếp (m)
P.conv.t_stop = 0.3;                  % thời gian nâng / hạ chốt chặn
% Trạm đặt lệch về phương vị khoảng -30 độ so với robot (tránh kỳ dị cổ tay khi cắm ngang).
% Tại trạm có bàn nâng: mạch được nâng 50 mm khỏi mặt băng rồi kẹp (mặt dưới mạch z = 0.09 m)
% -> đủ chỗ cho cổ tay khi cắm connector nằm ngang ở mép mạch.
P.lift = 0.050;
P.pcb.origin = [0.36; -0.26; 0.0916];         % gốc hệ {PCB} danh định (góc dưới trái, mặt trên)
P.pcb.rot    = 0;                             % góc quay của {PCB} quanh z0
P.pcb.err.on  = true;                          % mạch dừng lệch tại chốt chặn
P.pcb.hole_sig  = 30e-6;   % sai lệch vị trí cụm lỗ so với fiducial (khoan/đột), sigma mỗi trục (IPC: ±75 µm)
P.pcb.p_misdrill = 0.02;   % xác suất một cụm lỗ bị lệch nặng (lỗi gia công)
P.pcb.misdrill  = 0.30e-3; % độ lệch khi lỗi gia công
P.pcb.hole_dtol = 0.15e-3; % dải dung sai đường kính lỗ thành phẩm 0.15 mm (±0.075): lỗ nhỏ nhất theo IPC, khe hở mỗi bên c .. c+75 µm
% Sai số của robot (cobot cỡ nhỏ, độ lặp lại ±0.03 mm) và sai số hiệu chuẩn camera-robot còn lại
P.robot.rep     = 0.03e-3;
% ===== Lắp đặt trạm & hiệu chuẩn (calib_station.m) =====
% Sai lệch lắp đặt so với bản vẽ (phân bố đều trong ±): robot KHÔNG biết, phải hiệu chuẩn / dạy lại
P.install.tcp     = [0.4; 0.4; 0.5]*1e-3;     % TCP thật lệch so với bản vẽ tay kẹp (theo x6, y6, z6)
P.install.fix_xy  = 2e-3;  P.install.fix_th = deg2rad(1);    % khay, bàn nâng lệch vị trí / góc
P.install.cam_xyz = 3e-3;  P.install.cam_th = deg2rad(1);    % 3 camera lệch vị trí / góc
% Quy trình hiệu chuẩn
P.calib.touch_sig = 15e-6;                    % sai số mỗi lần chạm (phát hiện tiếp xúc), 1 sigma
P.calib.tcp_tilt  = deg2rad(45);              % góc nghiêng tay kẹp khi chạm mũi chuẩn
P.calib.pin       = [0.22; -0.12; 0.08];      % đỉnh mũi chuẩn (cột cao 8 cm đặt trên bàn)
P.calib.n_grid    = 3;                        % lưới 3x3 điểm x 2 độ cao cho mỗi camera
% Hiệu chuẩn camera dùng tấm dấu chuẩn gắn trên MẶT BÍCH (gia công chính xác), không phụ thuộc TCP
P.calib.span      = 0.03;                     % nửa cạnh lưới (m)
P.calib.cam_sig   = [10e-6; 60e-6; 8e-6];     % nhiễu đo dấu chuẩn: camera trên / khay / nhìn lên
% Dạy điểm lần đầu: người vận hành jog robot ôm linh kiện trên mạch mẫu rồi lưu. Khe hở chỉ ~0.1 mm nên
% phải căn qua kính lúp / camera phóng to, bước jog 0.01 mm (căn bằng mắt thường ~0.1-0.2 mm là không đủ)
P.teach.op_sig_p  = 0.04e-3;                  % sai số vị trí khi "tự dạy" (mô phỏng người vận hành), 1 sigma
P.teach.op_sig_th = deg2rad(0.1);             % sai số góc
P.teach.near_p    = 1.5e-3; P.teach.near_th = deg2rad(3);   % nút "Tới gần": dừng lệch tối đa bấy nhiêu
P.teach.eye_res   = 0.02e-3;                  % độ phân giải khi nhìn qua kính lúp / camera phóng to
% Ngưỡng nghiệm thu
P.calib.tol_tcp   = 80e-6;                    % sai số TCP còn lại (phương pháp 4 điểm thường đạt < 0.1 mm)
P.calib.tol_cam   = [20e-6; 150e-6; 20e-6];   % sai số còn lại tại vùng làm việc của từng camera
P.calib.tol_fix   = 0.5e-3; P.calib.tol_fix_th = deg2rad(0.2);   % hệ tọa độ khay / bàn nâng
P.pcb.err.dxy = 3e-3;                          % lệch vị trí tối đa (m)
P.pcb.err.dth = deg2rad(5);                    % lệch góc tối đa (rad)
P.tray.c     = [0.12; 0.36; 0.010];  P.tray.size = [0.40; 0.10; 0.02];
P.tray.slot_x = -0.055 + 0.05*(0:7);            % 8 ô: 5 linh kiện THT + 3 đầu cắm
P.tray.slot_y = 0.36;
P.tray.z_seat = 0.02;                          % mặt tựa thân linh kiện trên khay
% Sai lệch linh kiện trong ô khay (tắt = bản lý tưởng, linh kiện nằm đúng tâm ô)
P.tray.err.on  = true;
P.tray.err.dxy = 5e-3;                         % lệch vị trí tối đa trong ô (m), phân bố đều
P.tray.err.dth = deg2rad(30);                  % lệch góc tối đa (rad)
P.tray.err.pin_sig = 8e-6;                     % sai lệch vị trí từng chân do chế tạo (m, 1 sigma)
P.tray.err.p_bent  = 0.05;                     % xác suất 1 linh kiện THT có chân cong
P.tray.err.bent    = [0.3 0.8]*1e-3;           % độ lệch đầu chân cong (m)
% Camera trên khay: định vị từng linh kiện trước khi gắp (độ chính xác thấp, chỉ để gắp)
P.traycam.pos   = [0.12; 0.36; 0.80];
P.traycam.pole  = [0.12; 0.60];
P.traycam.sig_p = 0.10e-3;                     % nhiễu vị trí (m)
P.traycam.sig_th = deg2rad(0.3);               % nhiễu góc
P.traycam.t = 0.3;                             % thời gian chụp (s)
P.bin = [0.30; 0.45; 0.03];                    % thùng loại linh kiện lỗi
% Camera nhìn lên (up-looking): đo tư thế linh kiện trong tay kẹp để bù khi cắm
P.upcam.on   = true;                           % chỉ dùng khi P.tray.err.on = true
P.upcam.pos  = [0.30; 0.20; 0.00];             % đặt trên mặt bàn, nhìn thẳng lên
P.upcam.z_tcp = 0.12;                          % độ cao TCP khi dừng soi chân
P.upcam.sig_p = 6e-6;                          % nhiễu đo vị trí từng chân (m, 1 sigma)
P.upcam.bent_tol = 0.10e-3;                    % chân lệch khỏi vị trí suy từ thân quá ngưỡng này -> loại
P.upcam.sig_body = 20e-6; P.upcam.sig_body_th = deg2rad(0.05);   % nhiễu đo viền thân
P.upcam.sig_th = deg2rad(0.05);                % nhiễu đo góc
P.upcam.t_insp = 0.3;                          % thời gian dừng chụp (s)
P.cam.pos   = [0.40; -0.23; 0.70];              % camera nhìn thẳng xuống (cao hơn khuỷu robot)
P.cam.R     = [0 1 0; 1 0 0; 0 0 -1];          % ^0R_C: z_C hướng xuống
P.cam.f     = 5300; P.cam.u0 = 640; P.cam.v0 = 480;   % ~0.125 mm/pixel trên mặt mạch
P.cam.pole = [0.68; -0.23];
P.cam.sig_px = 0.05;                           % nhiễu tọa độ ảnh (pixel, 1 sigma)
P.home      = [0.25; 0.18; 0.15];              % TCP vị trí chờ
P.z_safe    = 0.15;                            % độ cao di chuyển an toàn của TCP

%% ===== Chuyển động (mục 5.1) =====
P.vz_max = 0.20; P.az_max = 2.0;     % hạ / nâng khi gắp, nhả
P.v_ins  = 0.010; P.a_ins = 0.10;    % cắm chậm 10 mm/s
P.d_app  = 0.005;                    % đầu chân cách mặt mạch 5 mm ở điểm tiếp cận
P.pin_len = 0.003;                   % chân thò dưới mặt tựa thân 3 mm
P.grip_top = 0.003;                  % TCP thấp hơn đỉnh thân 3 mm
P.t_clamp = 0.5; P.t_locate = 0.5; P.t_grip = 0.3; P.t_rel = 0.3; P.t_start = 0.2;
% Cảm biến lực cổ tay, mô hình kẹt chân, cắm lại theo xoắn ốc nhỏ
P.force.k_jam  = 3e4;                % độ cứng khi chân tì mép lỗ (N/m) = 30 N/mm
P.force.margin = 1.5;                % ngưỡng kẹt = max(1.5*F_danh_định, F_danh_định + 3 N)
P.retry.n = 4;                       % kẹt -> lùi lên, cắm lại tối đa 4 lần, mỗi lần dời theo xoắn ốc nhỏ (tổng tối đa 5 lần cắm,
                                     % phủ bán kính ~1.1c ≈ 110 µm quanh điểm cắm); vẫn kẹt -> loại linh kiện ngay
P.max_attempts = 2;                  % số linh kiện KẸT (cắm 5 lần vẫn không vào) tối đa tại một vị trí trước khi đánh dấu mạch NG; linh kiện loại do chân cong không tính

%% ===== Va chạm (mục 6) =====
P.coll.margin = 0.005;               % khoảng cách tối thiểu 5 mm
P.coll.radius = [0.045; 0.040; 0.034; 0.030; 0.028];   % O1-O2, O2-O3, O3-O4, O4-O5, bộ kẹp
P.coll.tool_cut = 0.03;              % bỏ đoạn ngón kẹp (được phép chạm linh kiện)
P.coll.z_via = [0.22 0.30];

%% ===== Mô phỏng =====
P.dt = 0.005; P.Tmax = 120; P.dec = 4;      % Tmax cho MỖI mạch
P.pcb_model = pcb_model();
end

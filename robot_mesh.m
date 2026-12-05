function G = robot_mesh(P)
% ROBOT_MESH  Hình khối hiển thị của tay máy 6 bậc R-RRR-RR, mỗi phần tử: frame (0 = đế,
% 1..6 = hệ {i}, 7/8 = ngón kẹp gắn với {6}), V (đỉnh trong hệ đó), F (mặt), c (màu).
%   {1}: x1 hướng kính, y1 hướng lên, z1 = trục khớp 2     {2}, {3}: khâu nằm dọc -x_i, z_i = trục khớp
%   {4}: z4 = trục khớp 5      {5}: z5 = trục khớp 6      {6}: gốc tại TCP, ngón kẹp tách theo y6
cW = [0.93 0.93 0.95];   % vỏ khâu (trắng xám)
cD = [0.22 0.24 0.27];   % vỏ động cơ khớp (xám đậm)
cO = [0.96 0.52 0.10];   % viền nhấn (cam)
G = struct('frame', {}, 'V', {}, 'F', {}, 'c', {});

% ----- đế cố định (hệ {0})
mk(0, cyl(0.11, 0, 0.02, 'z'), cD);
mk(0, cyl(0.075, 0.02, P.d1 - 0.12, 'z'), cW);
mk(0, cyl(0.08, P.d1 - 0.13, P.d1 - 0.115, 'z'), cO);

% ----- khâu 1: tháp xoay + vai (hệ {1})
a1 = P.a1;
mk(1, shift(cyl(0.072, -0.115, -0.07, 'y'), [-a1 0 0]), cW);           % nắp tháp quay quanh z0
mk(1, loft([-a1 - 0.03, 0.035], [0.11 0.09], [0.12 0.10], 'x', [0 -0.045 0]), cW);   % giá vai
mk(1, cyl(0.058, -0.095, 0.095, 'z'), cD);                             % động cơ khớp 2
mk(1, cyl(0.060, 0.085, 0.097, 'z'), cO);

% ----- khâu 2: cánh tay trên (hệ {2})
a2 = P.a2;
mk(2, loft([-a2, -0.02], [0.080 0.060], [0.075 0.058], 'x', [0 0 0]), cW);
mk(2, cyl(0.040, -0.0375, 0.0375, 'z', [-a2 0 0]), cW);                % đầu tròn phía vai
mk(2, cyl(0.046, -0.052, 0.052, 'z'), cD);                             % động cơ khớp 3
mk(2, cyl(0.048, 0.046, 0.056, 'z'), cO);

% ----- khâu 3: cẳng tay (hệ {3}, gốc tại khớp 4)
a3 = P.a3;
mk(3, loft([-a3 + 0.02, -0.015], [0.055 0.045], [0.052 0.042], 'x', [0 0 0]), cW);
mk(3, cyl(0.036, -0.030, 0.030, 'z'), cD);                             % động cơ khớp 4
mk(3, cyl(0.038, 0.030, 0.038, 'z'), cO);

% ----- khâu 4: cổ tay 1 (hệ {4}); z3 = y4, gốc {3} tại y4 = -d4
d4 = P.d4; d5 = P.d5;
mk(4, cyl(0.030, 0, -d4 - 0.030, 'y'), cW);                            % ống nối từ khớp 4
mk(4, cyl(0.032, -0.032, 0.032, 'z'), cD);                             % động cơ khớp 5 (trục z4)
mk(4, cyl(0.034, 0.032, 0.038, 'z'), cO);

% ----- khâu 5: cổ tay 2 (hệ {5}); z4 = -y5, gốc {4} tại y5 = +d5
mk(5, cyl(0.028, 0.030, d5, 'y'), cW);
mk(5, cyl(0.029, -0.030, 0.030, 'z'), cD);                             % động cơ khớp 6 (trục z5)
mk(5, cyl(0.031, 0.030, 0.036, 'z'), cO);

% ----- khâu 6: mặt bích + thân bộ kẹp (hệ {6}, gốc tại TCP)
mk(6, cyl(0.030, -P.d6 + 0.036, -P.d6 + 0.046, 'z'), cD);              % mặt bích
mk(6, cyl(0.018, -P.d6 + 0.046, -0.052, 'z'), [0.6 0.62 0.65]);        % cảm biến lực 6 trục
mk(6, loft([-0.052, -0.026], [0.060 0.060], [0.040 0.040], 'z', [0 0 0]), cD);
% hai ngón kẹp: mỗi ngón một hgtransform, update_arm dời theo y6 khi đóng/mở
for s = 1:2
    sg = 3 - 2*s;                                    % +1 / -1
    [V, F] = box_vertices([0; sg*0.002; -0.011], 0, [0.012; 0.004; 0.030]);
    mk(6 + s, {V, F}, [0.35 0.37 0.40]);
end

    function mk(fr, VF, col)
        G(end+1) = struct('frame', fr, 'V', VF{1}, 'F', VF{2}, 'c', col);
    end
end

%% ===== khối hình học cơ bản (tọa độ cục bộ) =====
function VF = cyl(r, h0, h1, ax, c)
% Trụ bán kính r dọc trục ax ('x','y','z') từ h0 tới h1, có nắp; c: dời tâm (tùy chọn)
if nargin < 5, c = [0 0 0]; end
n = 16;                                   % số cạnh của trụ (thấp để vẽ nhanh)
t = linspace(0, 2*pi, n + 1)'; t(end) = [];
U = [r*cos(t) r*sin(t)];
V = [U h0*ones(n,1); U h1*ones(n,1)];
switch ax
    case 'x', V = V(:, [3 1 2]);
    case 'y', V = V(:, [2 3 1]);
end
V = V + c;
side = [(1:n)' [2:n 1]' [n+2:2*n n+1]' (n+1:2*n)'];
F = nan(n + 2, n);
F(1:n, 1:4) = side; F(n+1, :) = 1:n; F(n+2, :) = 2*n:-1:n+1;
VF = {V, F};
end

function VF = loft(s, w, t, ax, c)
% Lăng trụ bát giác dọc trục ax từ s(1) tới s(2); bề rộng w(1)->w(2), bề dày t(1)->t(2)
k = 0.29;                                             % vát góc
P0 = [1 k; k 1; -k 1; -1 k; -1 -k; -k -1; k -1; 1 -k];
V = zeros(16, 3);
for e = 1:2
    Q = P0 .* [w(e)/2 t(e)/2];
    V(8*(e-1)+(1:8), :) = [s(e)*ones(8,1) Q];
end
switch ax                                             % cột 1 là trục dọc
    case 'y', V = V(:, [2 1 3]);
    case 'z', V = V(:, [2 3 1]);
end
V = V + c;
side = [(1:8)' [2:8 1]' [10:16 9]' (9:16)'];
F = [side nan(8, 4); 1:8; 16:-1:9];
VF = {V, F};
end

function VF = shift(VF, d)
VF{1} = VF{1} + d;
end

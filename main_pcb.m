% MAIN_PCB  Mô phỏng robot 6 bậc R-RRR-RR lắp 5 linh kiện đứng + 3 connector nằm ngang
% lên mạch ESP32 Relay Node trên băng chuyền (không dùng giao diện). Giao diện: chạy pcb_gui
clear; clc; close all;
P = station_params();
% Lắp đặt + hiệu chuẩn + dạy hệ tọa độ (bắt buộc trước khi vận hành)
C = calib_station(P, true);
fprintf('%-28s %-18s %-10s %-16s %-14s %s\n', 'Hạng mục', 'Lắp lệch', 'Ước lượng', 'Sai số còn lại', 'Ngưỡng', 'Kết quả');
for r = 1:size(C.table, 1)
    fprintf('%-28s %-18s %-10s %-16s %-14s %d\n', C.table{r,:});
end
if ~C.ok, error('Nghiệm thu hiệu chuẩn KHÔNG ĐẠT: chạy lại calib_station.'); end
P.cal = C;
[L, R] = sim6(P, true);               % mô phỏng + in nhật ký sự kiện
print_pcb_results(R, P);

fig = figure('Name', 'Trạm cắm linh kiện THT - robot 6 bậc', 'Color', 'w', 'Position', [60 60 1400 700]);
axMain = subplot(1, 3, [1 2], 'Parent', fig);
axZoom = subplot(1, 3, 3, 'Parent', fig);
animate_pcb(L, axMain, axZoom, 2);    % phát lại tốc độ x2
% animate_pcb(L, axMain, axZoom, 4, [], [], 'pcb_tht_6dof.mp4');   % xuất video



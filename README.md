# Trạm robot 6 bậc cắm linh kiện THT lên mạch ESP32 Relay Node

Mô phỏng MATLAB một trạm robot trên dây chuyền: robot 6 bậc tự do R-RRR-RR cắm 5 linh kiện xuyên lỗ và 3 connector cắm ngang lên mạch ESP32 Relay Node, có camera, cảm biến lực, hiệu chuẩn và dạy điểm.

Bài tập lớn môn **Kỹ thuật robot** – HK 261 – Trường Đại học Bách Khoa TP.HCM (GV: Nguyễn Hoàng Giáp).
Thực hiện: **Ngô Văn Việt**.

| Toàn trạm | Cắm connector nằm ngang | Hiệu chuẩn TCP |
|---|---|---|
| ![Toàn trạm](docs/tram_tong_quan.png) | ![Cắm connector ngang](docs/cam_connector_ngang.png) | ![Hiệu chuẩn TCP](docs/hieu_chuan_tcp.png) |

## Bài toán
- Mạch ESP32 Relay Node (80 × 60 mm) tự thiết kế. Linh kiện dán đã được gắp đặt ở khâu trước; trạm này cắm phần linh kiện xuyên lỗ vốn thường làm tay.
- **5 linh kiện cắm đứng:** J1, J2 (header cái 1×15), D1 (LED 5 mm), K1 (relay SRD-05VDC), C1 (tụ 470 µF).
- **3 connector cắm ngang** vào socket ở 3 cạnh mạch theo 3 hướng khác nhau: P1 (terminal 3P), P2 (JST-XH 3P), P3 (Dupont 4P). Robot phải điều khiển cả hướng tay kẹp nên cần **6 bậc tự do**.
- Khe hở chân–lỗ khoảng **100 µm** (IPC-2222 mức B), trong khi sai lệch ban đầu cỡ **mm**.

## Tính năng
- **Robot 6 bậc R-RRR-RR:** động học thuận theo DH, động học ngược giải tích (tối đa 8 nghiệm), quỹ đạo khớp bậc 5 có tránh va chạm, đường thẳng khi gắp và cắm.
- **Dây chuyền:** băng chuyền liên tục, chốt chờ, chốt chặn, bàn nâng, má kẹp, xi lanh gạt mạch NG sang bàn riêng.
- **3 camera:**
  - camera trên: định vị mạch bằng 3 fiducial;
  - camera khay: định vị linh kiện trên khay;
  - camera nhìn lên: soi chân cong, đo độ lệch linh kiện trong tay kẹp.
- **Cảm biến lực và xử lý kẹt:**
  - lực vượt ngưỡng thì lùi lên, dời theo xoắn ốc nhỏ và cắm lại, tối đa 5 lần cắm;
  - vẫn kẹt thì loại linh kiện;
  - 2 linh kiện kẹt ở cùng vị trí thì mạch NG, dừng lắp và gạt mạch ra.
- **Sai số sát thực tế:**
  - mạch dừng lệch, linh kiện lệch trên khay, chân cong;
  - lỗ khoan lệch và dung sai lỗ, lỗ khoan hỏng;
  - độ lặp lại của robot ±0.03 mm.
- **Lắp đặt, hiệu chuẩn và dạy:**
  - lắp đặt lệch so với bản vẽ;
  - hiệu chuẩn TCP 4 điểm, hiệu chuẩn 3 camera–robot;
  - dạy hệ tọa độ khay và bàn nâng 3 điểm;
  - nghiệm thu;
  - dạy điểm linh kiện lần đầu trên mạch mẫu (jog, lưu điểm).
- **Giao diện:** cảnh 3D, đèn I/O, bảng DH và ma trận, kết quả từng linh kiện, nhật ký sự kiện, nút Dừng và Phát lại.

## Yêu cầu
- MATLAB **R2021a** trở lên. Không cần toolbox.

## Cách chạy
1. Mở MATLAB, chuyển thư mục hiện hành tới thư mục dự án.
2. Gõ lệnh:

| Lệnh | Tác dụng |
|---|---|
| `pcb_gui` | Giao diện chính |
| `main_pcb` | Chạy bằng script: hiệu chuẩn, mô phỏng, in nhật ký và bảng chỉ số, phát lại |
| `test_pcb` | Kiểm tra nhanh phần tính toán (IK, Jacobian, tư thế gắp/cắm, định vị mạch) |

### Trình tự trên giao diện
1. Chọn **Điều kiện làm việc**: *Thực tế* hoặc *Lý tưởng*.
2. Tab **Hiệu chuẩn & dạy**: bấm **⚙ Lắp đặt + hiệu chuẩn + dạy**. Nghiệm thu đạt thì nút *Chạy mô phỏng* mới bật.
3. (Tùy chọn) Dạy điểm 8 linh kiện trên mạch mẫu: *Tới gần*, jog, *Lưu điểm* (hoặc *Tự dạy cả 8 điểm*). Sau đó chọn **Tọa độ linh kiện: Điểm đã dạy**.
4. Bấm **▶ Chạy mô phỏng**, xem tab *Mô phỏng*, *Kết quả từng linh kiện*, *Nhật ký sự kiện*.

## Cấu trúc file

| Nhóm | File |
|---|---|
| Chạy | `pcb_gui.m`, `main_pcb.m`, `test_pcb.m` |
| Thông số | `station_params.m` (trạm, robot, camera, sai số, lực, hiệu chuẩn), `pcb_model.m` (mạch, 8 linh kiện, socket) |
| Chu trình | `sim6.m` (máy trạng thái: băng chuyền, gắp, soi chân, cắm, lực, cắm lại, loại, NG, gạt NG) |
| Hiệu chuẩn | `calib_station.m` |
| Động học | `dh_matrix.m`, `fk_robot.m`, `ik_robot6.m`, `ik_pick6.m`, `jacobian6.m`, `orient_err.m`, `wrap_pi.m` |
| Quỹ đạo | `plan_joint_path6.m`, `quintic_coef.m`, `quintic_eval.m`, `quintic_time.m`, `lspb_plan.m`, `lspb_eval.m`, `path_eval.m` |
| Va chạm | `env_boxes.m`, `collision_check.m` |
| Thị giác | `locate_pcb.m`, `fit_rigid_transform.m`, `comp_instance.m`, `grasp_model.m`, `upcam_inspect.m` |
| Tư thế đích, kiểm tra cắm | `etc_of.m`, `comp_targets6.m`, `pin_check6.m` |
| Hiển thị | `draw_station.m`, `update_station.m`, `draw_robot.m`, `robot_mesh.m`, `update_arm.m`, `comp_shape.m`, `set_clamp.m`, `box_vertices.m`, `transl_rotz.m`, `animate_pcb.m`, `dh_param_draw.m`, `dh_symbolic.m` |
| Kết quả | `print_pcb_results.m` |
| Ảnh minh họa | `docs/` |

`taught_points.mat` (điểm đã dạy) được tạo khi dạy điểm và không đưa lên GitHub (xem `.gitignore`).

## Thông số chính

| Thông số | Giá trị |
|---|---|
| Khe hở chân–lỗ linh kiện đứng | ≈ 100 µm (+ dung sai lỗ 0–75 µm) |
| Mạch dừng lệch / linh kiện lệch trên khay | ±3 mm, ±5° / ±5 mm, ±30° |
| Chân cong / lỗ khoan hỏng | 5% / 2% (lệch 0.3 mm) |
| Độ lặp lại robot | ±0.03 mm |
| Cắm lại khi kẹt | tối đa 4 lần (5 lần cắm) |
| Chu kỳ | ≈ 57–60 s/mạch |

## Giấy phép
MIT – xem [LICENSE](LICENSE).

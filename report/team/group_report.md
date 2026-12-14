# Báo cáo nhóm · Day 27

## 1. Thông tin nhóm

- Tên nhóm: `DoHuyKien-2A202603216` (Làm cá nhân, kiêm nhiệm cả 4 vai `P1`–`P4`)
- Nhánh thực hiện: **Nhánh C** (tích hợp đầy đủ mở rộng **Nhánh B** + **Nhánh C** + **Điểm cộng Xưởng tính năng CVAT**)
- Danh sách thành viên, MSSV và phân công vai: xem [TEAM.md](../../TEAM.md)

## 2. Tóm tắt ngưỡng và kết quả kiểm định (`sequence_01..04`)

- **Bảng ngưỡng đã khóa tại tag `lock-d27` (commit `ad6bd76`):** xem [thresholds.yaml](../../ket-qua/thresholds.yaml)
  - Giữ nguyên tiêu chí nghiệm thu lô `calib_deg: 0.5` (`~8.7 px` tại tâm ảnh với $f_x = 1000\text{ px}$).
  - 6 ngưỡng gốc được chốt từ điểm gãy (elbow) phân bố 41 track trên `track_health_01..04.csv`: `calib_min_frames: 3`, `moving_px: 6.0`, `size_cv: 0.05`, `yaw_jump_deg: 120`, `v_max_car_ms: 50`, `no_support_frames: 3` (cùng `moving_speed_ms: 1.0`).
  - Bổ sung 2 luật kiểm định chéo đa phương thức Nhánh B vào `scripts/fusion_checks_l2.py`: `lidar_span_mismatch` (`lidar_span_ratio: 1.20` — đối chiếu trực tiếp chiều dài cuboid với bề rộng đám mây điểm LiDAR bên trong) và `no_2d_consensus` (`min_2d_iou: 0.15` — kiểm định đồng thuận IoU 2D–3D trên mọi camera nhìn thấy trọn hộp).
- **Bảng đúng/sai bộ kiểm tra và tách Calibration vs Đồng bộ:** xem [check_report.md](../../ket-qua/check_report.md)
  - Trên `sequence_01..04`, bộ kiểm tra sinh **11 cờ** (`sequence_01`: 3 cờ, `sequence_02`: **0 cờ — sequence sạch**, `sequence_03`: 4 cờ, `sequence_04`: 4 cờ). Tất cả `11/11` cờ đều được xác nhận đúng (**Precision tổng = `11/11`, 0 cờ giả**), bao phủ **Recall ước lượng `7/7`** sự kiện lỗi độc lập.
  - **Tách Calibration vs Đồng bộ bằng bảng độ lệch trung vị (Nhánh B) và CUSUM + Hồi quy (Nhánh C):**
    - `sequence_01 · cam03` (`frame 8–19`): Xe đỗ lệch trung vị `18.78 px`, xe chạy lệch trung vị `20.41 px`; thống kê Page's CUSUM đạt `S_max = 9.30 deg` chỉ định chính xác điểm gãy `frame 8`; hồi quy tuyến tính sau điểm gãy cho $\beta_0 = 20.70\text{ px} \gg 0, \beta_1 = -0.100 \approx 0$ → **Lỗi ngoại tham số Calibration (`SNS`, xoay yaw `+0.91 deg`)**.
    - `sequence_03 · cam05` (`frame 0–19`): Xe đỗ khớp sát suốt 20 frame (`2.08 px`), nhưng xe chạy trượt trung vị `9.59 px` (`frame 0–9` chênh `9.7 px`, riêng xe tiến gần `track 8` trượt tới `98.3 px` ở frame 14 và `118.5 px` ở frame 15); hồi quy cho $\beta_0 = 1.28\text{ px}, \beta_1 = +1.981\text{ px/(m/s)}$ (gấp 18 lần camera sạch) → **Lỗi Đồng bộ thời gian (`SNS`/`PRC`, trễ ước lượng `~195.0 ms` hay 2 frame ở 10 Hz)**.
- **Quỹ lượt mở ảnh đã dùng:** **`17 / 30` lượt** (`12` lượt ở T3 trên `sequence_01..04` + `5` lượt ở T4 trên `sequence_05`; tối đa `2 <= 3` lượt/track và `5 <= 10` lượt/sequence; chi tiết trong [audit_log.csv](../../ket-qua/audit_log.csv)).

## 3. Kết quả sequence kiểm tra (`sequence_05`)

Chạy **đúng một lần duy nhất** trên `data/sequence_05` sau khi đã push tag `lock-d27`, kết quả trong [flags_holdout.csv](../../ket-qua/flags_holdout.csv) phát hiện chính xác **3 cờ lỗi thật (`3/3` đúng, `0` cờ sai)**:

1. **`calib_step` trên `cam01` (`frame 12–19`, giá trị `0.75 deg`):**
   - Đoạn `frame 0–11`: `cam01` sạch hoàn toàn (xe đỗ trung vị `2.31 px`, xe chạy `2.08 px`; tại `frame 11` xe đỗ `track 4` chỉ lệch `2.9 px`).
   - Đoạn `frame 12–19`: cả xe đỗ (trung vị `13.40 px`; `track 4` tại frame 15 lệch `13.6 px`) lẫn xe chạy (trung vị `12.41 px`; `track 7` tại frame 15 lệch `12.8 px`) cùng nhảy bậc lên `~13 px` (`0.75 deg > 0.5 deg`). Kiểm định CUSUM báo điểm gãy đúng tại `frame 12` (`S_max = 3.40 deg`), hồi quy đoạn `12–19` cho $\beta_0 = 14.76\text{ px}$ và quét góc ước lượng `cam01` bị xoay lệch yaw `+0.70 deg` → **Lỗi Calibration (`SNS`)**.
2. **Cặp cờ `implied_speed` trên `track_id=3` (`95 m/s`) và `track_id=8` (`91 m/s`) tại `frame 14–15`:**
   - Giữa `frame 14` và `frame 15`, nhãn của xe đỗ `track 3` (`x=18.91, y=-6.07, l=4.40 m`) và xe đang chạy `track 8` (`x=14.28→13.63, y=1.79, l=4.31 m`) bị hoán đổi ID cho nhau qua khoảng cách `~9.3 m` trong `0.1 s`, duy trì trạng thái nhầm ID từ `frame 15` đến `19` → **Lỗi hoán đổi ID (`ID switch`, mã `LBL`)**.
3. **Hai camera còn lại (`cam03`, `cam05`) và 8 track còn lại (`1, 2, 4, 5, 6, 7, 9, 10`):** Đều sạch hoàn toàn (`cam03` trung vị `2.29–2.62 px`, `cam05` trung vị `2.09–2.18 px`, `size_cv = 0.0000`, `>= 332` điểm LiDAR/box).

## 4. Quyết định bàn giao và điều kiện

Tổng hợp quyết định theo **đơn vị nhỏ nhất** (nhất quán 100% giữa 15 dòng `sequence × camera` trong [qc6.csv](../../ket-qua/qc6.csv) và bảng chi tiết [decision.md](../../ket-qua/decision.md)):

- **`sequence_01`:** **Rework** `cam03` đoạn `frame 8–19` (`SNS` — hiệu chuẩn lại ngoại tham số yaw `-0.91 deg` về `< 0.5 deg`) và **Rework** `track 3` đoạn `frame 10–19` trong `labels.json` (`LBL` — khóa chiều dài cuboid về `4.35 m`); **Release** ngay `cam01, cam05` (`frame 0–19`), `cam03` (`frame 0–7`) và 9 track còn lại.
- **`sequence_02`:** **Release toàn phần** cả 3 camera (`cam01, cam03, cam05`) và toàn bộ 10 track (`frame 0–19`).
- **`sequence_03`:** **Rework** `cam05` toàn chuỗi `frame 0–19` (`SNS`/`PRC` — đồng bộ lại timestamp bù độ trễ `~195 ms` cho `xe chạy - xe đỗ < 6.0 px`), **Rework** `track 2` đoạn `frame 6–9` (`LBL` — xoay lại `yaw` `180 deg`) và cặp `track 4, 6` đoạn `frame 12–19` (`LBL` — đổi trả lại `track_id`); **Release** ngay `cam01, cam03` (`frame 0–19`) và 7 track sạch.
- **`sequence_04`:** **Release** cả 3 luồng cảm biến camera (`cam01, cam03, cam05` đều khớp `1.79–3.08 px`) và 9 track xe thật; chỉ **Rework** cục bộ trên `labels.json` cho `track 5` (`frame 0–19`, `LBL` — co chiều dài từ `9.50 m` về `4.77 m` theo cụm LiDAR) và `track 90` (`frame 4–11`, `MDL`/`LBL` — xóa ghost box `0` điểm LiDAR).
- **`sequence_05`:** **Rework** `cam01` đoạn `frame 12–19` (`SNS` — hiệu chuẩn lại ngoại tham số yaw `-0.70 deg` về `< 0.5 deg`) và cặp `track 3, 8` đoạn `frame 15–19` trong `labels.json` (`LBL` — hoán đổi trả lại `track_id` giữa xe đỗ và xe chạy); **Release** ngay `cam03, cam05` (`frame 0–19`), `cam01` (`frame 0–11`) và 8 track sạch.

## 5. Tổng hợp đóng góp, Xưởng tính năng CVAT và minh bạch công cụ

- Chi tiết đóng góp cá nhân và câu trả lời 3 câu Exit ticket nằm trong [2A202603216_DoHuyKien.md](2A202603216_DoHuyKien.md).
- Phần cộng điểm (+10đ) **Xưởng tính năng CVAT**: đã xây dựng tài liệu đề xuất 3 thẻ tính năng [cvat_features.md](../../ket-qua/cvat_features.md) và hiện thực hóa công cụ chạy thật `ket-qua/tinh-nang/fusion_doctor.py` (kết hợp **Đèn tín hiệu camera `frame × cam` + Bác sĩ chẩn đoán CUSUM/Hồi quy + Tự ước lượng góc lệch yaw & độ trễ ms + Định tuyến lượt mở ảnh tối ưu**).
- **Minh bạch sử dụng AI theo `RULES.md`:** AI chỉ được dùng trên mã nguồn Python và bảng số liệu tọa độ JSON/PCD/CSV (0 tệp ảnh `.jpg` nào được đưa vào AI). Mọi con số, cờ báo và gợi ý đều được kiểm chứng lại bằng `python -m labkit`, `scripts/fusion_checks_l2.py` và các gói task CVAT 3D tại `../d27-cvat/seq01..05.zip`.

# Bảng đúng/sai của bộ kiểm tra · Day 27

## 1. Bảng Precision từng luật trên `sequence_01..04`

Toàn bộ **11 cờ** sinh ra bởi 6 luật gốc và 2 luật mở rộng Nhánh B (`lidar_span_mismatch`, `no_2d_consensus`) trên `sequence_01..04` đều đã được kiểm tra 100% với **12 / 30 lượt** mở ảnh trong `ket-qua/audit_log.csv` (chừa 18 lượt cho `sequence_05`). Precision được ghi đúng dạng phân số **đúng/đã xem**:

| Luật | Sequence | Cờ báo | Đã xem | Đúng | Sai | Precision (đúng/đã xem) | Ghi chú |
| --- | --- | ---: | ---: | ---: | ---: | --- | --- |
| `calib_step` | `sequence_01` | 1 | 1 | 1 | 0 | 1/1 | `cam03` nhảy bậc lên `1.10 deg` (`~19–20 px`) từ frame `8–19` (ước lượng xoay yaw `+0.91 deg`) |
| `moving_only` | `sequence_03` | 1 | 1 | 1 | 0 | 1/1 | `cam05` báo frame `0–9` (`9.7 px`); mở thêm frame `14` (`track 8` lệch `98.3 px`) xác nhận lệch đồng bộ kéo dài toàn chuỗi `0–19` (`~195 ms`) |
| `size_plausible` | `sequence_04` | 1 | 1 | 1 | 0 | 1/1 | `track 5` có chiều dài `l = 9.50 m` vượt ngưỡng xe con `[3.0, 6.0] m` suốt frame `0–19` |
| `size_drift` *(gồm `size_drift` + `yaw_flip`)* | `sequence_01`, `sequence_03` | 2 | 2 | 2 | 0 | 2/2 | `seq01 track 3` trôi chiều dài `+25%` (`frame 10–19`); `seq03 track 2` lật góc `yaw` đúng `180.0 deg` (`frame 6–9`) |
| `implied_speed` | `sequence_03` | 2 | 2 | 2 | 0 | 2/2 | `track 4` và `track 6` cùng vọt lên `84 m/s` tại `frame 11–12` do 1 sự kiện hoán đổi `track_id` giữa hai xe đỗ cách nhau `8.45 m` |
| `no_support` | `sequence_04` | 1 | 1 | 1 | 0 | 1/1 | `track 90` có `0` điểm LiDAR suốt `8` frame liên tiếp (`frame 4–11`) — box ma (`MDL`/`LBL`) |
| `lidar_span_mismatch` *(Nhánh B)* | `sequence_01`, `sequence_04` | 2 | 2 | 2 | 0 | 2/2 | So khớp trực tiếp chiều dài cuboid với bề rộng cụm điểm LiDAR bên trong: bắt `seq01 track 3` (`1.25x`, `frame 10–19`) và `seq04 track 5` (`1.99x`, `9.50 m / 4.77 m`, `frame 0–19`) |
| `no_2d_consensus` *(Nhánh B)* | `sequence_04` | 1 | 1 | 1 | 0 | 1/1 | Kiểm định chéo IoU 2D–3D đa camera: `track 90` nằm trọn trong vùng nhìn `cam01` và `cam05` nhưng `max_iou = 0.04 < 0.15` suốt `frame 4–11` |
| **Tổng cộng** | **`sequence_01..04`** | **11** | **11** | **11** | **0** | **11/11** | **8/8 cờ ở 6 luật gốc và 3/3 cờ ở 2 luật Nhánh B đều đúng 100%, 0 cờ giả** |

---

## 2. Sequence sạch và lý do tinh chỉnh ngưỡng vì nó

- **Sequence sạch:** `sequence_02` xuất **0 cờ** trên cả 8 luật (`flags_02.csv` trống).
- **Kiểm chứng ngưỡng không quá lỏng:**
  1. Trên `track_health_02.csv`, cả 10 track có `size_cv = 0.0000`, `max_yaw_jump_deg = 0.0 deg`, `l_mean` từ `4.21–4.63 m`, `speed_ms` tách bạch rõ xe đỗ (`0.41–0.57 m/s`) và xe chạy (`8.64–13.06 m/s`), số điểm LiDAR từ `342–618 điểm/box`, `median_residual_px` chỉ `1.4–4.6 px`.
  2. Đã dùng 1 lượt mở đối chứng ngẫu nhiên (`sequence_02`, `frame 10`, `track 7` đang chạy `13.06 m/s` trên `cam03`) xác nhận cuboid ôm khít `541` điểm LiDAR và lệch ảnh chỉ `0.6 px`.
  3. **Ngưỡng đã giữ/chỉnh để bảo vệ sequence sạch khỏi cờ giả:** Trên `sequence_02 cam03` tại `frame 1`, chênh lệch trung vị `xe chạy - xe đỗ` thoáng vọt lên `4.5 px` (`5.6 - 1.1 px`) trong đúng 1 frame đơn lẻ rồi hạ ngay về `< 2.9 px`. Việc chốt `moving_px: 6.0` kết hợp `calib_min_frames: 3` giúp triệt tiêu hoàn toàn nhiễu 1 frame trên `sequence_02` (`0` cờ sai) mà vẫn bắt trọn `seq01 cam03` (`12` frame liên tiếp, `~19–20 px`) và `seq03 cam05` (`10` frame đầu trung vị chênh `9.7 px`).

---

## 3. Phân biệt Đồng bộ thời gian và Calibration (Bảng số liệu Nhánh B)

Bảng độ lệch hình chiếu trung vị (px) kèm khoảng tứ phân vị (IQR) tách riêng **Xe đỗ (`v <= 1.0 m/s`)** và **Xe chạy (`v > 1.0 m/s`)** cho toàn bộ 12 luồng `sequence × camera` trên `sequence_01..04`:

| Sequence | Camera | Trung vị Xe đỗ (px) [IQR] | Trung vị Xe chạy (px) [IQR] | Chênh lệch `Chạy - Đỗ` (px) | Kết luận chẩn đoán |
| --- | --- | ---: | ---: | ---: | --- |
| `sequence_01` | `cam01` | `2.41` [1.3–4.0] | `2.01` [1.3–3.0] | `-0.40` | Sạch (`< 3 px`) |
| `sequence_01` | **`cam03` (frame 0–7)** | **`1.65`** [1.2–2.2] | **`2.99`** [1.9–3.7] | `+1.34` | Đoạn đầu sạch trước bước nhảy |
| `sequence_01` | **`cam03` (frame 8–19)** | **`18.78`** [17.4–19.4] | **`20.41`** [19.3–20.9] | **`+1.63`** | **Lỗi Calibration (`SNS`) từ frame 8** |
| `sequence_01` | `cam05` | `2.44` [1.6–3.8] | `2.15` [1.3–3.4] | `-0.29` | Sạch (`< 3 px`) |
| `sequence_02` | `cam01` | `1.70` [1.1–2.8] | `2.31` [1.5–3.7] | `+0.61` | Sạch |
| `sequence_02` | `cam03` | `1.60` [1.1–2.8] | `3.06` [1.4–4.3] | `+1.46` | Sạch |
| `sequence_02` | `cam05` | `2.07` [1.4–3.1] | `2.50` [1.5–4.0] | `+0.43` | Sạch |
| `sequence_03` | `cam01` | `2.19` [1.2–3.9] | `1.71` [0.8–2.3] | `-0.48` | Cảm biến sạch |
| `sequence_03` | `cam03` | `2.05` [1.4–2.8] | `2.23` [1.3–3.0] | `+0.18` | Cảm biến sạch |
| `sequence_03` | **`cam05` (frame 0–19)** | **`2.08`** [1.4–3.4] | **`9.59`** [5.2–21.5] | **`+7.51`** *(frame 0–9: `+9.7`)* | **Lỗi Đồng bộ thời gian (`SNS`/`PRC`) toàn chuỗi** |
| `sequence_04` | `cam01` | `2.58` [1.5–5.5] | `2.09` [1.4–4.0] | `-0.49` | Cảm biến sạch *(nhiễu nhẹ do `track 5` dài 9.5 m)* |
| `sequence_04` | `cam03` | `1.79` [1.3–2.4] | `2.92` [1.6–4.8] | `+1.13` | Cảm biến sạch |
| `sequence_04` | `cam05` | `3.08` [1.6–6.0] | `2.31` [1.4–4.2] | `-0.77` | Cảm biến sạch *(nhiễu nhẹ do `track 5` dài 9.5 m)* |

- **Đối chứng cụ thể bằng lượt mở ảnh:**
  - **Calibration (`sequence_01`, `cam03`, frame `8–19`):** Xe đỗ `track 4` lệch `19.8 px` tại frame 10 (trong khi frame 7 chỉ `1.2 px`), và nhóm xe chạy cùng thời điểm lệch trung vị `20.41 px` (`track 8` lệch `11.8 px` cùng hướng ngang). Cả vật đứng yên lẫn vật chuyển động đều nhảy bậc ~`19–20 px` (`1.10 deg`, tương ứng góc yaw camera bị xoay lệch `+0.91 deg`) → **Lỗi ngoại tham số Calibration (`SNS`)**.
  - **Đồng bộ thời gian (`sequence_03`, `cam05`, frame `0–19`):** Xe đỗ `track 3` khớp sát ảnh (`3.3 px` tại frame 3; trung vị cả nhóm xe đỗ suốt 20 frame là `2.08 px`), nhưng xe chạy `track 7` (`11.52 m/s`) trượt `14.7 px` tại frame 3 và xe chạy `track 8` (`10.60 m/s`, tiến lại gần camera làm cự ly $Z$ giảm) trượt tăng dần từ `9.6 px` (frame 0) lên `98.3 px` (frame 14) và `118.5 px` (frame 15). Từ vận tốc biểu kiến trên mặt ảnh, độ trễ timestamp của `cam05` ước lượng đạt **trung vị `195.0 ms` (IQR `168.2–243.9 ms`, xấp xỉ `2 frame` ở `10 Hz`)** → **Lỗi Đồng bộ thời gian (`SNS`/`PRC`)**.
  - *Phát hiện sâu về giới hạn của luật trung vị `moving_only`:* Luật `moving_only` chỉ gắn cờ `cam05` ở `frame 0–9` vì từ `frame 5` xe `track 10` lệch vượt cổng `match_gate_px = 120 px` bị loại khỏi tập ghép cặp, còn 2 xe chạy ra xa `track 7, 9` có cự ly $Z$ lớn nên độ lệch ảnh giảm về `4–6 px`, kéo trung vị 3 xe xuống sát ngưỡng `6.0 px` dù lỗi đồng bộ thật sự kéo dài suốt **`frame 0–19`**.

---

## 4. Phân tích Thống kê Nâng cao Nhánh C (CUSUM, Hồi quy Tốc độ & Recall ước lượng)

### 4.1. Kiểm định điểm gãy CUSUM (Page's Upper CUSUM) cho thời điểm bắt đầu lỗi Calibration
Áp dụng thống kê tích lũy $S_t = \max(0, S_{t-1} + (\theta_t - \mu_0) - k)$ trên chuỗi góc lệch trung vị từng frame $\theta_t$ (deg) với nền chuẩn $\mu_0 = 0.15^\circ$ (`~2.6 px`), độ dung sai $k = 0.175^\circ$, ngưỡng báo động $h = 0.80^\circ$:
- Trên **11 / 12** luồng camera (toàn bộ `seq02`, `seq03`, `seq04` và `cam01, cam05` của `seq01`), thống kê CUSUM giữ ở mức **`S_max = 0.00–0.05 deg`** (không báo động giả, kể cả trên `seq03 cam05` bị lỗi đồng bộ vì đa số track trong khung là xe đỗ `~2.1 px`).
- Duy nhất **`sequence_01` · `cam03`** kích hoạt CUSUM tại `frame 8` ($\theta_8 = 1.16^\circ \Rightarrow S_8 = 0.835^\circ > 0.80^\circ$) và tích lũy vọt lên **`S_max = 9.30 deg`** ở `frame 19`. Điểm gãy ước lượng (frame cuối cùng có $S_{t-1} = 0$) chỉ định **chính xác tuyệt đối `frame_start = 8`**.

### 4.2. Hồi quy tuyến tính độ lệch theo tốc độ ($\text{residual\_px} = \beta_0 + \beta_1 \cdot v$)
Phân tách định lượng lỗi Calibration ($\beta_0 \gg 0, \beta_1 \approx 0$) và lỗi Đồng bộ ($\beta_0 \approx \text{nền}, \beta_1 > 0$):

| Luồng Camera tiêu biểu | Hệ số chặn $\beta_0$ (px tại $v=0$) | Hệ số dốc $\beta_1$ (px / (m/s)) | Hệ số tương quan $r$ | Diễn giải mô hình hồi quy |
| --- | ---: | ---: | ---: | --- |
| **10 luồng camera sạch** (`seq01..04`) | `2.06` đến `4.10` | `-0.115` đến `+0.111` | `-0.267` đến `+0.251` | Cả $\beta_0$ thấp lẫn $\beta_1 \approx 0$: không lệch tĩnh, không phụ thuộc vận tốc |
| **`sequence_01` · `cam03` (sau CUSUM frame 8–19)** | **`20.70`** | **`-0.100`** | `-0.089` | **$\beta_0 = 20.70\text{ px} \gg 0$, $\beta_1 \approx 0$**: độ lệch hằng số ở mọi tốc độ → **Calibration (`SNS`)** |
| **`sequence_03` · `cam05` (toàn chuỗi frame 0–19)** | **`1.28`** | **`+1.981`** | **`+0.494`** | **$\beta_0 = 1.28\text{ px}$ nhỏ, $\beta_1 = +1.981 \neq 0$** (gấp `18 lần` camera sạch) → **Đồng bộ (`SNS`/`PRC`)** |

### 4.3. Ước lượng Recall trên `sequence_01..04`
- **Cấp độ sự kiện lỗi gốc:** Bộ kiểm tra tự động bắt được **`7 / 7`** sự kiện lỗi độc lập đã được nhóm xác nhận qua rà soát chéo toàn bộ bảng sức khỏe 41 track, phân tích hồi quy 12 luồng camera và 12 lượt kiểm chứng trực quan (`seq01`: lỗi calib `cam03` + lỗi `size_drift` track 3; `seq02`: 0 lỗi; `seq03`: lỗi đồng bộ `cam05` + lỗi `yaw_flip` track 2 + sự kiện `ID switch` cặp track 4 & 6; `seq04`: lỗi `size_plausible` track 5 + lỗi `ghost box` track 90) → **Recall sự kiện ước lượng = `7/7`** (lưu ý đây là ước lượng dựa trên mẫu số 7 lỗi xác nhận được).
- **Cấp độ frame×event:** Riêng ở sự kiện lệch đồng bộ `sequence_03 cam05` kéo dài 20 frame (`frame 0–19`), luật cơ bản `moving_only` bắt trực tiếp `10/20` frame (`frame 0–9`), còn mô hình hồi quy vận tốc Nhánh C ($\beta_1 = +1.981\text{ px/(m/s)}$) nhận diện trọn vẹn `20/20` frame của luồng camera này.

---

## 5. Minh bạch quy trình kiểm chứng & hỗ trợ công cụ

Theo đúng `RULES.md`, công cụ AI chỉ được sử dụng để hỗ trợ tổng hợp mã kiểm tra thống kê (CUSUM, hồi quy tuyến tính) và rà soát bảng số liệu tọa độ JSON/PCD/CSV (tuyệt đối không đưa bất kỳ tệp ảnh `.jpg` nào vào AI). Mọi con số và cờ báo đều được kiểm chứng độc lập bằng lệnh `python -m labkit`, `scripts/fusion_checks_l2.py` và đối chiếu với các gói task 3D `../d27-cvat/seq01..04.zip` cho CVAT (`http://localhost:8080`).

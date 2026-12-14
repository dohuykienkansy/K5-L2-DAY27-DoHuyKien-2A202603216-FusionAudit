# Xưởng tính năng CVAT · Nhóm DoHuyKien-2A202603216

Chỉ ghi số tổng hợp và quy trình kiểm chứng. Không dán ảnh dữ liệu, ảnh chụp màn hình CVAT hay nhãn gốc (tuân thủ tuyệt đối `RULES.md`).

## Nhật ký chỗ đau khi dùng CVAT

| # | Đang làm gì | Tốn bao nhiêu (click / giây / frame phải lướt) | Mong CVAT làm gì | Bản trả phí có chưa? |
| --- | --- | --- | --- | --- |
| 1 | Dò tìm xem camera nào bị lệch calibration hay lệch đồng bộ và lỗi bắt đầu từ frame nào trên một task 3D 20 frame × 3 camera | Phải mở bật/tắt 3 cửa sổ Context Image và lướt qua `20 frame × 3 camera = 60 khung ảnh/seq` (~180 giây, ~45 click mỗi sequence) mới khoanh vùng được điểm gãy như `seq01 cam03 frame 8` hay nhận ra `seq03 cam05` vẫn trượt tới `frame 15` | Có bảng **Đèn tín hiệu `frame × camera`** ngay trên thanh timeline CVAT 3D kèm chẩn đoán tự động `CALIB_STEP` (ước lượng luôn góc lệch yaw deg) hay `TIME_SYNC` (ước lượng độ trễ ms) và chỉ định đúng 1–2 frame đáng mở nhất | không (bản trả phí có *Automatic QA* chung nhưng chưa có chẩn đoán tách Calib vs Time-Sync 3D) |
| 2 | Sửa cuboid xe con bị trôi kích thước theo thời gian (`size_drift`) hoặc kéo thừa chiều dài so với cụm điểm LiDAR, hay bị lật ngược mũi `180 deg` | Mất `10–20 frame` phải chỉnh tay từng keyframe (~8–12 giây/frame, tổng `120–200 giây/track`) vì khi kéo cạnh cuboid ở chế độ Standard 3D CVAT cho phép `l, w, h` biến thiên tự do giữa các frame của cùng một chiếc xe cứng | Có nút **`Rigid Size Lock` & `Snap-to-LiDAR / Flip Yaw 180°`**: khóa hằng số `(l, w, h)` toàn track theo cụm điểm LiDAR và đảo hướng `yaw ± 180°` cho cả đoạn frame chỉ bằng 1 cú nhấp chuột | không |
| 3 | Phát hiện hai xe đổi nhầm `track_id` giữa hai frame liền kề (`ID switch`) hoặc hộp ma (`ghost box`) không có điểm LiDAR nằm lơ lửng | Trong workspace 3D không có tab **Issues** (giới hạn của CVAT `v2.84–2.85` trên job point cloud) và danh sách Objects bên phải không báo tốc độ vật lý hay số điểm LiDAR trong hộp, phải bấm duyệt từng track trên `20 frame` (~90 giây/seq) | Hiển thị trực tiếp huy hiệu cảnh báo vật lý (`v > 50 m/s`, `pts < 10`, `2D-3D IoU < 0.15`) trên thẻ Track ở sidebar phải kèm nút **`Swap Track IDs from Frame k`** | không (trang so sánh CVAT Enterprise chưa có bộ kiểm quy luật vật lý 3D) |

---

## Thẻ 1 · CVAT Fusion Doctor & Smart Audit Router (Đèn tín hiệu `frame × cam` + Bác sĩ Calib/Sync + Định tuyến lượt mở ảnh)

| Mục | Nội dung |
| --- | --- |
| Nguồn | Kết hợp lỗi cảm biến thật hôm nay + chỗ đau số `1` trong nhật ký |
| Lỗi thật hoặc chỗ đau hôm nay | `sequence_01 · cam03 · frame 8–19` (nhảy bậc `1.10 deg`, đỗ `18.78 px` / chạy `20.41 px`) và `sequence_03 · cam05 · frame 0–19` (đỗ `2.08 px`, chạy trung vị `9.59 px`, riêng `track 8` trượt tới `98.3 px` ở frame 14 và `118.5 px` ở frame 15 nhưng luật `moving_only` mặc định bỏ lọt đoạn `frame 10–19` do `track 10` vượt cổng `120 px`); nếu lướt tay phải xem `60 khung frame×cam` mỗi sequence |
| Họ lỗi | `calibration` / `đồng bộ` / `thao tác tiết kiệm mắt người trên CVAT` |
| Người gán nhãn đang khổ ở đâu | Khi thấy khung cuboid lệch khỏi xe trên ảnh ngữ cảnh CVAT, người duyệt không biết ngay đó là lỗi xoay camera từ frame $k$ hay lỗi trễ timestamp toàn chuỗi, và dễ tốn hết ngân sách lượt mở ảnh vào các frame dư thừa. |
| Hành vi mong muốn trong CVAT | Khi nạp hoặc kiểm định một job 3D, CVAT hiển thị lưới đèn tín hiệu Xanh/Vàng/Đỏ cho `frame × camera`, tự chạy kiểm định điểm gãy CUSUM & hồi quy vận tốc để báo rõ `CALIB_STEP` (kèm góc bù yaw đề xuất theo độ) hay `TIME_SYNC` (kèm độ trễ ước lượng theo ms), đồng thời gợi ý danh sách tối thiểu các bộ `(frame, track_id, cam)` cần mở mắt xác nhận. |
| CVAT hiện có | Từ `v2.84.0`, CVAT Community đã đọc được sidecar `cvat-image-meta` để chiếu khung dây cuboid 3D lên các ảnh ngữ cảnh (`cam01`, `cam03`, `cam05`). |
| Còn thiếu | Chưa có chế độ kiểm định đa camera theo calibration ([cvat#11396](https://github.com/cvat-ai/cvat/issues/11396)), chưa mở nhiều khung nhìn tham chiếu song song có thước đo sai số chiếu ([cvat#5227](https://github.com/cvat-ai/cvat/issues/5227)), và tab **Issues** hiện chưa hiển thị trong workspace Standard 3D của job point cloud. |
| Tier | **⭐⭐⭐ + 🃏** *(Ghép 4 ý tưởng: ⭐ Đèn tín hiệu camera + ⭐⭐ Bác sĩ xe đỗ/xe chạy & Bộ định tuyến lượt mở ảnh + ⭐⭐⭐ Tự ước lượng góc yaw & độ trễ ms)* |

## Thẻ 2 · Rigid-Object Dimension Lock & 1-Click Yaw Flipper (Khóa kích thước vật cứng & Chống lật hướng)

| Mục | Nội dung |
| --- | --- |
| Nguồn | Lỗi nhãn 3D thật hôm nay + chỗ đau số `2` trong nhật ký |
| Lỗi thật hoặc chỗ đau hôm nay | `sequence_01 · track 3 · frame 10–19` (`size_cv = 0.1111`, chiều dài `l` phình `+25%` từ `4.35 m` lên `5.44 m`, gấp `1.25x` cụm điểm LiDAR), `sequence_04 · track 5 · frame 0–19` (`l = 9.50 m` gấp `1.99x` cụm điểm LiDAR thật `4.77 m`), và `sequence_03 · track 2 · frame 6–9` (`max_yaw_jump_deg = 180.0 deg`, mũi xe quay ngược `180°` trong 4 frame) |
| Họ lỗi | `size drift` / `size plausible` / `yaw lật` (`LBL`) |
| Người gán nhãn đang khổ ở đâu | Khi nội suy hoặc kéo chỉnh biên cuboid ở các frame xa thưa điểm LiDAR, kích thước `(l, w, h)` của cùng một chiếc ô tô bị trôi phình ra hoặc mũi hướng `yaw` bị đảo ngược `180°` mà giao diện 3D khó nhìn ra ngay nếu mũi tên hướng mảnh. |
| Hành vi mong muốn trong CVAT | Khi gắn nhãn lớp vật cứng (`Car`, `Truck`), CVAT cung cấp công tắc **`Lock L/W/H across track`** (khóa theo trung vị cụm điểm LiDAR `4.35 m` hoặc `4.77 m` và cảnh báo đỏ khi `l_box / l_lidar > 1.20x`), cùng nút **`Flip Heading 180° (Range)`** để đảo lại góc `yaw + π` trên đoạn `frame 6–9` chỉ với 1 thao tác. |
| CVAT hiện có | CVAT 3D đã hỗ trợ nội suy cuboid dạng Track giữa các keyframe và chỉnh tay kích thước/góc xoay trên 3 hình chiếu trực giao. |
| Còn thiếu | Chưa có ràng buộc hằng số kích thước vật rắn trên toàn Track và chưa có công cụ tự khớp biên theo cụm điểm LiDAR bên trong hay phát hiện bước nhảy góc `180°` ([cvat#6417](https://github.com/cvat-ai/cvat/issues/6417)). |
| Tier | **⭐⭐** |

## Thẻ 3 · 3D Physics & Multi-Witness Ghost Guard (Cảnh báo Hoán đổi ID & Hộp ma Đa nhân chứng)

| Mục | Nội dung |
| --- | --- |
| Nguồn | Lỗi nhãn/mô hình tiền gán nhãn thật hôm nay + chỗ đau số `3` trong nhật ký |
| Lỗi thật hoặc chỗ đau hôm nay | `sequence_03 · track 4 & track 6 · frame 11–12` (`implied_speed = 84 m/s` do đổi nhầm ID hai xe đỗ cách `8.45 m`) và `sequence_04 · track 90 · frame 4–11` (`0` điểm LiDAR suốt 8 frame liên tiếp, chiếu vào `cam01` và `cam05` có `max_iou = 0.04 < 0.15` — ghost box rỗng hoàn toàn) |
| Họ lỗi | `ID swap` / `ghost` / `vật lý` (`LBL` / `MDL`) |
| Người gán nhãn đang khổ ở đâu | Các hộp ma do mô hình pre-annotation sinh thừa hoặc hai track bị tráo ID ở 1 frame giữa chuỗi rất dễ lọt qua mắt người nếu không kiểm đếm số điểm LiDAR bên trong hộp và vận tốc tức thời giữa hai frame. |
| Hành vi mong muốn trong CVAT | Khi lưu job hoặc chuyển frame, CVAT tự động tính số điểm LiDAR trong từng cuboid, IoU với detection 2D trên các camera và vận tốc tâm hộp $\Delta s / \Delta t$: nếu `pts < 10` kèm `IoU < 0.15` trong `>= 3` frame thì gắn nhãn cảnh báo **`GHOST BOX`** (cho phép xóa 1 click); nếu hai track cùng nhảy `v > 50 m/s` ngược chiều nhau ở cùng cặp frame thì gợi ý nút **`Swap IDs (Track A ↔ Track B from Frame k)`**. |
| CVAT hiện có | CVAT lưu thuộc tính `track_id` trên Track 3D và cho phép tách/ghép track thủ công trên giao diện 2D, kèm API `/api/issues` cho job 2D. |
| Còn thiếu | Workspace 3D chưa hiển thị số điểm LiDAR nằm trong cuboid, chưa kiểm tra đồng thuận 2D–3D ([cvat#6417](https://github.com/cvat-ai/cvat/issues/6417)) và chưa có thao tác hoán đổi đuôi hai Track 3D từ frame $k$. |
| Tier | **⭐⭐** |

---

## Tính năng đã làm thật: Thẻ số 1 (`CVAT Fusion Doctor & Smart Audit Router`)

**Chạy lại (1 dòng lệnh duy nhất ≤ 5 dòng, chạy từ gốc repo):**

```bash
python ket-qua/tinh-nang/fusion_doctor.py --data data --thresholds ket-qua/thresholds.yaml
```

**Đầu ra:**
- Tệp bảng điều khiển trực quan: `ket-qua/tinh-nang/fusion_doctor_dashboard.html` (mở trực tiếp bằng trình duyệt Edge/Chrome; nhìn ngay lưới đèn tín hiệu Xanh/Vàng/Đỏ `20 frame × 3 camera`, chẩn đoán `CALIB_STEP` kèm góc bù yaw đề xuất vs `TIME_SYNC` kèm độ trễ ms, gợi ý sửa cuboid và danh sách lượt mở ảnh được định tuyến; chứa **0 ảnh dữ liệu**).
- Tệp tổng hợp số liệu máy đọc: `ket-qua/tinh-nang/doctor_summary.csv` (12 dòng `sequence_01..04 × 3 camera`).

**Số đo trước / sau (có mẫu số rõ ràng trên `sequence_01..04`):**

| Sequence | Trước (duyệt thủ công / chỉ dùng cờ cơ bản) | Sau (có `fusion_doctor.py`) | Ghi chú cải thiện định lượng |
| --- | --- | --- | --- |
| `01` | `60/60` khung `frame×cam` nếu lướt tay (nhóm dùng `4/60` lượt khi dò thêm ranh giới) | **`3/60` khung** cần mở (`frame 10` xe đỗ & xe chạy trên `cam03`, `frame 15` `track 3` trên `cam01`) | Tự chỉ định chính xác điểm gãy CUSUM `frame 8` và ước lượng luôn góc bù yaw **`-0.92 deg`** (hạ sai số từ `18.7 px` về `2.2 px`) |
| `02` | `60/60` khung `frame×cam` phải lướt để dám kết luận sequence sạch | **`1/60` khung** mở đối chứng (`frame 10`, `track 7`, `cam03`) | Toàn bộ `60/60` ô đèn tín hiệu màu xanh/vàng nhạt (`0` ô đỏ), tiết kiệm `59/60` khung ảnh |
| `03` | `60/60` khung nếu lướt tay; luật `moving_only` cũ chỉ bắt **`10/20` frame** (`frame 0–9`) trên `cam05` | **`4/60` khung** cần mở; lưới đèn đỏ + hồi quy bắt **`16/16` frame** có xe chạy trong cổng `120 px` và kết luận lỗi đồng bộ **`20/20` frame** | Khắc phục điểm mù khi xe gần vượt cổng `120 px`; tự ước lượng độ trễ **`~195.0 ms` [IQR `168–244 ms`]** |
| `04` | `60/60` khung nếu lướt tay để tìm lỗi nhãn 3D | **`2/60` khung** cần mở (`track 5` và `track 90` trên `cam01`), `0` lượt phải mở để nghi ngờ cảm biến | Xác nhận ngay 3 camera sạch, gợi ý thu `track 5` từ `9.50 m -> 4.77 m` và xóa ghost `track 90` |
| **Tổng `01–04`** | **`240` khung `frame×cam`** (hoặc `12/30` lượt nhóm làm tay, lọt `10/20` frame trễ đồng bộ `seq03`) | **`10/240` khung (`10/30` lượt)** xác nhận trọn vẹn `11/11` cờ & `20/20` frame đồng bộ `seq03` | **Giảm `230/240` khung phải lướt (`-95.8%`), tiết kiệm thêm `2` lượt so với cách cũ của nhóm (`10/30` so với `12/30`)** |

**Giới hạn đã biết:**
- Bộ ước lượng góc bù `yaw` hiện mới quét 1 bậc tự do quanh trục đứng camera (`yaw` từ `-2.5°` đến `+2.5°`), chưa đồng thời tối ưu `pitch/roll` hoặc biến dạng méo ống kính góc rộng (fisheye distortion) ở rìa ảnh.
- Phép ước lượng độ trễ `Δt (ms)` cần có ít nhất 1 xe chuyển động đủ nhanh (`v > 2 m/s`, tốc độ ảnh `> 20 px/s`) xuất hiện trong khung nhìn của camera đó; nếu cả sequence chỉ toàn xe đỗ đứng yên (`v = 0`) thì không camera nào bộc lộ được lỗi đồng bộ thời gian.

**Dùng AI?** Có: dùng trợ lý AI trên mã nguồn Python và số liệu tọa độ JSON/PCD/CSV (tuyệt đối không đưa ảnh `.jpg` vào AI); kiểm chứng lại toàn bộ bằng cách chạy trực tiếp script trên `data/sequence_01..04`, đối chiếu từng con số trong `doctor_summary.csv` với `track_health_01..04.csv`, `flags_01..04.csv` và các gói task CVAT 3D.

**Tốn lượt mở ảnh?** Không (`0` lượt tốn thêm): công cụ chỉ tính toán trên vector hình học/tọa độ và xuất lưới màu số liệu HTML, hoàn toàn không hiển thị hay nhúng ảnh camera.

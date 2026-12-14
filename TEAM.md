# Team · Day 27

## Thông tin nhóm

- Tên nhóm (mã nhóm): DoHuyKien-2A202603216 (Lam ca nhan)
- Lớp / Level: L2
- Nhánh thực hiện: C (tích hợp trọn vẹn mở rộng Nhánh B + Nhánh C + Điểm cộng Xưởng tính năng CVAT)
- Repo nhóm: `K5-L2-DAY27-DoHuyKien-2A202603216-FusionAudit`

## Thành viên

Làm cá nhân (đã xác nhận với Coach), một thành viên kiêm nhiệm cả 4 vai trò `P1`–`P4` để đảm bảo tương thích bộ kiểm tra tự động `labkit`.

| STT | Họ tên | MSSV | Email | Bí danh | Vai trò |
| --: | ------ | ---- | ----- | ------- | ------- |
|   1 | Do Huy Kien | 2A202603216 | dohuykien5205.kansy@gmail.com | P1 | Trưởng guideline (chốt ngưỡng `thresholds.yaml`, ghi lý do từ phân bố) |
|   2 | Do Huy Kien | 2A202603216 | dohuykien5205.kansy@gmail.com | P2 | Người chạy lệnh (`labkit`, `fusion_checks_l2.py`, giữ tên tệp) |
|   3 | Do Huy Kien | 2A202603216 | dohuykien5205.kansy@gmail.com | P3 | Trưởng nhật ký (`audit_log.csv`, giữ quỹ 30 lượt; kiêm Điều phối) |
|   4 | Do Huy Kien | 2A202603216 | dohuykien5205.kansy@gmail.com | P4 | Trưởng QC (`qc6.csv`, kiểm mỗi nhận định có một con số) |

Phân bổ máy CVAT local (`http://localhost:8080`): toàn bộ các gói task `D27-DOHUYKIEN-seq01..05` được đóng gói ra `../d27-cvat/` ngoài repo. Vai `P3` quản lý tập trung nhật ký `ket-qua/audit_log.csv` để đảm bảo không vượt quỹ 30 lượt, tối đa 3 lượt/track và 10 lượt/sequence.

## Ghi nhận T1 · Ba nhân chứng (frame 0, sequence 01)

- Xe đỗ track: Track 4 (tốc độ trung vị 0.36 m/s) và Track 5 (0.46 m/s) tại frame 0 có cuboid 3D ôm khít cụm điểm LiDAR (397–478 điểm), hình chiếu lên cả 3 camera `cam01`, `cam03`, `cam05` đều khớp sát thân xe (độ lệch tâm chỉ 0.6–2.9 px).
- Xe chạy track: Track 8 (tốc độ trung vị 10.74 m/s) và Track 7 (13.05 m/s) tại frame 0 cũng đồng thuận giữa đám mây điểm LiDAR, cuboid 3D và hình chiếu trên cả 3 camera `cam01`, `cam03`, `cam05` (độ lệch tâm 0.3–3.0 px).
- Nhân chứng đang bất đồng (nếu có): Tại đúng frame 0 của `sequence_01`, cả ba nhân chứng (điểm LiDAR, cuboid 3D và ảnh ngữ cảnh trên cả 3 camera) hoàn toàn đồng thuận; sự bất đồng của hình chiếu trên `cam03` chỉ xuất hiện từ frame 8 trở đi (nhảy bậc lên 1.10 deg, tương đương 18.8–20.4 px).

## Cá nhân

Báo cáo cá nhân đặt trong `report/team/` theo dạng:

```text
report/team/2A202603216_DoHuyKien.md
```

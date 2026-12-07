# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Claude (claude.ai) | Đọc đề và chia bước làm; gợi ý lý do cho 6 câu Dự đoán; gợi ý mã cho các TODO CP1–CP5 và cách sửa B1–B4; soạn nháp báo cáo từ các tệp `results/` | Khi chép mã sang máy, tệp `starter/timing.py` bị rỗng/sai nên `run.py all` báo `AttributeError: module 'starter.timing' has no attribute 'estimate_tau'` và điểm chấm thử chỉ 50/70; phát hiện nhờ `run.py all` và `evaluate.py`, kiểm lại bằng `Select-String -Pattern "^def "` rồi chép lại đúng tệp. Ngoài ra `classify_offset` cho d = −3,34 cm trong khi quét lưới cho −2,20 cm: không phải lỗi mà do fit bỏ qua khoảng cách 0,3 m giữa camera và LiDAR theo trục x (GUIDE.md), nên chỉ dùng kết quả fit làm điểm xuất phát |

Kết quả tự kiểm chứng: sau khi sửa extrinsics, RMS tái chiếu ở S0 giảm từ 22,87 px xuống 0,07 px (dưới ngưỡng 1 px). Mình kiểm tra thêm bằng cách so τ suy độc lập từ độ dịch thế giới ở S1 (132,9 ms) và S2 (133,7 ms) với τ quét cost (133,25 ms): ba giá trị khớp nhau trong khoảng 1 ms, và tỉ số độ dịch S1/S2 = 1,99 đúng bằng tỉ số vận tốc. Toàn bộ test `pytest` và `python evaluate.py` (70/70 trên dữ liệu công khai) đều đạt.

## Việc tốn nhiều thời gian nhất

CP5, đặc biệt là `project_center_at_camera_time` và `world_shift`: phải giữ đúng chuỗi {L} → {B} → {W} (pose lúc LiDAR đo) → {B} (pose lúc camera chụp) → {C}, nhớ dùng Rᵀ khi đi ngược từ {W} về {B}, và nhớ rằng thời điểm đo thật của điểm là `scan_stamp − τ + t_rel`. Hiểu vì sao τ ước lượng với calib ban đầu lệch thêm 17 ms (lệch xoay của LiDAR trông giống lệch góc do quay ω·τ ở S3) cũng mất khá nhiều thời gian.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra timestamp của từng cảm biến trước tiên: camera và LiDAR gắn timestamp lúc đo hay lúc driver nhận (lỗi kiểu B4), các đồng hồ có cùng nguồn (PTP/trigger phần cứng) không, và τ có ổn định theo thời gian không. Cách kiểm: ghi một log có đoạn đứng yên (để sửa extrinsics trước) rồi một đoạn quay tại chỗ, quét cost theo τ như CP5 và lặp lại ở vài thời điểm khác nhau trong ngày.
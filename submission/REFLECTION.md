# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Antigravity | Hỗ trợ triển khai các hàm trong `starter/*.py`, chạy kiểm thử, sinh kết quả và tổng hợp báo cáo | Ở bản đầu tiên của `world_shift`, AI gọi `interp_pose` trên toàn bộ tâm cọc trước khi lọc theo đoạn `S0–S2`, dẫn tới `ExtrapolationError` khi chạy `run.py all` với `tau=0`. Phát hiện qua traceback của `run.py all` và sửa bằng cách lọc mask từng đoạn trước khi nội suy. |

Nếu không dùng AI, ghi "không dùng" trong bảng. Mô tả một kết quả bạn tự kiểm chứng và cách kiểm tra.
- Tự kiểm chứng bằng `python run.py check CP1`..`CP5`, `python evaluate.py` (đạt 70.0/70.0 điểm công khai trên P1, P2) và `python run.py all` trên log riêng `2A202603544` (kiểm tra `rms_after_px = 0.04 px < 1 px` và `ratio = 1.97 ≈ v_S1/v_S2`).

## Việc tốn nhiều thời gian nhất

Kiểm tra kỹ các quy ước hệ toạ độ (`T_a_b`, trục optical vs body, thứ tự nhân ma trận) và xử lý các biên thời gian khi nội suy pose (`ExtrapolationError` ở `world_shift` và ngưỡng `v <= cy` trong `depth_from_ground`).

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra lại đồng bộ đồng hồ (PTP/NTP hoặc hardware trigger) và đo biến thiên độ trễ `τ` thực tế giữa camera và LiDAR, đồng thời kiểm tra lại `T_B_L` trên cả đoạn đứng yên lẫn đoạn quay tại chỗ trước khi chạy mô hình nhận thức 3D.

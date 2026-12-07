# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Do sai số extrinsics (lắp đặt cảm biến: lệch góc xoay θ hoặc lệch vị trí tịnh tiến d giữa LiDAR và camera so với `calib.json`), vì khi đứng yên độ trễ thời gian không gây lệch. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Do chênh lệch thời gian (độ trễ timestamp τ của LiDAR so với thời điểm đo thật và chưa nội suy/đồng bộ pose robot giữa thời điểm đo của LiDAR và camera). |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến d làm sai lệch pixel Δu giảm tỉ lệ nghịch với khoảng cách (Δu ≈ f·d/Z), còn lệch xoay θ cho Δu ≈ f·tan(θ) gần như không đổi theo Z. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Độ lệch do trễ thời gian τ thay đổi tỉ lệ thuận với vận tốc (Δp ≈ v·τ), chạy càng nhanh thì lệch càng lớn. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | Đoạn S3 (quay tại chỗ 90°/s), vì góc quay tạo ra dịch chuyển góc lớn trên ảnh (Δu nhạy với Δψ·f) và không bị giảm theo 1/Z như chạy thẳng. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder đáng tin nhất vì chỉ tích phân vận tốc bậc 1; IMU tích phân gia tốc bậc 2 nên sai số do bias tăng theo t², còn giữ mẫu GNSS cuối sẽ sai bằng toàn bộ quãng đường đi được. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30.01 | (4.407 s, 0.066 s); (5.541 s, 0.066 s) | — |
| LiDAR | 10.00 | không có | 78.22 |
| odom | 100.00 | không có | 9.83 |
| GNSS | 10.00 | (11.950 s, 3.100 s) | 2051.83 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 25.93, encoder 0.29, giữ mẫu GNSS cuối 45.00.

Vì sao sai số vị trí của IMU tăng theo t²: Tích phân hai lần một sai số gia tốc không đổi (bias `b_a`) cho vận tốc sai `v_err(t) = b_a · t` và vị trí sai `p_err(t) = 0.5 · b_a · t²`, nên thời gian tăng gấp đôi thì sai số vị trí tăng gấp bốn.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 11.39 px | Sai số lắp đặt extrinsics giữa LiDAR và camera (cả lệch xoay θ và lệch ngang d) | Đo `du` theo khoảng cách Z ở đoạn S0 và fit `du = a + b/Z` (`classify_offset`) để tách thành phần không đổi theo Z (xoay) và thành phần tỉ lệ `1/Z` (tịnh tiến) | θ = 0.875°, d = -2.15 cm; RMS tái chiếu trước/sau khi sửa: 11.39 / 0.04 px | Cập nhật `T_B_L` bằng `make_T(rot_z(θ) @ R_cũ, t_cũ + (0, d, 0))` | `calib_corrected.json` (tham số `T_B_L`) |
| Khi chạy: lệch 0.175 m (S1) / 0.089 m (S2) | Độ trễ timestamp LiDAR `τ` (scan_stamp gắn lúc nhận) và chưa nội suy pose theo thời điểm đo từng điểm | So sánh độ dịch cọc trong `{W}` ở hai vận tốc khác nhau (`world_shift`) và quét cost theo `τ` trên S1, S2, S3 (`estimate_tau`) | τ = 116.0 ms; độ dịch ở S1/S2 = 0.1749 / 0.0887 m (tỉ lệ 1.97) | Dùng `t_point = scan_stamp - τ + t_rel`, nội suy pose từ `odom` để đưa điểm về `{B}` tại `t_meas` và deskew trong vòng quét | Pipeline đồng bộ thời gian (`starter/timing.py`, tham số `tau_s`) |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Camera và LiDAR chỉ quan sát tương đối lẫn nhau qua phép chiếu `ᶜT_L = (ᴮT_C)⁻¹ · ᴮT_L`. Mọi sai lệch đều có thể quy về `ᴮT_L` hoặc `ᴮT_C` mà không ảnh hưởng tới `ᶜT_L`, nên không có thông tin ngoại lai để tách riêng từng cảm biến so với `{B}`.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost. Ở S0 robot đứng yên nên pose không đổi theo thời gian, RMS (`curves.S0`) gần như phẳng quanh ~0.87–0.93 px với mọi `τ`. Ở S2 robot chạy chậm (0.75 m/s) dọc hướng nhìn nên dịch chuyển theo chiều sâu chỉ làm đổi nhỏ toạ độ pixel (`curves.S2` đáy thoải). Ở S3 robot quay tại chỗ 90°/s nên sai số `τ` tạo ra sai số góc `Δψ = ω·Δτ`, làm lệch ngang trên ảnh `Δu ≈ f·ω·Δτ` rất lớn (~192 px tại `τ=0`), tạo đáy cực tiểu rất nhọn trong `curves.S3` và `fig_cp5_cost.png`.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? Chỉ có log đứng yên thì tìm được extrinsics tương đối `ᶜT_L` (θ, d), nhưng không tìm được độ lệch thời gian `τ` vì pose không thay đổi. Sau va chạm cần log có cả đoạn đứng yên (tách sai số extrinsics không bị nhiễu thời gian) và đoạn chuyển động quay (hoặc quay + tịnh tiến nhanh) để xác định lại `τ`.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 108.25 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là -7.75 ms. Giải thích kết quả: Khi dùng `calib` ban đầu còn lệch góc `θ ≈ 0.875°`, quá trình tối ưu `τ` trên đoạn quay S3 cố gắng bù phần lệch góc cố định này bằng cách dịch thời gian `Δτ ≈ -θ / ω ≈ -0.875° / 90°/s ≈ -9.7 ms`, làm ước lượng `τ` bị chệch xuống 108.25 ms thay vì giá trị đúng 116.0 ms.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` báo `normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K` (`[0.45, -0.3]` thay vì `[0.1, 0.05]`) | Hoán đổi `cx = K[0, 2]` và `cy = K[1, 2]`: lấy `K[1, 2]` cho trục x và `K[0, 2]` cho trục y | Sửa thành `K[0, 2]` cho x và `K[1, 2]` cho y |
| B2 `frames.chain` | `test_chain_order_b2` báo `chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước` | Nhân tích luỹ ngược thứ tự: `out = T @ out` | Sửa thành `out = out @ T` |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` báo `(1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}` (ra `[10, 1, -0.5]`) | Hàng 2 của ma trận xoay đặt `[1.0, 0.0, 0.0]` (`y_B = +x_C`) thay vì `[-1.0, 0.0, 0.0]` (`y_B = -x_C`) | Sửa hàng 2 thành `[-1.0, 0.0, 0.0]` |
| B4 `timing.camera_time` | `test_camera_time_b4` báo `ghép theo thời điểm đo, không theo lúc nhận` (`[1.03, 2.03]` thay vì `[1.0, 2.0]`), làm `estimate_tau` lệch -30 ms | Trả về `cam["t_recv"]` (trễ hơn 30 ms) thay vì `cam["t_meas"]` | Sửa thành `return cam["t_meas"]` |

## 6. Đối chiếu dự đoán

Với từng dự đoán ở mục 1:
1. Đúng: khi đứng yên, RMS lệch 11.39 px hoàn toàn do sai số extrinsics (`θ = 0.875°`, `d = -2.15 cm`); sau khi sửa `T_B_L`, RMS giảm còn 0.04 px.
2. Đúng: khi chạy, độ lệch thêm tỉ lệ với vận tốc do độ trễ `τ = 116.0 ms` chưa được bù bằng nội suy pose.
3. Đúng: `classify_offset` fit được `a = 12.18 px` (do θ) và `b = -11.15 px·m` (do d giảm theo `1/Z`).
4. Đúng: ở `τ = 0`, độ dịch ở S1 (1.50 m/s) là `0.1749 m` và ở S2 (0.75 m/s) là `0.0887 m`, tỉ lệ `1.97` khớp với tỉ lệ vận tốc `~2.00`.
5. Đúng: đường `curves.S3` có đáy nhọn nhất (từ 191.92 px tại `τ=0` xuống 1.30 px tại `τ=116.0 ms`).
6. Đúng: sau 30 s mất GNSS (đi 45.0 m), encoder sai `0.29 m`, nhỏ hơn nhiều so với IMU (`25.93 m`) và giữ mẫu GNSS cuối (`45.00 m`).

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0.1407 / 0.0166 m (`results/cp5_deskew.json`).

Deskew sửa được gì, không sửa được gì: Deskew đưa mọi điểm đo ở các thời điểm `t0 + t_rel[i]` trong cùng một vòng quét (100 ms) về chung một mốc `{B}(t0)`, giúp khử méo hình học (tường bị cong/xoắn khi robot quay ở S3, giảm RMS từ 14.1 cm xuống 1.7 cm). Deskew không sửa được sai số extrinsics `T_B_L`, sai số `τ` nếu chọn sai, hoặc sai số của chính odometry.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở các điểm: (1) dùng cọc phản quang và tường thẳng lý tưởng đã phân đoạn sẵn thay vì người đi bộ chuyển động phức tạp; (2) odometry gần như lý tưởng (100 Hz, nhiễu rất nhỏ), thực tế có thể trượt bánh và trôi; (3) bỏ qua méo ống kính, rolling shutter của camera và biến thiên độ trễ truyền thông (jitter mạng/driver); (4) giả định mặt đất phẳng hoàn toàn. Trên robot thật, các yếu tố này làm đường cost bớt nhọn và đòi hỏi lọc ngoại lai (RANSAC/Huber) cũng như hiệu chuẩn đồng thời nội tham và ngoại tham.

# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

Các giả thuyết dưới đây do Codex đề xuất trước khi triển khai và chạy thí nghiệm. Học viên cần xác nhận phần dự đoán cá nhân.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai số góc lắp và vị trí lắp có thể làm phép chiếu lệch ngay cả khi pose cố định. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Timestamp vòng quét trễ làm hệ thống dùng pose ở thời điểm muộn hơn thời điểm đo. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Thành phần tịnh tiến ngang giảm gần theo 1/Z. Thành phần do góc xoay nhỏ gần như cố định theo Z. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Độ dời cọc trong hệ thế giới do lệch timestamp tăng gần tuyến tính với tốc độ khi chạy thẳng đều. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3, vì sai khác thời gian làm hướng nhìn đổi nhanh và tạo dịch chuyển lớn trong ảnh. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder nếu bánh ít trượt. Bias gia tốc làm vị trí từ IMU trôi theo t² và giữ mẫu GNSS cũ bỏ qua quãng đường đã đi. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| Camera | 30,002 | 15,606762 s (67,022 ms) và 18,807307 s (66,396 ms) | — |
| LiDAR | 9,999 | Không phát hiện | 89,32 |
| Odometry | 100,000 | Không phát hiện | 9,85 |
| GNSS | 10,000 | 11,950 s (3,100 s) | 2 052,28 |

Sau 30 s mất GNSS, sai số vị trí là 25,520 m với IMU, 0,234 m với encoder và 45,000 m khi giữ mẫu GNSS cuối. Lấy trung bình vị trí từ IMU và encoder cho sai số 12,877 m. [Đồ thị sai số theo thời gian](../results/fig_cp1_drift.png).

Với bias gia tốc gần hằng số, lần tích phân đầu cho sai số vận tốc Δv = bₐt. Lần thứ hai cho Δp = ½bₐt². Khi thời gian gấp đôi, thành phần sai số này tăng gấp bốn. Trong S0, bias gyro ước lượng là −0,01195 rad/s và góc yaw tích phân trôi −0,05490 rad trong 4,595 s.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên, RMS lệch 9,707 px | Lệch yaw và lệch ngang giữa hai cảm biến | Khớp Δu = a + b/Z trên 6 cọc ở S0. Thu được a = 12,099 px và b = −35,700 px·m. | θ = +0,8685°, d = −5,202 cm. RMS giảm từ 9,707 xuống 0,088 px. | Xoay extrinsic quanh z và dịch theo y của body | `T_B_L` trong `calib_corrected.json` |
| Khi chạy, cọc bị dịch 0,1581 m ở S1 | Timestamp vòng quét LiDAR trễ | Đo độ dời theo x so với S0 sau khi sửa extrinsics. S1 chạy 1,500 m/s và S2 chạy 0,750 m/s. | τ = 105,00 ms. Độ dời S1/S2 là 0,1581/0,0785 m khi τ = 0 (tỷ số 2,013) và 0,00063/−0,00020 m sau bù. | Gắn mốc đầu vòng quét tại thời điểm đo. Với log dùng mốc lúc nhận, tính thời điểm từng điểm bằng `scan_stamp - τ + t_rel`. | Driver LiDAR cung cấp mốc đầu vòng quét. Pipeline nội suy pose LiDAR tại thời điểm đo từng điểm và pose camera tại `t_meas` giữa phơi sáng. |

[Độ lệch ngang theo độ sâu](../results/fig_cp4_du_vs_Z.png) · [Đường RMS theo độ trễ](../results/fig_cp5_cost.png).

## 4. Đo được và không đo được

1. Phép chiếu khi đứng yên phụ thuộc vào tích ᶜT_L = (ᴮT_C)⁻¹ ᴮT_L. Nhân cả hai extrinsics bên trái với cùng một phép biến đổi sẽ cho cùng tích vì phép biến đổi chung bị triệt tiêu. Cần một chuẩn độc lập gắn với body để quy lỗi cho từng cảm biến. Lab chọn ᴮT_C làm chuẩn để hiệu chỉnh ᴮT_L.
2. S0 gần như giữ nguyên pose khi dịch τ, còn một ít biến thiên do odometry nhiễu. S2 chạy chậm nên một mức dịch τ tạo ra thay đổi vị trí nhỏ. S1 chạy nhanh gấp đôi S2 nên nhạy hơn. Ở S3, góc nhìn đổi khoảng 1,8° khi dịch 20 ms. Tại τ = 84/104/124 ms, RMS theo thứ tự là 0,966/0,969/0,985 px ở S0, 2,464/0,995/2,246 px ở S1, 1,379/1,294/1,319 px ở S2 và 34,236/1,970/31,307 px ở S3. [Dữ liệu các đường RMS](../results/cp5_time.json).
3. Log đứng yên với cọc ở nhiều độ sâu cho phép ước lượng yaw và dịch ngang tương đối. Pose gần như không đổi ở S0 nên dịch thời gian ít ảnh hưởng tới phép chiếu và τ không xác định được tin cậy. Sau va chạm, đo lại RMS chiếu cọc gần và xa khi đứng yên để kiểm tra extrinsics. Sau đó ghi đoạn chạy thẳng ở hai tốc độ để kiểm tra Δx ≈ vΔτ và đoạn quay tại chỗ để đo τ với độ nhạy cao. Kiểm tra lại độ dời cọc và RMS tái chiếu sau khi bù thời gian.
4. Calib ban đầu cho τ = 100,50 ms. Chênh lệch ban đầu trừ đã sửa là −4,50 ms. Sai số extrinsics cũng dịch điểm trên ảnh và hàm tối ưu có thể dịch τ để bù một phần sai số đó trên các đoạn chuyển động. Ước lượng 105,00 ms sau khi sửa extrinsics gần với hai ước lượng độc lập theo độ dời cọc ở S1 và S2 (105,38 ms và 104,71 ms).

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` báo normalize sai với ảnh 1280×720. Thu được (0,45, −0,30), kỳ vọng (0,10, 0,05). | Đảo cₓ và cᵧ. Ảnh vuông với tâm chiếu ở giữa có cₓ = cᵧ nên che được lỗi. | Trừ `K[0, 2]` khỏi u và `K[1, 2]` khỏi v. |
| B2 `frames.chain` | `test_chain_order_b2` báo `chain(A, B)` phải bằng `A @ B`. Thành phần dịch x, y thu được (1, 2), kỳ vọng (−1, 0). | Nhân mỗi ma trận mới từ bên trái nên đảo thứ tự tích. | Duyệt theo thứ tự đầu vào và nhân từ bên phải bằng `out = out @ T`. |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` yêu cầu (10, −1, −0,5) trong hệ body, kết quả thu được là (10, +1, −0,5). | Trục x optical hướng sang phải, ngược chiều trục y body. | Đặt hệ số ở hàng y body, cột x optical bằng −1. |
| B4 `timing.camera_time` | `test_camera_time_b4` báo phải ghép theo thời điểm đo. Kết quả [1,03; 2,03] s muộn hơn [1,00; 2,00] s đúng 30 ms. | Đọc thời điểm nhận ảnh `t_recv`. | Dùng giữa phơi sáng `t_meas` để nội suy pose và ghép số đo. |

## 6. Đối chiếu dự đoán

1. Phù hợp. Hiệu chỉnh cả yaw và dịch ngang làm RMS S0 theo tâm cọc trung bình giảm từ 9,707 xuống 0,088 px.
2. Phù hợp. Sau hiệu chỉnh không gian, riêng bù 105,00 ms làm RMS ghép theo khung ở S1 giảm từ 10,544 xuống 0,990 px.
3. Phù hợp. Fit cho thấy đóng góp tịnh tiến là −35,700/Z px, có độ lớn khoảng 6,28 px ở Z = 5,68 m và 1,03 px ở Z = 34,70 m. Thành phần yaw khoảng +12,10 px nên tổng Δu tăng theo Z khi hai thành phần trái dấu.
4. Phù hợp. Tỷ số vận tốc gần 2 và tỷ số độ dời đo được là 2,013. Sau bù τ, độ dời còn dưới 1 mm ở cả hai đoạn.
5. Phù hợp. Khi giảm τ từ 104 xuống 84 ms, RMS tăng 32,266 px ở S3 và 0,085 px ở S2.
6. Phù hợp với log. Encoder sai 0,234 m, thấp hơn IMU (25,520 m) và giữ GNSS cuối (45,000 m).

## 7. Deskew

Trung vị RMS khoảng cách từ điểm tường tới đường thẳng giảm từ 0,14047 m xuống 0,01661 m trên 32 vòng quét ở S3. [Số đo deskew](../results/cp5_deskew.json) · [Hình trước và sau deskew](../results/fig_cp5_deskew.png).

Deskew dùng pose tại từng thời điểm đo để đưa các điểm về cùng pose lúc đầu vòng quét. Phép bù này giảm méo do robot tự chuyển động trong vòng quét. Sai extrinsics, sai timestamp vòng quét, sai odometry và vật thể chuyển động độc lập vẫn cần xử lý riêng.

## 8. Giới hạn

Log có cọc tĩnh, LiDAR đã phân đoạn, bán kính cọc biết trước và odometry đáng tin. Trên robot thật, ghép nhầm vật hoặc lấy tâm từ một cụm bị che khuất có thể làm lệch cả fit extrinsics lẫn τ. Trượt bánh và rung làm pose nội suy kém chính xác hơn. Nếu độ trễ thay đổi theo tải hoặc camera dùng rolling shutter, một τ cố định cho cả log và một mốc thời gian mỗi ảnh có thể chỉ là xấp xỉ. Sai số tái chiếu và RMS deskew vì thế cần đo lại trên log thật.

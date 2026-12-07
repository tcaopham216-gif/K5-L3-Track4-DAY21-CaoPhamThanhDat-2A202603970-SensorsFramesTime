# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| OpenAI Codex | Đề xuất sáu giả thuyết, soạn mã cho 21 TODO, chạy test để tái hiện và sửa B1–B4, sinh log và bằng chứng theo MSHV, soạn bản nháp báo cáo từ JSON. | Lần đầu Codex chạy lệnh bằng Python mặc định, dùng mã hóa cp1252. Lệnh báo `UnicodeEncodeError` khi in tiếng Việt. Codex chạy lại với Python 3.12 trong môi trường ảo và cờ `-X utf8`. |

Codex kiểm tra chéo CP5 từ `results/cp5_time.json` bằng cách chia độ dời của từng đoạn trong `world_shift_tau0` cho vận tốc tương ứng rồi đổi sang ms. Kết quả là 105,38 ms ở S1 và 104,71 ms ở S2, đều cách kết quả quét lưới 105,00 ms dưới 0,5 ms. Học viên cần bổ sung phép kiểm tra mình trực tiếp thực hiện.

## Việc tốn nhiều thời gian nhất

Nội dung để học viên tự xác nhận. CP5 có nhiều bước cần đối chiếu, gồm dấu trừ của τ trong timestamp, chiều của chuỗi biến đổi và cách xử lý yaw khi qua ±π. Một lỗi ở các bước này có thể làm sai cả phép chiếu và deskew. Học viên cần bổ sung bước mà mình thực sự mất nhiều thời gian nhất.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Gợi ý để học viên tự xác nhận. Kiểm tra camera và LiDAR có dùng chung mốc đồng hồ không. Sau đó quay robot trước một vách thẳng và xem RMS tường có giảm sau deskew không.

# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| OpenAI Codex | Em dùng Codex để đề xuất sáu dự đoán, soạn mã cho 21 TODO, tái hiện và sửa B1–B4, chạy kiểm thử, sinh log theo MSHV của em và viết bản nháp báo cáo từ số liệu. | Lần đầu Codex chạy lệnh bằng Python mặc định. Log hiện `UnicodeEncodeError` khi chương trình in tiếng Việt với mã hóa cp1252. Codex chạy lại bằng Python 3.12 trong môi trường ảo với cờ `-X utf8`. |

Em dùng kết quả kiểm tra chéo do Codex chạy để đối chiếu hai cách ước lượng độ trễ. Trong `results/cp5_time.json`, lấy độ dời cọc khi chưa bù thời gian chia cho vận tốc robot cho ra 105,38 ms ở S1 và 104,71 ms ở S2. Cả hai cách kết quả quét lưới 105,00 ms dưới 0,5 ms. Độ dời ở S1 gần gấp đôi S2 vì robot chạy nhanh gấp đôi, còn độ trễ tính ra gần như nhau.

## Việc tốn nhiều thời gian nhất

Phần em cần đọc kỹ nhất là CP5 vì phải phân biệt thời điểm đo của từng điểm LiDAR với thời điểm chụp ảnh. Em hiểu dấu trừ trong `scan_stamp - τ + t_rel` theo cách này. Driver ghi mốc trễ, nên phải lùi về đầu vòng quét thật rồi mới cộng thời gian tương đối của từng điểm. Sau đó mới dùng pose ở hai thời điểm để đưa điểm LiDAR về hệ camera.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Em sẽ kiểm tra ngay camera và LiDAR có dùng chung mốc đồng hồ và ghi đúng thời điểm đo hay không. Sau đó em sẽ cho robot quay tại chỗ trước một vách thẳng rồi so RMS tường trước và sau deskew. Trên log mô phỏng, chỉ số này giảm từ 14,05 cm xuống 1,66 cm, nên em sẽ dùng cùng phép đo để xem bù chuyển động có hiệu quả trên robot thật không.

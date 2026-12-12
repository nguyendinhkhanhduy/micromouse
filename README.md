# Micromouse · Team 15

Sinh viên học robot tự hành có thể đặt vật cản trên sân ảo và xem xe hai bánh tìm đường vòng tới đích bằng A*.

[![Xe hai bánh đi qua các khối trên sân thi đấu](media/run.webp)](media/run.mp4)

[**Xem toàn bộ lượt chạy trên sân**](media/run.mp4) · MP4 · 19 giây · 720p · Không âm thanh

## Thử chặn đường xe mà không cần phần cứng

Trên Windows, mở PowerShell tại thư mục gốc và chạy một lệnh.

```powershell
.\Web_Sim\START.cmd
```

Giữ cửa sổ máy chủ mở và vào [sân mô phỏng A*](http://localhost:8787/nav-sim.html). Chọn **Chặn một điểm trên tuyến** rồi **Chạy mô phỏng** để xem xe đi theo tuyến mới. Chọn **Xóa vật cản mới** để so sánh với đường ban đầu.

## Xe có tìm được đường qua hai vật cản?

| Bài thử trên máy tính · FW174 | Kết quả |
| --- | ---: |
| Lượt về đích | **16/16** |
| Lượt có va chạm theo mô hình | **0** |

[Bài thử hai vật cản](Docs_Test/Firmware/two_spot_test.c) chạy mã C với 4 cách đặt hai khối, 2 mức tốc độ (200 và 400 mm/s) và 2 trạng thái bật/tắt tăng tốc đầu sân. Đây là kết quả mô phỏng, chưa phải số đo trên xe thật.

![Sân thi đấu của đội](images/san_thi.jpg)

## Khám phá bản xem trước

- **Thử khi đường bị bịt kín** trên sân ảo bằng nút **Thử chắn ngang sân**. Chọn **Về ban đầu** để đặt lại sân.
- **Xem giao diện điều khiển** bằng nút **Xem mô phỏng** trên [dashboard](http://localhost:8787/).
- **Đọc mã tìm đường** từ [bản đồ sân](App/Algorithms/grid_map.c) qua [A*](App/Algorithms/grid_nav.c) tới [bo cua và bám tuyến](App/Algorithms/path_follow.c).

FW174 giới hạn độ giật khi thay đổi tốc độ và dùng gia tốc của tuyến để điều khiển hai bánh. Cả 12 trường hợp trong [bài thử độ giật](Docs_Test/Firmware/jerk_metrics_test.c) đều đạt tiêu chí trên máy tính.

Bản xem trước chứa mã nguồn FW174, dashboard và [bộ kiểm thử](Docs_Test). Mô phỏng trên trình duyệt minh họa cách chọn tuyến, không tái hiện đầy đủ chuyển động của xe thật.

## Kết nối xe thật

Xe dùng STM32F401RCT6, hai động cơ N20 có encoder, mạch TB6612, cảm biến quán tính MPU và bốn cảm biến khoảng cách VL53L0X.

1. Ghép đôi máy tính với HC-05/HC-06. Mở [dashboard](http://localhost:8787/) bằng Chrome hoặc Edge sau khi chạy `START.cmd`.
2. Chọn **9600** baud, bấm **Kết nối Bluetooth** và chọn cổng COM của xe.
3. Trước khi chạy tự động, đặt xe đúng vị trí và hướng tại vạch xuất phát. Giữ dashboard mở trong suốt lượt chạy. Bấm **DỪNG** hoặc phím **Space** để dừng xe.

## Biên dịch và kiểm thử

Script PowerShell dùng bộ công cụ của STM32CubeIDE 2.2.0 trong `C:\ST`. Lệnh sau chỉ tạo `build/vscode/Robot_Xe.elf`. Ngắt nguồn động cơ trước khi nạp firmware.

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .vscode\stm32.ps1 -Mode Build
```

Có thể kiểm tra giao tiếp PID của dashboard bằng Node.js mà không cần kết nối xe.

```powershell
node Docs_Test/Web/pid.test.mjs
```

Các bài thử [firmware](Docs_Test/Firmware) dùng GCC trên máy tính. Mỗi bài có chương trình chạy riêng và có thể cần mô phỏng phần cứng.

# Authors
- Phạm Thành Đạt
- Nguyễn Đình Khánh Duy
- Hoàng Minh Hoàng

# Micromouse
Xe hai bánh của nhóm mình dùng A* để tìm đường vòng khi gặp vật cản trên đường về đích.

[![Xe hai bánh đi qua các khối trên sân thi đấu](media/run.webp)](media/run.mp4)

[Xem trọn lượt chạy trên sân](media/run.mp4) 

## Thử trên máy tính

Bạn có thể thử chặn đường xe ngay trong trình duyệt mà không cần xe thật.

Trên Windows, mở PowerShell ở thư mục gốc của dự án rồi chạy lệnh sau.

```powershell
.\Web_Sim\START.cmd
```

Giữ cửa sổ PowerShell mở trong lúc thử.

1. Mở [sân mô phỏng A*](http://localhost:8787/nav-sim.html) và xem đường đi ban đầu.
2. Bấm **Chặn một điểm trên tuyến** để đặt vật cản ngay trên đường đi.
3. Bấm **Chạy mô phỏng** để xem xe đi vòng.
4. Bấm **Xóa vật cản mới** để so sánh hai đường đi.

Bạn cũng có thể bấm **Thử chắn ngang sân** để chặn hẳn lối đi. Bấm **Về ban đầu** để đặt lại sân.

Để thử giao diện điều khiển, mở [dashboard](http://localhost:8787/) rồi bấm **Xem mô phỏng**. Trình duyệt cho bạn xem cách xe chọn đường, nhưng chỉ mô phỏng một phần chuyển động của xe thật.

## Kết quả mô phỏng với hai vật cản

Xe về đích **16/16 lượt**. Mô hình ghi nhận **0** lượt va chạm.

[Bài thử hai vật cản](Docs_Test/Firmware/two_spot_test.c) chạy mã C của FW174 trên máy tính. Bài thử có 4 cách đặt hai khối và 2 mức tốc độ (200 và 400 mm/s). Mỗi trường hợp chạy 2 lượt, một lượt bật tăng tốc đầu sân và một lượt tắt.

![Sân thi đấu của đội](images/san_thi.jpg)

## Cách xe tìm đường

Xe dùng [bản đồ sân](App/Algorithms/grid_map.c) để tìm đường bằng [thuật toán A*](App/Algorithms/grid_nav.c). Sau đó, [bộ điều khiển](App/Algorithms/path_follow.c) bo các góc cua và điều khiển xe bám theo đường đã chọn.

FW174 giới hạn độ giật khi xe đổi tốc độ. Bộ điều khiển dùng gia tốc dự kiến trên đường đi để tính lệnh cho hai bánh. Trên máy tính, cả 12 trường hợp trong [bài thử độ giật](Docs_Test/Firmware/jerk_metrics_test.c) đều đạt.

Bản xem trước gồm mã nguồn FW174, dashboard và [bộ kiểm thử](Docs_Test).

## Kết nối với xe qua Bluetooth

Xe dùng STM32F401RCT6 và mạch TB6612 để điều khiển hai động cơ N20 có encoder. Trên xe có một cảm biến quán tính MPU và bốn cảm biến khoảng cách VL53L0X.

1. Ghép đôi máy tính với HC-05/HC-06.
2. Sau khi chạy `START.cmd`, mở [dashboard](http://localhost:8787/) bằng Chrome hoặc Edge.
3. Chọn tốc độ 9600 baud.
4. Bấm **Kết nối Bluetooth** rồi chọn cổng COM của xe.

Trước khi cho xe chạy tự động, đặt xe đúng vị trí và hướng tại vạch xuất phát. Giữ dashboard mở trong suốt lượt chạy.

Để dừng xe, bấm **DỪNG** hoặc nhấn phím **Space**.

## Biên dịch firmware

Script PowerShell dùng bộ công cụ của STM32CubeIDE 2.2.0 trong `C:\ST`. Lệnh sau chỉ tạo tệp `build/vscode/Robot_Xe.elf`.

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .vscode\stm32.ps1 -Mode Build
```

**Ngắt nguồn động cơ trước khi nạp firmware.**

## Kiểm thử trên máy tính

Dùng Node.js để kiểm tra giao tiếp PID của dashboard mà không cần kết nối xe.

```powershell
node Docs_Test/Web/pid.test.mjs
```

Mỗi [bài thử firmware](Docs_Test/Firmware) là một chương trình riêng. Dùng GCC để biên dịch từng bài trên máy tính. Một số bài cần mô phỏng phần cứng.

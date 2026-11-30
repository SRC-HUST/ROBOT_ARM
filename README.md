# ESP32S3-USB-HOST-Read-Gamepad-Mobapad-Nintendo-Switch-Pro-Xbox-USB-

Hướng dẫn firmware UART mới: [FIRMWARE.md](FIRMWARE.md).
25/9/2026 11AM
Dã giải mã và đọc được tín hiệu từ gamepad Mobapad bằng esp32s3 qua usb host của esp32s3 ( đã nối 2 chân bridge in-out và usb-otg trên mạch) nên để lái servo thì cắm pin vào chân DC trên mạch adapter trắng JuxiTech, nếu cắm máy tính thì cắm jack nối 2 chân V lại với nhau, nếu nối cho esp32s3 giao tiếp qua 4 dây thì gỡ jack nối ra để esp32s3 cấp nguồn cho mạch adapter
7,4v pin -> servo ( sau có thể thêm mạch buck để lấy điện pin nuôi 5v cho esp32s3 + adapter luôn)
%v từ máy tính - > esp -> gamepad và adapter tín hiệu servo
esp32s3 : TX: io14, RX: io13
Map Joy XL = xoay vai
YL= khớp vai
YR (cần phải dọc) = khớp cẳng tay; XR không dùng
Dpad lên, xuống là cổ tay
ấn A chuyển kẹp giữa raw 400 / 800; ấn B tới raw 1023 để tháo càng hiệu chuẩn. Sau B, A đầu trở về 800.
ấn Xbox ( hình ngôi nhà) là chuyển mode ( sau có thể thêm mode hold kẹp luôn song song mặt đất, stab luôn giữ vị trí theo joy, mode lưu bản đồ quỹ đạo, mode auto,...) còn hiện tại chỉ cần dùng joy điều khiển tốc độ các servo, cho gắp các đồ vật ngoài vào hộp

---

## Cập nhật mới: Chế độ Auto với Động học (FK / IK) và Pick & Place

(Hướng dẫn chi tiết thông số kỹ thuật xem thêm trong [FIRMWARE.md](FIRMWARE.md) và [SCS225_Robot_Arm_Programming_Guide.md](SCS225_Robot_Arm_Programming_Guide.md).)

### Phần cứng & cấu hình cập nhật thực tế
- ESP32-S3 kết nối UART1 tới adapter ở tốc độ `1 Mbps`: `TX: GPIO13`, `RX: GPIO14` (đã xác nhận thực tế; không để PC và ESP32 điều khiển bus cùng lúc).
- Kẹp `ID 6` vận hành trong dải `350` (đóng) ↔ `800` (mở) với cảm nhận tải `gripperContactLoad = 250` và ép thêm `20 raw` khi chạm vật (`1023` vẫn giữ cho thao tác tháo càng khi nhấn B).
- Kích thước cánh tay dùng cho động học (`Kinematics.h` / `Kinematics.cpp`): `H = 73.45 mm`, `L1 = 120 mm`, `L2 = 120 mm`, `L3 (TCP offset) = 95 mm`.

### Các lệnh Serial Monitor (`115200 baud`) mới cho IK & Pick and Place
- `fk`: đọc góc hiện tại và in tọa độ `X, Y, Z, Pitch`, hệ trụ `Theta1, R, Z` và raw 5 servo.
- `torque off` / `torque on`: tắt lực để dắt tay tự do tới điểm cần dạy (nhớ đỡ tay bằng tay), rồi khóa lại đúng vị trí hiện tại mà không giật.
- `save 1`..`save 20` và `points`: lưu tối đa 20 điểm tọa độ FK vào NVS ESP32 và xem lại danh sách đã lưu.
- `home`: đưa tay về tư thế làm việc chuẩn `(190.0, 0.0, 120.0, Pitch = -45.0°)`.
- `stand`: dựng tay thẳng đứng lên trời `(0.0, 0.0, 408.5, Pitch = +90.0°)` để đỗ nghỉ giảm tải cho khớp.
- `ik X Y Z [P]` (mặc định `P = -40°`): giải IK thông minh (tự chỉnh nhẹ góc kẹp nếu chạm biên) và chạy Auto tới tọa độ mục tiêu.
- `pick X1 Y1 Z1 X2 Y2 Z2 [P1 [P2]]` hoặc `pick A to B`: chạy chuỗi gắp–thả 6 bước (`Hover Pick -> Pick -> Lift -> Hover Place -> Place -> Retract`), tách riêng góc gắp điểm đầu (`P1`) và góc thả điểm cuối (`P2`), tự kiểm tra độ võng giữa chặng và chống kẹt mềm khi đóng kẹp.
- `grip open` / `grip close` / `grip <raw>`: đóng mở kẹp trực tiếp từ console khi ở `Manual` trung tính.
- `status`, `scan`, `arm`, `disarm`, `stop`, `bus`, `move J1 J2 J3 J4 G`: kiểm tra bus, thoát lỗi (`state=28` khi quá tải/quá dòng cần gỡ tì + tắt/bật nguồn servo rồi `scan -> arm`) và chạy raw trực tiếp.

### Quy trình dạy điểm, theo dõi bảng `10 Hz` & file báo cáo `RESULT/`
1. Mở monitor bằng PlatformIO (`pio device monitor` — bật sẵn filter `auto_report` trong `platformio.ini`).
2. Trước khi chạy dạy điểm: `grip open` -> `torque off` -> dắt tay tới điểm 1 gõ `save 1` -> dắt tới điểm 2 gõ `save 2` -> `torque on` -> `arm` -> gõ `pick 1 to 2` (lưu ý gắp sát bàn dùng `Pitch` dốc `-65°..-85°` để càng mở không chạm bàn, và tránh khe chết `~24.9°` ngay chính giữa phía sau đế).
3. Trong suốt lệnh `ik`, `pick`, `home`, `stand`, `move`, màn hình in liên tục 2 bảng tọa độ (`X, Y, Z, Pitch`) và thông số debug (`Raw, ErrMax, AgeMax, Vmin, Load, Fail, St`). Khi kết thúc, monitor tự xuất file `.txt` (mở dễ trên Notepad) vào thư mục `RESULT/`.

### Lệnh build, test và nạp nhanh
```powershell
# Chạy unit test động học & bộ điều khiển trên máy tính
g++ -std=c++17 -Itest/host -Iinclude test/host/control_test.cpp src/Kinematics.cpp -o .pio/control_test.exe
.\.pio\control_test.exe

# Biên dịch, nạp ESP32-S3 và mở monitor tự lưu log vào RESULT/
pio run -t upload
pio device monitor
```

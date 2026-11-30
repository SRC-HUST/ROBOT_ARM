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

### Thông số cấu hình
- Kẹp `ID 6` vận hành trong dải `350` (đóng) ↔ `800` (mở) với cảm nhận tải `gripperContactLoad = 250` và ép thêm `20 raw` khi chạm vật (`1023` vẫn giữ cho thao tác tháo càng khi nhấn B).
- Kích thước cánh tay : `H = 73.45 mm`, `L1 = 120 mm`, `L2 = 120 mm`, `L3 (TCP offset) = 95 mm`.

### Các lệnh Serial Monitor mới cho IK & Pick and Place
- `fk`: đọc vị trí hiện tại và in tọa độ `X, Y, Z, Pitch`, hệ trụ `Theta1, R, Z` và raw 5 servo.
- `torque off` / `torque on`: tắt lực để dắt tay tự do tới điểm cần dạy , rồi khóa lại đúng vị trí hiện tại mà không giật.
- `save 1`..`save 20` và `points`: lưu tối đa 20 điểm tọa độ FK vào ESP và xem lại danh sách đã lưu.
- `home`: đưa tay về tư thế làm việc chuẩn `(190.0, 0.0, 120.0, Pitch = -45.0°)`.
- `stand`: dựng tay thẳng đứng lên trời `(0.0, 0.0, 408.5, Pitch = +90.0°)` 
- `ik X Y Z [P]` (mặc định `P = -40°`): giải IK và chạy Auto tới tọa độ mục tiêu.
- `pick X1 Y1 Z1 X2 Y2 Z2 [P1 [P2]]` hoặc `pick A to B`: chạy chuỗi gắp–thả 6 bước (`Hover Pick -> Pick -> Lift -> Hover Place -> Place -> Retract`), tách riêng góc gắp điểm đầu (`P1`) và góc thả điểm cuối (`P2`), tự kiểm tra độ võng giữa chặng và chống kẹt mềm khi đóng kẹp.
- `status`: xem trạng thái tổng (`armed`, `torque`, `fault`, `source`), thông số từng servo (`measured`, `target`, `age`, `state`, `comm`, `PWM`, `V`, `T`, `range`, `readFailures`) và tọa độ `fk` hiện tại.
- `scan`: (chỉ chạy khi đã `disarm`) quét lại EEPROM + feedback cả 5 servo, xóa cờ `fault` và bộ đếm `readFailures` cũ (nếu servo kẹt `state=28` quá tải/quá dòng cần gỡ lực tì và tắt/bật lại nguồn servo rồi `scan -> arm`).
- `arm`: làm mới feedback, kiểm tra bus sẵn sàng và tay cầm ở trung tính (tự bật lại torque nếu đang tắt), rồi kích hoạt tay máy tại vị trí đo hiện tại để chạy gamepad hoặc các lệnh `Auto` (`ik`, `pick`, `home`, `stand`).
- `disarm`: dừng chuyển động và ngừng gửi gói lệnh điều khiển ra bus nhưng vẫn giữ nguyên torque để giữ tư thế tay (bắt buộc chạy trước khi dùng `scan` hoặc `bus`).
- `stop`: ngắt ngay lệnh `Auto` / `Pick & Place` / jog đang chạy và chuyển về chế độ `Hold` (giữ torque chống rơi tay).
- `bus`: (chỉ chạy khi đã `disarm`) `Ping` đọc thử từng ID `1, 2, 3, 4, 6` và in raw hex `RX` + `echo` để kiểm tra dây UART/adapter (`STATUS_PACKET`, `NO_RX_BYTES`, `NO_VALID_STATUS`).


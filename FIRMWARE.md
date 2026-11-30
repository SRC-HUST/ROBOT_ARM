# Firmware ESP32-S3 + SCS225 — manual trực tiếp

## Cách dùng

Cấp nguồn servo, cắm gamepad, để cần giữa và nhả A/B/Home trong 0,5 giây. Firmware đọc vị trí ban đầu của đủ năm servo rồi bắt đầu từ tư thế đó, không home. Các servo có thể bắt đầu ngoài giới hạn ứng dụng/EPROM miễn raw đọc hợp lệ 0–1023. Kẹp đang ở 1023 sau tháo càng hoặc vị trí cũ dưới 400 vẫn giữ nguyên khi boot, không tự nhảy về dải đóng/mở.

| Input | Chức năng |
|---|---|
| LX | ID1 đế |
| LY | ID2 vai, đã đảo chiều theo yêu cầu mới |
| YR / RY | ID3 cẳng tay, đã đảo chiều; XR không dùng |
| D-pad lên/xuống | ID4 cổ tay, đã đảo chiều |
| A | Đảo mục tiêu kẹp ID6 giữa 400 / 800 |
| B | Đưa kẹp ID6 tới raw 1023 để tháo càng/hiệu chuẩn |
| Home khi manual | Đổi dải tốc độ 30–60% / 60–100% |

Deadband 12% loại độ trôi YR 1500–1600/32768. Tốc độ tối đa ESP32: ID1/3/4 500 raw/s, ID2 400 raw/s; gia tốc 1000/800 raw/s². Kẹp mở/B 350 raw/s, đóng tối đa 120 raw/s để cảm nhận tiếp xúc; gia tốc 1000 raw/s². Native speed 1000. Phần trăm joystick tính trên tốc độ cấu hình, không phải tốc độ vật lý đo được. Thả cần giảm tốc rồi giữ.

## Manual không tự FAULT

Theo yêu cầu mới, manual đã bỏ việc tự khóa do sai lệch target/measured, quá giới hạn ứng dụng, mẫu phản hồi cũ/lỗi, byte lỗi servo và chu kỳ xử lý chậm. Đổi tốc độ không cần arm lại. Feedback chỉ phục vụ hiển thị sau khi arm; firmware không tự ngừng gửi chỉ vì mất phản hồi servo.

Bốn khớp chặn cả điểm đặt tích phân trong **giao giới hạn ứng dụng và EPROM đọc từ servo**. Ví dụ vai min ứng dụng 555, min EPROM 555 thì điểm đặt dừng ở 555; nếu EPROM min 570 thì dừng ở 570. Giữ cần ra ngoài không tích lũy xuống 0 hoặc lên 1023. Vận tốc hướng ra ngoài được xóa tại biên, gạt ngược bắt đầu tăng/giảm ngay từ giới hạn, không có đoạn chạy bù và không FAULT. Vẫn tăng tốc theo gia tốc cấu hình khi đảo chiều.

Nếu khởi động ngoài dải, giữ tư thế hiện tại, chỉ cho jog hướng vào dải, không tự nhảy tới giới hạn. Firmware không sửa EPROM; servo vẫn có thể tự giới hạn/bảo vệ. Sai lệch vị trí thực không khóa manual. Nếu khoảng ứng dụng và EPROM không giao nhau, riêng khớp đó giữ điểm đặt thay vì xuất số giới hạn sai.

Kẹp: **A chuyển 400 ↔ 800; B đặt 1023** qua cùng planner. Sau B, lần A đầu trở về 800, lần sau tới 400. Mỗi lần nhấn chỉ tạo một sự kiện; giữ B không lặp thao tác. Nếu nhấn A và B cùng lúc, B ưu tiên. Chỉ nút B yêu cầu mục tiêu bảo trì 1023; auto vẫn dùng dải 400–800. Khi trở về từ 1023, các điểm trung gian trên 800 là bình thường.

Kẹp không có timeout hoặc kiểm tra bám gây dừng. `Gripper target sent` chỉ xác nhận điểm đặt, không khẳng định servo đã tới hoặc đã gắp vật. Không tự cắt torque hoặc sửa EPROM. Nếu giới hạn EPROM ID6 vẫn là 800, lệnh B có thể bị servo chặn; dùng phần mềm Feetech để kiểm tra/cấu hình giới hạn phù hợp việc hiệu chuẩn, firmware không tự ghi lại giới hạn này.

Vẫn giữ: đọc vị trí hợp lệ trước lần arm đầu, dừng khi mất USB, lệnh stop/disarm do người dùng. Sau mất USB hoặc stop, đưa cần giữa rồi nhấn/nhả Home để tiếp tục. Khi loop bị chậm, chỉ tích phân tối đa 40 ms mỗi lượt để tránh nhảy điểm đặt. Các giới hạn tốc độ/gia tốc vẫn chỉnh được để tune.

## Tune lực bám kẹp bằng load (“Torque”)

Chỉnh tại `include/RobotConfig.h`, build và Upload lại (không cần save NVS):

```cpp
constexpr int gripperContactLoad = 80;       // Tham số chính để tune
constexpr uint8_t gripperContactSamples = 2;
constexpr float gripperClosingSpeed = 120;  // raw/s, chỉ khi đóng
```

Khi A đóng, firmware đọc thêm ID6 mỗi chu kỳ (~20 ms), lấy trị tuyệt đối PWM/load. Hai mẫu đọc thành công liên tiếp >=80 sẽ hủy mục tiêu đóng còn lại, đặt mục tiêu giữ bằng vị trí thực vừa đọc, đặt vận tốc kẹp bằng 0 và in `GRIP CONTACT load=... threshold=80 holdRaw=...; A opens`. Không bù thêm độ đóng, không tự bóp lại khi load giảm. Tay vẫn điều khiển bình thường; A tiếp theo mở. Mở kẹp, B hiệu chuẩn và auto không dùng cảm nhận này. Nếu chưa chạm ngưỡng, A vẫn đóng về 400 như trước.

80 là ngưỡng khởi đầu thấp để thử, khoảng 8% thang PWM/load 0–1000, **không phải 8% lực kẹp hay mô-men định mức**. Nếu dừng quá sớm hoặc giữ chưa chắc, thử 90 rồi 100, tăng từng 10–20. Nếu bóp mạnh, hạ 60 rồi 40. Nếu dừng ngay khi chạy không tải, quan sát `status` và log CONTACT để phân biệt ma sát/gia tốc với tiếp xúc; có thể giảm tốc đóng. Tăng số mẫu xác nhận sẽ lọc xung tải tốt hơn nhưng phản ứng chậm hơn.

Sau tiếp xúc servo vẫn giữ vị trí bằng điều khiển bên trong, không có giới hạn mô-men phần cứng mới. Đây là dừng đóng theo tải, chưa phải điều khiển lực liên tục hoặc bảo đảm không làm hỏng vật. Mẫu đọc lỗi không được tính là tiếp xúc; khi không có phản hồi hợp lệ, tính năng cảm nhận không phát hiện được tiếp xúc. Không thêm FAULT toàn tay.

## UART và nguồn

Cấu hình thực tế: **TX GPIO13 -> T adapter, RX GPIO14 <- R adapter**, chung GND, 1 Mbps 8N1. Nhãn T/R đã được người dùng xác nhận bằng thử nghiệm; giữ cách nối đang chạy. Không có chân DIR. Nguồn logic adapter từ ESP32, pin servo và jumper theo README. Không để PC và ESP32 đồng thời điều khiển cùng bus.

ID sử dụng: 1/2/3/4/6, không ID5. SCSCL byte cao trước, thư viện FTServo commit `64922cda46e56b21b8c1d9e830d936a1941645ae`. Giữ USB host và cấu hình N16R8.

## Console và auto tùy chọn

COM22, 115200 baud; monitor có echo, nhận CR/LF. Không cần console để điều khiển gamepad.

- `status`: xem vị trí đặt/đo, tuổi phản hồi, lastReadOK, readFailures, lỗi servo, điện áp/nhiệt độ/current raw.
- `stop`: giảm tốc về giữ; `disarm`: ngừng gửi mục tiêu, không tắt torque.
- `scan`: khi disarm, đọc lại bus; `arm`: khởi tạo lại từ tư thế đo với gamepad trung tính.
- `bus`: khi disarm, Ping ID1 và in RX thô trong 20 ms. NO_RX_BYTES = không nhận byte; echo=1 = thấy gói phát quay lại.
- `joint ID MIN MAX DIR RAW_PER_S RAW_PER_S2 NATIVE_SPEED`: chỉnh cấu hình khi disarm; `save` lưu NVS ESP32. MIN/MAX bốn khớp áp dụng cả manual và auto, kết hợp giới hạn EPROM; nút A/B của kẹp giữ các mục tiêu riêng đã mô tả.
- `move J1 J2 J3 J4 G`: auto một tư thế raw, cần điểm bắt đầu và kết thúc trong giao giới hạn cấu hình/EPROM cùng feedback mới.
- `tcp ...` / `angle ...`: NOT_CALIBRATED.

Chỉ đường auto tùy chọn còn kiểm tra FAULT: feedback quá 350 ms/lỗi servo, tracking error kéo dài, vị trí ngoài giới hạn, deadline và timeout. Gamepad tác động hủy auto. Không có IK, tự kiểm tra va chạm hay phát chuỗi quỹ đạo.

NVS v5: tự nâng v2/v3/v4 trong RAM, đảo chiều đã lưu của ID2 và ID3, đổi dải cấu hình kẹp thành 400–800. Giữ chiều ID1/ID4, tốc độ và các giới hạn tay của v4. Không cần cấu hình lại; `save` tùy chọn lưu v5 để lần sau không thực hiện lại chuyển đổi. Không ghi EPROM servo. Manual vẫn không tự FAULT.

## Kiểm tra phần mềm

```powershell
g++ -std=c++17 -Itest/host -Iinclude test/host/control_test.cpp -o .pio/control_test.exe
.\.pio\control_test.exe
```

Test controller thật với bus giả: boot ngoài giới hạn ứng dụng, chạm biên/gạt ngược, mất phản hồi, byte lỗi, bám chậm, đổi tốc độ, loop trễ, kẹp bị cản và USB mất kết nối; auto vẫn kiểm tra lỗi riêng. Chưa nạp/chạy bản sửa này trên robot thực.

---

## Cập nhật mới: Động học (FK/IK), Pick & Place, Chống lỗi & Auto Report

Phần dưới đây mô tả các mở rộng mới nhất đã tích hợp vào `include/RobotConfig.h`, `include/Kinematics.h`, `src/Kinematics.cpp`, `src/ArmControl.cpp` và `monitor/filter_auto_report.py`.

### Thay đổi cấu hình & thông số vận hành (`RobotConfig.h` / NVS v6)
- **Dải kẹp & cảm nhận tải hiện hành:** cập nhật `StoredConfig` lên `version = 6` với dải kẹp `350..800` (`gripperClosed = 350`, `gripperOpen = 800`), `gripperContactLoad = 250`, `gripperContactSamples = 2`, `gripperClosingSpeed = 120 raw/s` và ép thêm `gripperSqueezeExtra = 20 raw` khi khóa vật (`GRIP LOCKED load=... threshold=250 holdRaw=...`).
- **Thông số Auto & giao tiếp UART:** `feedbackMaxAge = 450 ms`, `autoSpeedFactor = 0.65f`, `autoReachTolerance = 14.0f raw`, `autoTelemetryPeriodMs = 100 ms` (`10 Hz`), `maxSavedPoints = 20`, tư thế chuẩn `homeX = 190.0, homeY = 0.0, homeZ = 120.0, homePitch = -45.0`.
- **Cải tiến bus half-duplex & chẩn đoán:** `ServoBus::transact()` dùng timeout `5 ms`, lọc cả echo bị cắt `0xFF` đầu (`ClippedHeader`), ngắt rảnh `1200 us` sau `2500 us`; `Source::Auto` thực hiện `1` lần đọc bù tức thì nếu feedback quá hạn nhưng `valid && state == 0`, và `jointFault()` in snapshot cả 5 servo.

### Động học thuận / nghịch (FK / IK) & Không gian làm việc
- **Kích thước cơ học (mm):** `KINEMATICS_H_BASE = 73.45`, `KINEMATICS_L1 = 120.0`, `KINEMATICS_L2 = 120.0`, `KINEMATICS_L3 = 95.0`.
- **Hiệu chuẩn raw ↔ góc (`include/Kinematics.h`):**
  - `ID 1` (Đế yaw): `ZERO_RAW_J1 = 503.0`, `SCALE_J1 = 264.0 / 90.0`.
  - `ID 2` (Vai): `ZERO_RAW_J2 = 1006.0`, `SCALE_J2 = 281.0 / 90.0`.
  - `ID 3` (Khuỷu): `ZERO_RAW_J3 = 599.0`, `SCALE_J3 = 272.0 / 90.0`.
  - `ID 4` (Cổ tay): `ZERO_RAW_J4 = 755.0`, `SCALE_J4 = 276.5 / 90.0`.
- **Quy ước & ràng buộc IK (`solveIKCore`, `solveIKAdaptive`):**
  - Hệ tọa độ: `X+` phía trước, `Y+` bên trái, `Z+` hướng lên, `Pitch = alpha2 + theta3 + theta4`.
  - Tâm cổ tay phải thỏa `r_w >= 5.0 mm` và `30.0 <= d <= 238.5 mm`; dùng nghiệm khuỷu trên (`theta3_rad = -acosf(...)`) và kiểm tra giao giới hạn `EEPROM ∩ config`.
  - `solveIKAdaptive()` thử đúng `Pitch` yêu cầu trước, sau đó chúc xuống tối đa `-35°` (bước `1.5°`) rồi mới ngửa lên tối đa `+20°`. Do `ID 1` chỉ quay hữu hạn (ví dụ `20..1003`), phía sau lưng có khe chết `~24.9°`.

### Bài toán Gắp – Thả 6 bước (`generatePickAndPlacePath` & `PPState`)
- Quỹ đạo bậc 5 (`10u³ - 15u⁴ + 6u⁵`) đồng bộ 5 trục với 6 bước: `1. Hover Pick` (mở kẹp) → `2. Pick` (đóng kẹp theo tải) → `3. Lift` (nhấc thẳng) → `4. Hover Place` (bay sang điểm thả) → `5. Place` (mở kẹp) → `6. Retract` (rút lên).
- **Tách riêng góc gắp và góc thả (`pitch1`, `pitch2`):** Steps `0–2` giữ `actualPitch1` của điểm gắp; Steps `3–5` chuyển sang `actualPitch2` của điểm thả.
- **Độ cao nhấc thích ứng (`solveClearanceWaypoint`):** `Hover Pick` nhấc theo `z1 + 40 mm` thay cho trần cứng `175 mm`; `Lift`/`Hover Place`/`Retract` ưu tiên giữ nguyên `Pitch` và hạ dần độ cao nhấc từng `4 mm` nếu chạm biên tầm với (đảm bảo `Hover Place` và `Retract` không tụt xuống dưới `z2`).
- **Chống võng giữa chặng (`isSegmentClearFK`):** kiểm tra FK tại 3 điểm trung gian (`u = 0.25, 0.50, 0.75`) trên cả 5 đoạn; tự nâng hành trình lên `+75 mm` nếu đoạn `Lift -> Hover Place` võng `> 15 mm` khi xoay `Pitch` lớn, và từ chối quỹ đạo nếu võng dưới `min(z1, z2) - 8 mm`.
- **Giữ vật cứng & chống kẹt mềm (`PPState::Gripping`):** bỏ qua check sai số kẹp `ID6` trong `PP 3/6..5/6` (`holdingObjectInPP`); khi đóng kẹp giữ `softLeadFloor = feedback[4].position - 55` để vật mềm/kẹt nhẹ (`abs(load) < 250`) không gây `persistent following error`, và chốt tại `measured - 20` khi hết bước (`[PICK & PLACE GRIP CLAMP]`).

### Lệnh Console mới & Xuất báo cáo `RESULT/`
- `fk`: in tọa độ Đề-các `(X, Y, Z, Pitch)`, hệ trụ `(Theta1, R, Z)` và raw 5 servo.
- `torque off` / `torque on`: ngắt lực để dắt tay tự do (Free-move, nhớ đỡ tay) hoặc khóa lại đúng vị trí thực không giật.
- `save 1`..`save 20` & `points`: lưu và xem lại tối đa 20 điểm FK trong NVS (key `"waypoints"`).
- `home` / `stand`: về tư thế làm việc `(190.0, 0.0, 120.0, P=-45.0°)` hoặc dựng thẳng đứng lên trời `anglesToRaw(0, 90, 0, 0)` (`Z=408.5 mm, P=90°`).
- `ik X Y Z [P]` / `tcp X Y Z [P]`: giải `solveIKAdaptive` và chạy Auto tới điểm đích.
- `pick X1 Y1 Z1 X2 Y2 Z2 [P1 [P2]]` / `pick A to B`: chạy chuỗi Pick & Place 6 bước (phát cảnh báo `[PICK WARN]` khi gắp thấp `< 35 mm` với pitch nông `< 50°`, pitch bị chỉnh `> 8°`, hoặc quay đế lớn từ vị trí thấp).
- `grip open` / `grip close` / `grip <raw>`: điều khiển kẹp từ console khi đang ở `Manual` trung tính.
- `arm`: kiểm tra điều kiện an toàn, tách rõ thông báo từ chối và làm mới feedback trước khi kích hoạt.
- **Telemetry & báo cáo tự động:** khi chạy `Auto`, bảng đôi `(X, Y, Z, Pitch)` + thông số debug (`Raw, ErrMax, AgeMax, Vmin, Load, Fail, St`) in mỗi `100 ms`; filter [monitor/filter_auto_report.py](monitor/filter_auto_report.py) trên `pio device monitor` tự lưu thành file `.txt` (đọc bằng Notepad) vào thư mục `RESULT/`.

### Kiểm tra phần mềm (đã bổ sung link `src/Kinematics.cpp`)
```powershell
g++ -std=c++17 -Itest/host -Iinclude test/host/control_test.cpp src/Kinematics.cpp -o .pio/control_test.exe
.\.pio\control_test.exe
pio run
```

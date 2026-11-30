# Checklist các điểm tiềm ẩn rủi ro trong `src/`

Tài liệu tham chiếu nhanh các vùng code nhạy cảm trong dự án ESP32-S3 + SCS225 Robot Arm. **Luôn mở file nguồn để kiểm tra số dòng và logic hiện hành vì code có thể đã được chỉnh sửa.**

---

## 1. `src/ArmControl.cpp` — Máy trạng thái, Quỹ đạo & Bus Servo

### 1.1. Máy trạng thái & Điều kiện từ chối lệnh
- **Thông báo lỗi đã tách rõ nguyên nhân (đã cập nhật):** `command("arm")` và `startAutoPose()` đã tách thông báo theo từng điều kiện (`faulted`, `moving`, `gamepad not neutral`, `!ready()` kèm `reportBlockers()`).
- **Biến trạng thái khi chuyển `Hold` / `scan`:**
  - `stop()` không ép `velocity[i] = 0` ngay lập tức (chờ `armTick()` giảm tốc về 0); gọi `arm` hoặc `startAutoPose()` ngay sau `stop()` có thể bị chặn bởi `fabsf(v) > 0.01f`.
  - Khi `fault == true`, `faulted` bị khóa cho tới khi `inspect(true, true)` (`scan`) được gọi; `inspect()` với `fullReset = true` đã reset `failures = 0` và `error = 0`.
- **Refresh feedback khi `arm` lại từ `Hold` (đã vá):** `command("arm")` luôn gọi `refreshAllFeedback(2)` khi được phép `arm` lại từ `Hold`, tránh trượt `fresh(i)` sau `stop` hoặc kết thúc `Auto`.

### 1.2. Giao tiếp UART1 Half-Duplex (`ServoBus`)
- **Timeout và echo/nhiễu khung truyền:** `transact()` dùng timeout `5000 us` (`sc.IOTimeOut = 5 ms`), đã có `echoOffset` bỏ qua cả echo TX bị cắt `0xFF` đầu, mở rộng quét `ClippedHeader` với `expectedLen > 2`, và chỉ ngắt idle `1200 us` sau `2500 us` khi đã có byte vượt qua echo.
- **Retry tức thời trong `Auto` (đã vá):** Nếu feedback quá hạn `feedbackMaxAge` (`450 ms`) trong `Source::Auto` nhưng `valid && state == 0`, vòng kiểm tra thực hiện 1 lần đọc bù `bus.read(i, feedback[i])` trước khi chốt `jointFault`. Nếu vẫn `comm=1`, gần như chắc chắn đường truyền hoặc nguồn servo đang mất thật.
- **Xung đột UART:** `bus` dùng chung `HardwareSerial uart{1}` trên `TX GPIO13 / RX GPIO14`; không được gọi từ task USB Host ở `main.cpp`.
- **Byte trạng thái servo (`state != 0`):** Lỗi phần cứng bên trong SCS225 (quá áp, quá nhiệt, quá tải, lỗi góc) làm `fresh(i)` trả `false` và kích hoạt `jointFault` ngay khi chạy `Auto` (không retry).

### 1.3. Chế độ `Auto` (`move`, `ik`, `pick`), Quỹ đạo & Cảm nhận kẹp (`ID 6`)
- **Đặc tính quỹ đạo bậc 5 (`10u^3 - 15u^4 + 6u^5`):**
  - Tại `10%` thời gian đầu (`u = 0.1`), `blend` mới đạt `0.86%` quãng đường (vận tốc đầu rất chậm, dễ khựng nhẹ qua `Dead Band = 2 raw`); hệ số đỉnh `1.875` kéo dài thời gian tổng `autoSeconds` so với chạy đều/hình thang (`autoSpeedFactor` hiện là `0.65f`).
  - Nội suy đồng thời trong **không gian khớp**, không chia bước thẳng Cartesian giữa 2 waypoint — có thể đi thấp hơn đường thẳng nối hai điểm nếu các khớp quét góc lớn.
- **Sai số tĩnh trọng lực & `Pick & Place` giữ vật cứng (đã vá một phần):**
  - `autoReachTolerance = 14.0f` raw cho 4 khớp định vị; bỏ kiểm tra sai số vị trí của kẹp `ID6` trong các bước giữ vật `ppCurrentStep = 2..4` (`Lift`, `Hover Place`, `Place`).
  - `AUTO timeout` in `AUTO timeout detail IDx` chỉ rõ khớp chưa đạt `autoEnd`.
- **Telemetry & điểm lưu NVS (`save 1..20`, `pick A to B`, `home`, `stand`):**
  - `save 1..20` lưu tọa độ FK `(X, Y, Z, Pitch)` vào NVS key `"waypoints"` (`SavedPointStore`, tối đa 20 điểm); `pick A to B` tách riêng góc `p1.pitch` (cho `Hover Pick`/`Pick`/`Lift`) và `p2.pitch` (cho `Hover Place`/`Place`/`Retract`); `pick X1 Y1 Z1 X2 Y2 Z2 [P1 [P2]]` hỗ trợ thêm góc thả riêng `P2`; `home` đưa về tư thế làm việc chuẩn (`homeX=190, homeY=0, homeZ=120, homePitch=-45`, chỉ chạy theo lệnh console); `stand` đưa tay về tư thế thẳng đứng lên trời qua `anglesToRaw(0, 90, 0, 0)`.
  - Trong `Source::Auto`, bảng tọa độ `X, Y, Z, Pitch` cùng thông số debug (`Raw`, `ErrMax`, `AgeMax`, `Vmin`, `Load`, `Fail`, `St`) in ở chu kỳ `autoTelemetryPeriodMs = 100 ms` (10 Hz, tránh tràn UART0 TX 256 byte và có guard chống tràn âm `now > feedback[i].at`) và in dòng chốt trước khi dừng/fault; `jointFault()` in kèm snapshot cả 5 servo.
  - Filter PlatformIO [monitor/filter_auto_report.py](file:///d:/ESP32S3-USB-HOST-Read-Gamepad-Mobapad-Nintendo-Switch-Pro-Xbox-USB--main/monitor/filter_auto_report.py) (`monitor_filters = send_on_enter, auto_report` trong `platformio.ini`) tự động tách luồng log thành 2 bảng song song và lưu thành file UTF-8-SIG `.txt` mở được bằng Notepad vào thư mục `RESULT/` với tên `Kết quả chạy lệnh <ik|pick and place|home|stand|move> (...).txt`.
  - *Cảnh báo trước khi chạy `Pick`:* `runPickAndPlace()` tự in `[PICK WARN]` nếu `z1 < 35mm` với `|Pitch| < 50°` (nguy cơ mép dưới càng mở `800` quẹt bàn), nếu `solveIKAdaptive` đổi góc `> 8°`, hoặc nếu bắt đầu từ tư thế thấp qua góc quay đế lớn (`J1`).
- **Kẹp vật mềm / kẹt nhẹ ở `PPState::Gripping` (đã vá):**
  - *Lỗi cũ:* Khi vật mềm hoặc kẹt cơ khí nhẹ giữ ngàm dừng mà `abs(load) < gripperContactLoad` (`250`), `target[4]` tiếp tục chạy tới `350` khiến `|target[4] - measured| > trackingTolerance` (`100`), kích `ARM FAULT: persistent following error` chỉ sau `0.8s` (trước cả timeout `4.2s`) hoặc giữ dòng ghì tới `STEP 3/6`.
  - *Đã vá:* Khi `gripClosing`, `PPState::Gripping` giới hạn `target[4] >= feedback[4].position - 55.0f` (`softLeadFloor`), và khi kết thúc nếu `measured - target[4] > KIN_GRIPPER_SQUEEZE_EXTRA + 20`, kẹp chốt `target[4] = measured - KIN_GRIPPER_SQUEEZE_EXTRA` (`20 raw`) cùng log `[PICK & PLACE GRIP CLAMP]`.
- **Fault ngắt giữa chừng ở `Auto` (5 trường hợp duy nhất):**
  - `control deadline exceeded` (`elapsed > 100 ms`), `feedback stale or servo status error` (`!fresh(i)`), `measured position outside limits (+/-5 raw tolerance)`, `persistent following error` (`> 100 + speed * age` trong `>= 800 ms`), `AUTO timeout` (`> autoSeconds*1000 + 6000 ms`).

---

## 2. Mẫu sự cố phần cứng / cơ khí đã xác minh thực tế

- **Sập tay đột ngột xuống bàn giữa không trung + `ID1 age≈465 comm=1` (đã rơi cả retry):**
  - *Dấu hiệu:* `ID1` đã xoay tới góc ~90° (`raw ≈ 237–245`), tay vươn xa (`R ≈ 244–276 mm`), khi hạ nhanh/nhấc tải tay bỗng mất lực giữ và rơi xuống bàn trong ~0.4–0.5s, ngay sau đó báo `ID1 feedback stale ... comm=1`.
  - *Nguyên nhân gốc:* Sụt áp/ngắt dòng đỉnh tức thời (BMS pin 2S, jack DC lỏng, hoặc đầu nối daisy-chain qua servo đế `ID1` bị căng/lỏng khi xoay tới `raw ~240`) làm toàn bộ servo mất lực giữ tạm thời và rơi tay.
  - *Kiểm chứng:* Gõ `status` ngay sau lỗi để đối chiếu `readFailures` của `ID1` so với `ID2..ID6` và thử giảm tầm vươn `R <= 210 mm` / giữ `J1 = 503`.
- **Càng kẹp chạm mặt bàn / kẹt không đóng vào vật ở `Pick`:**
  - *Nguyên nhân:* `fk` đo tới tâm TCP (`L3 = 95 mm`), trong khi `STEP 2/6` mở `800` (~48 mm); ở `Pitch` nông (`-34°..-45°`), ngón dưới thò thấp hơn tâm TCP $\approx r_{\text{jaw}}\cos(\text{Pitch}) \approx 22\text{–}28\text{ mm}$.
  - *Cách xử lý:* Dạy `fk` ở trạng thái `grip open` + `torque on`, hoặc chọn `Pitch = -70°..-85°` trong vùng `R <= 225 mm` để hai ngón mở ngang.
- **Tư thế gập dị (`L1` dựng đứng `~89°`, `L2` cắm `-79°`, `J4` tụt sát biên `492`) hoặc `Hover Place` tụt thấp hơn điểm thả cao (`Z2 = 283 mm`):**
  - *Dấu hiệu:* Khi gắp từ bàn thấp (`Z1 = 27 mm, P1 = -70°`) lên điểm cao (`Z2 = 283 mm, P2 = +4.3°`), `PP 1/6` hầu như giữ nguyên `J2 = 728`, `PP 2/6` bẻ khuỷu chúi xuống và `PP 4/6` dừng ở `159 mm` rồi `PP 5/6` mới bay ngược lên `275 mm`.
  - *Nguyên nhân gốc (đã vá):* Trước đây `pick A to B` ép chung 1 góc `p2.pitch` cho cả bước `Pick` sát bàn (kéo tâm cổ tay `z_w` tụt xuống âm `-53.6 mm` dưới khớp vai) và kẹp trần `zClearance = min(max(z1,z2)+40, 175)`. Đã sửa bằng cách tách `pitch1` (`Hover Pick`/`Pick`/`Lift`) với `pitch2` (`Hover Place`/`Place`/`Retract`) và dùng `solveClearanceWaypoint` thích ứng từng pha.

---

## 3. `src/Kinematics.cpp` & `include/Kinematics.h` — Động học & Quỹ đạo

- **Lệch hiệu chuẩn cơ khí (`ZERO_RAW_*`, `SCALE_*`):** Nếu tháo lắp càng/servo hoặc trượt bánh răng mà không đo lại `ZERO_RAW_J1..J4` và `SCALE_J1..J4`, kết quả `fk`, `ik`, `pick` sẽ lệch so với tọa độ thực.
- **Vùng cấm và chọn nhánh nghiệm cố định trong `solveIKCore()`:**
  - Chặn `r_w < 5.0f`, `d < 30.0f || d > 238.5f`, và chỉ giải một nhánh khuỷu `theta3_rad = -acosf(cos_theta3)`.
  - `solveIKAdaptive()` tự động quét `pitch` xuống tối đa `-35°` rồi lên `+20°` theo bước `1.5°`; có thể dẫn tới góc tiếp cận khác kỳ vọng nếu điểm đích gần biên tầm với.
- **Quỹ đạo & kiểm tra võng giữa chặng trong `generatePickAndPlacePath()` (đã nâng cấp):**
  - Đã tách góc `pitch1` (cụm Gắp: Steps 0–2) và `pitch2` (cụm Thả: Steps 3–5) kèm `solveClearanceWaypoint()` ưu tiên giữ đúng `pitch` trước khi hạ dần cao độ nhấc (`4 mm`/bước) thay cho trần cứng `175 mm`.
  - `isSegmentClearFK()` kiểm tra FK tại 3 điểm trung gian (`u = 0.25, 0.50, 0.75`) trên cả 5 đoạn nối: nếu xoay `pitch` lớn làm đoạn `Lift -> Hover Place` võng `> 15 mm`, tự động tăng độ cao nhấc chuyển bước lên `+75 mm`; vẫn chặn (`return 0`) nếu đường đi võng thấp hơn `min(z1, z2) - 8 mm`. Lưu ý vẫn chưa có bản đồ chướng ngại vật 3D giữa hai điểm.
- **Sai lệch với tài liệu:** Kiểm tra lại `FIRMWARE.md` / `SCS225_Robot_Arm_Programming_Guide.md` vì tài liệu cũ vẫn có chỗ ghi `NOT_CALIBRATED` / chưa có IK dù `Kinematics.cpp` đã triển khai.

---

## 4. `src/main.cpp` — USB Host & Giải mã Gamepad

- **Đồng bộ đa luồng FreeRTOS (Core 0 & Core 1):** `usbClientTask` (Core 1) và `usbLibraryTask` (Core 0) đẩy dữ liệu qua `armPublishGamepad()` / `armGamepadDisconnected()` dùng `portMUX_TYPE padMux`. Tránh gọi trực tiếp hàm điều khiển bus/Serial nặng trong callback ngắt/USB.
- **Nhận diện tay cầm bên thứ ba (clone):**
  - Xbox 360 chỉ nhận gói `0x00/0x14` (`length >= 14`); gói khác sẽ bị bỏ qua.
  - Switch Pro / Mobapad nếu rơi vào fallback report `0x3F` (dòng ~167) sẽ gọi `armGamepadDisconnected()`, làm dừng tay máy.
  - Switch Pro khởi tạo qua `SET_IDLE` / `SET_REPORT` hoặc fallback sang `Interrupt OUT` và chuyển đổi giữa định dạng `Native` / `Wrapped`; lỗi timeout hoặc STALL ở bước init sẽ làm tay cầm không gửi dữ liệu dù đã cắm.
- **Trôi cần analog (Stick drift) & Chống mất kết nối:** Nếu cần analog trôi vượt `deadband` (`0.12f` = 12%), `neutral(p)` trả `false` làm chặn `arm` và tự hủy `Auto` (`manual override`).

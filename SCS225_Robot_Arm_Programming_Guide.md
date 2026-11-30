# Định hướng lập trình cánh tay robot 4 DOF + kẹp SCS225

**Phiên bản:** 1.0 — 25/09/2026  
**Đối tượng sử dụng:** chủ dự án và AI Agent phát triển firmware ESP32-S3 bằng PlatformIO / Arduino framework.  
**Trạng thái:** tài liệu thiết kế; chưa phải firmware đã kiểm thử trên robot.

## 1. Mục tiêu và quy tắc sử dụng tài liệu

Xây dựng hệ điều khiển cánh tay có bốn khớp định vị và một kẹp, hỗ trợ cả **manual** và **auto**, dùng chung lớp giao tiếp servo, hiệu chuẩn, tạo quỹ đạo, kiểm tra giới hạn và giám sát lỗi.

Các mức xác nhận trong tài liệu:

- **Đã xác nhận:** người dùng cung cấp trực tiếp hoặc đọc rõ từ ảnh phần mềm/ảnh chú thích.
- **Đã đối chiếu nguồn:** thông tin từ tài liệu hãng hoặc mã nguồn thư viện đã đọc.
- **Đề xuất thiết kế:** kiến trúc và hành vi phần mềm cần triển khai, không phải tính năng mặc định của servo.
- **Chưa xác định:** phải để trống hoặc thể hiện trạng thái chưa hiệu chuẩn; không tự điền giá trị để làm code có vẻ hoàn chỉnh.

**Yêu cầu bắt buộc với AI Agent:**

1. Giữ nguyên ánh xạ ID `[1, 2, 3, 4, 6]`; ID 5 không được sử dụng trong robot này.
2. Giữ nguyên các mốc vị trí raw trong tài liệu. **Việc quy đổi raw sang góc sẽ làm sau.**
3. Không tự lấy các tia minh họa trong ảnh làm các góc chính xác; không suy hệ số độ/count từ ảnh.
4. Không đồng nhất các mốc raw với giới hạn cơ khí đã xác nhận an toàn.
5. Phần ESP32-S3 đọc gamepad USB **đã hoạt động thành công**. Tích hợp qua adapter với code hiện có; không xây dựng lại USB host, quá trình nhận dạng hay bộ giải mã gamepad.
6. Không tự chọn chân UART, kiểu điều khiển chiều mạch chuyển hoặc ánh xạ nút gamepad khi chưa đọc cấu hình/code thực tế.
7. Không tự chạy về vị trí 512 hoặc một tư thế home khi boot.
8. Lệnh chuyển động thường ngày không được ghi EPROM, đổi ID, baud, PID, chế độ servo hoặc khôi phục mặc định.
9. Có đủ kiến trúc manual và auto; không đóng khung sản phẩm vào một nguồn lệnh duy nhất.

## 2. Phần cứng và cấu trúc cơ khí đã xác nhận

### 2.1. Cấu hình tổng thể

| Hạng mục | Thông tin |
|---|---|
| Bộ điều khiển | ESP32-S3 |
| Môi trường phát triển | PlatformIO, Arduino framework |
| Số servo | 5, tất cả là Feetech SCS225 |
| Bậc tự do định vị tay | 4 |
| Kẹp | 1 servo riêng điều khiển đóng/mở |
| Bus servo | UART TTL một dây tín hiệu, half duplex |
| Mạch giao tiếp | Đã có mạch chuyển UART full duplex → half duplex |
| Thông số bus đang dùng | 1.000.000 baud, 8N1 |
| Kiểm tra từ máy tính | Phần mềm Feetech đã giao tiếp và nhận diện các servo |
| Gamepad USB trên ESP32-S3 | Đã đọc thành công; cần tái sử dụng phần triển khai hiện có |
| Board/flash/PSRAM/chân sử dụng | Đọc lại từ project đang chạy; chưa chốt đầy đủ trong tài liệu này |

PC giao tiếp được với servo không thay thế việc kiểm tra toàn bộ đường ESP32 → mạch chuyển → bus ở cấu hình thực tế. Khi ESP32 điều khiển, không để phần mềm PC đồng thời phát lệnh lên cùng bus.

### 2.2. Ánh xạ khớp

| Tên logic | ID servo | Chức năng | Các bộ phận chuyển động theo |
|---|---:|---|---|
| `base` / J1 | 1 | Xoay trụ đế quanh trục đứng | Toàn bộ cụm tay phía trên |
| `shoulder` / J2 | 2 | Nâng/hạ thanh tay thứ nhất | Cụm từ thanh thứ nhất đến kẹp |
| `elbow` / J3 | 3 | Gập/duỗi thanh tay thứ hai | Cụm từ thanh thứ hai đến kẹp |
| `wrist` / J4 | 4 | Gập/ngửa cụm kẹp | Cụm kẹp |
| `gripper` / G | 6 | Đóng/mở càng kẹp | Các ngón/càng kẹp |

Chủ dự án đã xác nhận cách bố trí trên. Cổ tay là khớp gập/ngửa, không phải một trục xoay độc lập dọc thân kẹp. Kẹp không được tính thành bậc tự do định vị thứ năm của tay.

### 2.3. Kích thước, đo từ tâm trục quay

| Ký hiệu | Định nghĩa | Giá trị |
|---|---|---:|
| `H` | Chiều cao tâm khớp vai so với mặt đáy | **73,45 mm** |
| `L1` | Tâm vai → tâm khuỷu | **120 mm** |
| `L2` | Tâm khuỷu → tâm cổ tay | **120 mm** |
| `TCP offset` | Tâm cổ tay → tâm gắp theo mô tả của chủ dự án | **95 mm** |
| Độ lệch ngang tâm vai với trục đứng của đế | Tâm vai nằm trên đường trục đứng của khớp đế | **0 mm** |

- Các trục quay **vai, khuỷu và cổ tay song song với nhau**.
- “Vai đồng tâm theo phương đứng với đế” có nghĩa tâm vai nằm trên trục đứng của đế; trục quay vai vẫn là trục ngang.
- Khoảng 95 mm hiện được xác nhận là kích thước từ cổ tay tới tâm gắp. Khi dựng mô hình tọa độ cần xác nhận hướng vector TCP trong hệ trục cổ tay và mọi độ lệch lắp ráp; chưa tự suy thêm offset ngang hoặc góc lắp cố định.
- Chưa có dữ liệu đầy đủ về khối lượng các khâu, trọng tâm, tải gắp và hình bao va chạm.

### 2.4. Hệ tọa độ

Ảnh chú thích của người dùng có hệ trục X/Y/Z và chiều quay. Giữ ảnh đó làm tài liệu gốc khi hoàn thiện hiệu chuẩn góc.

Đề xuất cho mô hình phần mềm: gốc tại giao điểm trục đứng đế với mặt đáy, Z hướng lên, X là hướng phía trước tại tư thế tâm đế, Y hoàn thiện hệ thuận tay phải. **Đây là quy ước cần chốt trước khi bật điều khiển theo tọa độ**, không phải suy luận rằng mọi hướng trên ảnh đã được hiệu chuẩn với raw.

## 3. Mốc hiệu chuẩn raw đã cung cấp

### 3.1. Nguyên tắc đọc bảng

`raw` là số vị trí truyền trong giao thức hoặc đọc từ servo. Các hướng “lên”, “xuống”, “sang phải”, “chéo lên trái” dưới đây chỉ mô tả tia trong **ảnh nhìn ngang do người dùng chú thích**, không phải góc khớp tương đối đã quy đổi.

Giữ riêng ba loại thông tin:

1. Mốc raw đã biết.
2. Giới hạn vận hành đã kiểm tra trên cơ khí thực.
3. Phép đổi raw ↔ góc khớp.

Có mốc raw không đồng nghĩa đã hoàn thành hai phần còn lại.

### 3.2. Đế — ID 1

| Mốc do người dùng ghi | Raw |
|---|---:|
| Center | **505** |
| Dương rZ max | **0** |
| Âm rZ max | **1023** |

Theo cách ghi của người dùng, tăng raw từ tâm 505 đi về phía rZ âm; giảm raw đi về phía rZ dương. Chưa gán số độ cho hai đầu. Hai đầu 0/1023 là mốc người dùng cung cấp, chưa tự động chứng minh rằng dây và toàn bộ robot an toàn ở mọi tư thế khi chạy tới đó. Không xử lý đế như khớp quay vô hạn hoặc tự wrap từ 1023 sang 0.

### 3.3. Vai — ID 2

| Tia/mốc trong ảnh | Raw |
|---|---:|
| Tia chéo lên trái, theo thanh tay thứ nhất trong hình | **555** |
| Tia ngang sang phải từ tâm vai | **1023** |

Chưa có đủ dữ liệu để chốt min/max vận hành hoặc raw tại góc khớp 0°. Không tự coi 555 là raw nhỏ nhất của vai.

### 3.4. Khuỷu — ID 3

| Tia/mốc trong ảnh | Raw |
|---|---:|
| Tia chéo lên trái | **596** |
| Tia ngang sang phải | **1023** |
| Tia thẳng xuống | **220** |

Chưa chuyển những tia này thành góc khuỷu tương đối với thanh thứ nhất. Chưa coi khoảng 220–1023 là vùng an toàn cho mọi góc vai.

### 3.5. Cổ tay — ID 4

| Tia/mốc trong ảnh | Raw |
|---|---:|
| Tia thẳng lên | **476** |
| Tia ngang sang phải | **745** |
| Tia thẳng xuống | **1023** |

Các số này là dữ liệu đo/chú thích, chưa dùng để áp công thức góc. Không suy rằng hướng kẹp tuyệt đối so với bàn bằng góc cổ tay tương đối.

### 3.6. Kẹp — ID 6

| Tư thế | Raw | Độ mở giữa càng | Ghi chú |
|---|---:|---:|---|
| Mở hết trong dải vận hành | **800** | **48 mm** | Đã xác nhận |
| Đóng hết trong dải vận hành | **350** | **6 mm** | Đã xác nhận; không phải khe 0 mm |
| “Đóng vừa” theo ảnh | **440** | Chưa đo | Chỉ lưu mốc raw |
| “Tháo càng” theo ảnh | **1023** | Không áp dụng | Tư thế bảo trì; loại khỏi lệnh đóng/mở bình thường |

Định hướng phần mềm:

- Mặc định giới hạn lệnh kẹp thông thường trong **350–800**.
- Raw tăng theo hai mốc đã cho làm kẹp mở rộng hơn.
- Có thể cung cấp giao diện độ mở chuẩn hóa 0–1, nhưng phải ghi rõ đó là tỷ lệ hành trình raw nếu chưa có hiệu chuẩn theo mm.
- Chưa giả định quan hệ raw ↔ độ mở là tuyến tính. Hai điểm 350/6 mm và 800/48 mm được lưu như mẫu hiệu chuẩn.
- Gắp vật là thao tác có trạng thái, không chỉ gửi 350 rồi mặc định đã gắp thành công. Cần điều kiện dừng, timeout và xử lý trường hợp có vật cản.
- Không tự sử dụng 1023 trong manual/auto, home hoặc phục hồi lỗi.

## 4. Thư viện và giao thức SCS225

### 4.1. Nguồn mã đã đối chiếu

Repo chính thức: [FTServo_Arduino trên Gitee][S1], có [bản GitHub chính thức][S2].

Bản mã đã đọc trong quá trình tổng hợp:

- `library.properties`: tên **FTServo**, phiên bản **2.0.0**.
- Commit bản Gitee đã kiểm tra: `64922cda46e56b21b8c1d9e830d936a1941645ae`.
- Các file trọng tâm: `src/SCSCL.h`, `src/SCSCL.cpp`, `src/SCS.cpp`, `src/SCSerial.cpp`, `src/INST.h`.
- Các ví dụ: `examples/SCSCL/Ping`, `WritePos`, `SyncWritePos`, `RegWritePos`, `FeedBack`, `ProgramEprom`.

Nên cố định phiên bản/commit thư viện sau khi build và kiểm tra tích hợp thành công, tránh thay đổi hành vi ngoài ý muốn.

### 4.2. Những điểm cần giữ đúng

- Dùng `#include <SCServo.h>` và lớp **`SCSCL`**.
- UART **1 Mbps, 8 data bit, no parity, 1 stop bit** theo hệ đang dùng.
- SCSCL sử dụng **byte cao trước, byte thấp sau** cho dữ liệu hai byte. Constructor đặt `End = 1`; không đổi chỉ vì ESP32 dùng little endian.
- Tên macro `_L` / `_H` trong thư viện không phải căn cứ để tự đổi thứ tự byte trên đường truyền.
- Không lấy bảng thanh ghi hoặc `WritePosEx()` của STS/SMS thay cho SCSCL.
- ID broadcast là `0xFE`. Không dùng broadcast Ping khi nhiều servo cùng nối trên bus.
- `SyncWrite` không trả ACK riêng từ từng servo; phải đọc feedback để xác nhận kết quả thực tế.
- Việc lớp cơ sở có hàm `syncRead...` không chứng minh firmware SCS225 hỗ trợ SyncRead. Thiết kế mặc định đọc luân phiên từng ID.

Gói lệnh chung: `FF FF ID Length Instruction Parameters Checksum`; `Length = số byte Parameters + 2`, checksum là lấy bù một của tổng từ ID đến hết Parameters, giữ 8 bit thấp. Ví dụ Ping ID 1: `FF FF 01 02 01 FB`. Thư viện đảm nhiệm đóng gói; không cần viết lại giao thức nếu không có lý do kỹ thuật rõ ràng. [S3][S4][S5]

### 4.3. API cần dùng

| Nhu cầu | API |
|---|---|
| Gắn UART | `sc.pSerial = &servoUart` |
| Kiểm tra từng ID | `sc.Ping(id)` |
| Đặt vị trí một servo | `sc.WritePos(id, position, time, speed)` |
| Gửi vị trí nhiều servo | `sc.SyncWritePos(ids, count, positions, times, speeds)` |
| Ghi chờ thực thi | `sc.RegWritePos(...)`, sau đó `sc.RegWriteAction()` |
| Đọc một cụm feedback | `sc.FeedBack(id)` |
| Lấy dữ liệu từ buffer feedback vừa đọc | `sc.ReadPos(-1)`, `ReadSpeed(-1)`, `ReadLoad(-1)`, `ReadVoltage(-1)`, `ReadTemper(-1)`, `ReadMove(-1)`, `ReadCurrent(-1)` |
| Đọc riêng trực tiếp | Các hàm `Read...` với ID cụ thể |
| Lỗi truyền thông | `sc.getLastError()` |
| Byte trạng thái servo từ gói trả về | `sc.getState()` |
| Bật/tắt lực giữ | `sc.EnableTorque(id, 1/0)` |
| Cấu hình EPROM trong chế độ riêng | `unLockEprom()`, ghi giá trị, `LockEprom()` |

Lưu ý triển khai:

- `FeedBack(id)` đọc 15 byte, địa chỉ 56–70. Chỉ dùng buffer khi giao dịch thành công.
- Buffer của đối tượng `SCSCL` dùng chung cho lần đọc gần nhất. Sau khi đọc ID nào, sao chép ngay các giá trị vào `JointFeedback` của ID đó trước khi đọc ID khác.
- Luôn kèm `valid`, timestamp và ID với feedback. Không biến lỗi đọc hoặc dữ liệu cũ thành vị trí thực hợp lệ.
- `getLastError()` và `getState()` là hai loại thông tin khác nhau. Chỉ diễn giải trạng thái khi đã nhận được gói hợp lệ.
- `sc.Level` là cấu hình hành vi chờ ACK của thư viện; sửa nó không tự ghi `Status Return Level` trong servo.
- Chưa dùng giá trị tốc độ giao thức như độ/giây khi chưa xác minh hệ số. `raw/s` trong bộ lập quỹ đạo cũng không mặc nhiên bằng giá trị thanh ghi `Goal Velocity`.
- Không coi `Speed = 0` là lệnh dừng. Ý nghĩa các tham số speed/time cần kiểm tra trên phiên bản servo; dừng được quản lý bằng bộ điều khiển chuyển động.

### 4.4. Bảng thanh ghi liên quan

Địa chỉ dưới đây ở hệ thập phân. Phần 5/6/9–12/26–27/40/42–48/56–70 đã đối chiếu header SCSCL; các mục cấu hình bổ sung được đọc từ ảnh phần mềm trên thiết bị. [S3][U2]

| Địa chỉ | Mục | Kích thước/ý nghĩa |
|---:|---|---|
| 5 | ID | 1 byte |
| 6 | Baud Rate | Mã baud; ảnh đang là 0 tương ứng 1 Mbps |
| 8 | Status Return Level | Ảnh đang là 1 |
| 9–10 | Min Position Limit | 2 byte |
| 11–12 | Max Position Limit | 2 byte |
| 13 | Max Temperature Limit | Giới hạn nhiệt độ |
| 14/15 | Max/Min Input Voltage | Giới hạn điện áp |
| 16 | Max Torque Limit | Không tự diễn giải thành mô-men vật lý |
| 18 | Setting Byte | Bitfield; chưa giải mã cho firmware này |
| 19/20 | Protection Switch / LED Alarm Condition | Bitfield; giữ nguyên nếu chưa xác minh |
| 21/22/23 | Position P/D/I Gain | Tham số vòng điều khiển bên trong servo |
| 24 | Punch | Tham số tác động motor khi bắt đầu điều khiển |
| 26/27 | CW/CCW Dead Band | Vùng sai lệch cho phép theo từng chiều |
| 31/32 | Nhóm bảo vệ dòng | Tên đầy đủ và hệ số cần xác minh |
| 37/38/39 | Protect Torque / Overload Protection… / Overload Torque | Nhóm bảo vệ quá tải |
| 40 | Torque Enable | 1 byte |
| 42–43 | Goal Position | 2 byte |
| 44–45 | Running Time | 2 byte; ý nghĩa phụ thuộc chế độ |
| 46–47 | Goal Velocity | 2 byte |
| 48 | Lock | Khóa ghi EPROM của SCSCL; không dùng địa chỉ 55 của STS |
| 56–57 | Present Position | 2 byte |
| 58–59 | Present Velocity | 2 byte |
| 60–61 | Present PWM | Trong Debug hiển thị là Torque; không phải cảm biến mô-men |
| 62 | Present Input Voltage | Ảnh: raw 77 ↔ 7,7 V |
| 63 | Present Temperature | Ảnh: 29 ↔ 29 °C |
| 64 | Sync Write Flag | Tên theo phần mềm; chưa dùng làm xác nhận tới đích |
| 65 | Hardware Error Status | Byte trạng thái |
| 66 | Moving Status | Cờ chuyển động |
| 69–70 | Present Current | Số thô; chưa chốt hệ số mA/count cho firmware này |

### 4.5. Mạch chuyển và quyền sở hữu UART

Chỉ `ServoBus` được phép sử dụng đối tượng UART servo. Các module khác gửi yêu cầu qua giao diện/hàng đợi, không trực tiếp gọi thư viện từ nhiều task.

Mạch tự chuyển hướng và mạch cần DIR là hai cách triển khai khác nhau. Phải đọc sơ đồ/mã đang có để chọn đúng. `SCSerial::wFlushSCS()` trong bản thư viện đã đọc đang rỗng, không tự chuyển chân DIR. Nếu phần cứng cần DIR, lớp giao tiếp phải giữ phát đến hết byte cuối rồi chuyển nhận đúng lúc; không chỉ kéo DIR bao quanh một lời gọi đã chờ phản hồi bên trong. [S6]

Kiểm tra cả việc RX có nhận lại echo của gói TX hay không. Chuyển half duplex không tự đồng nghĩa với chuyển mức điện áp; đường vào ESP32 phải phù hợp logic 3,3 V. Các chân cụ thể và nguồn mạch chuyển lấy từ phần cứng thực, không điền giả định vào config mặc định.

## 5. Cấu hình servo và dữ liệu quan sát

### 5.1. Snapshot Programming trước đó

Các giá trị sau đọc từ ảnh phần mềm có servo được chọn là **ID 1**. Đây là ảnh chụp trạng thái cấu hình, không phải yêu cầu ghi toàn bộ giá trị này vào năm servo và cũng không chứng minh chúng còn nguyên sau mọi thay đổi tiếp theo. [U2]

| Mục | Giá trị trong ảnh |
|---|---:|
| Firmware Main / Secondary Version | 3 / 21 |
| Servo Main / Sub Version | 9 / 35 |
| ID | 1 |
| Baud Rate | 0 |
| Status Return Level | 1 |
| Min / Max Position Limit | 20 / 1003 |
| Max Temperature Limit | 80 |
| Max / Min Input Voltage | 90 / 40 |
| Max Torque Limit | 1000 |
| Setting Byte | 41 |
| Protection Switch | 45 |
| LED Alarm Condition | 45 |
| Position P / D / I Gain | 60 / 60 / 0 |
| Punch | 45 |
| CW / CCW Dead Band | 2 / 2 |
| Overcurrent Protecti… tại 31 | 200 |
| Overload Current tại 32 | 600 |
| Protect Torque tại 37 | 20 |
| Overload Protection… tại 38 | 200 |
| Overload Torque tại 39 | 80 |

**Điểm cần đối chiếu:** snapshot này có limit 20–1003, trong khi ảnh hiệu chuẩn mới có mốc 0 và 1023. Lưu riêng hai loại dữ liệu; không tự sửa EPROM để ép tới các mốc mới. Trước khi xuất lệnh thực, đọc giới hạn hiện hành trên từng servo và kết hợp với giới hạn ứng dụng đã xác nhận. Nếu hai bên mâu thuẫn, báo rõ thay vì âm thầm đổi cấu hình.

### 5.2. EPROM, SRAM và các mục DEFAULT

- EPROM: nơi lưu cấu hình lâu dài khi ghi đúng chế độ. Quy trình tham khảo của thư viện là unlock → ghi → lock; sau đó ngắt/cấp nguồn và đọc lại để xác nhận lưu thành công.
- SRAM: lệnh/trạng thái vận hành. Không dựa vào chúng như cấu hình còn nguyên sau mất điện.
- Các hàng `DEFAULT/d` như DTS, Vmin, Vmax, Amax, KAcc chưa được xác minh là thanh ghi thật của SCS225. Không tự gửi lệnh ghi theo địa chỉ hiển thị.
- Ô Acc trên giao diện dùng chung không chứng minh SCS225 có khả năng điều khiển gia tốc giống STS. API SCSCL hiện không có tham số ACC trong `WritePos`.

### 5.3. Định hướng tuning

Giữ bộ P=60, D=60, I=0, Punch=45, Deadband=2/2 làm **mốc ban đầu của servo đã chụp**, không gọi đó là bộ tuning hoàn chỉnh cho cả robot.

Tuning được thực hiện theo từng khớp, tại nhiều tư thế và tải phù hợp. Giảm giật bằng quỹ đạo trước; kiểm tra nguồn, ma sát, độ rơ và quá tải trước khi tăng gain. Chỉ thay một thông số mỗi lần và lưu kết quả so sánh. Tăng I chỉ sau khi kiểm tra sai lệch tĩnh dưới tải; không dùng tăng gain để bù cho motor không đủ khả năng kéo.

Mức PWM/“Torque” không phải mô-men đo được. Current raw chưa có hệ số xác nhận thì chỉ log số thô, không gắn nhãn mA/A. Giữ các bảo vệ đang hoạt động; chưa tự đổi bitfield hoặc đơn vị thời gian/dòng của chúng.

### 5.4. Thông số datasheet và giới hạn của nguồn

Datasheet SCS225 A/0 ngày 19/11/2021 ghi tại 7,4 V: tốc độ không tải 0,192 s/60°, mô-men kẹt trục 19,5 kg·cm, mô-men định mức 5 kg·cm, dòng kẹt trục 2,5 A. Các giá trị này không trực tiếp xác định tải gắp của cả tay. [S7]

Tài liệu hãng không hoàn toàn thống nhất: datasheet ghi Input Voltage 4–7,4 V; catalog 2023 ghi 6–8,4 V. Các dòng mô tả hành trình/độ phân giải cũng có chỗ khác nhau giữa 300° và 330°. Vì vậy không dùng một phép đổi góc chung hoặc chốt điện áp tối đa cho đúng thiết bị chỉ từ những số này. Ảnh phần mềm từng ghi nguồn thực 7,7 V. Cấu hình nhiệt độ trong ảnh là 80, khác mô tả bảo vệ trong datasheet cũ; ảnh không chứng minh giới hạn nhiệt cho phép của mọi bộ phận. [S7][S8][U2]

## 6. Kiến trúc firmware đề xuất

### 6.1. Nguyên tắc chung

- Servo tự thực hiện vòng điều khiển vị trí bên trong. ESP32 lập quỹ đạo, phân quyền nguồn lệnh và giám sát; chưa cần thêm PID vị trí ngoài nếu chưa có dữ liệu chứng minh cần thiết.
- Manual và auto đều đi qua cùng pipeline kiểm tra giới hạn và phát lệnh. Không có đường gamepad hoặc script gọi thẳng UART để bỏ qua kiểm tra.
- Mọi trạng thái theo joint dùng tên logic/ID rõ ràng; không dùng `id - 1` làm chỉ số vì ID 5 bị bỏ trống.
- Vị trí trong giao thức là số nguyên; bộ tích phân và nội suy nên dùng số thực để không mất các bước nhỏ, chỉ lượng tử hóa ở đầu ra UART.
- Gắn nguồn lệnh, thời điểm và trạng thái hiệu chuẩn vào dữ liệu để tránh lẫn raw, độ, mm và dữ liệu đã hết hạn.

### 6.2. Các module và trách nhiệm

| Module | Trách nhiệm |
|---|---|
| `RobotConfig` | ID, bus, chân thực tế, cấu hình robot, mốc raw, thông số hình học, trạng thái xác nhận |
| `ConfigStore` | Lưu/đọc cấu hình ứng dụng có version; kiểm tra dữ liệu và tính nhất quán; ghi khi người dùng chủ động lưu |
| `ServoBus` | Một chủ sở hữu UART; đóng giao dịch qua SCSCL, SyncWrite, polling, timeout và lỗi |
| `JointModel` | Định nghĩa khớp, raw, giới hạn, hiệu chuẩn góc tùy chọn, feedback theo ID |
| `CalibrationService` | Thu thập mốc, xác nhận giới hạn, hỗ trợ hiệu chuẩn về sau; tách khỏi vận hành thường |
| `ExistingGamepadAdapter` | Bọc code USB gamepad đã chạy; xuất trạng thái nút/trục/kết nối/timestamp |
| `ManualController` | Deadband, scale tốc độ, deadman, jog khớp, điều khiển kẹp; Cartesian jog khi đã đủ hiệu chuẩn |
| `CommandArbiter` | Chỉ cho một nguồn điều khiển chủ động; chuyển manual/auto, hủy lệnh cũ, xử lý stop |
| `TrajectoryPlanner` | Nội suy raw hoặc góc, giới hạn vận tốc/gia tốc, đồng bộ tiến độ các khớp |
| `ArmController` | Máy trạng thái, nhận mục tiêu, điều phối planner, joints, gripper và safety |
| `GripperController` | Dải 350–800, mở/đóng/giữ, timeout, kiểm tra tiếp xúc khi có dữ liệu phù hợp |
| `Kinematics` | FK/IK và TCP sau khi hoàn thành hiệu chuẩn góc; báo không khả dụng trước đó |
| `AutoExecutor` | Danh sách động tác, tư thế đã lưu, chờ tới đích, gắp/thả, pause/cancel và kết quả |
| `SafetyMonitor` | Giới hạn, dữ liệu cũ, tracking error, lỗi servo, bảo vệ nhiệt/nguồn và mất nguồn lệnh |
| `TelemetryLogger` | Báo measured/commanded, tuổi feedback, trạng thái robot, lỗi, nguồn lệnh và tải chu kỳ |
| `CommandInterface` | Giao diện lệnh PC/console để quan sát, cấu hình và điều khiển qua arbiter |

Có thể gộp các file nhỏ trong code ban đầu nhưng phải giữ ranh giới trách nhiệm. Đây là cấu trúc sản phẩm, không quy định một nhiệm vụ nào là ưu tiên đầu tiên.

### 6.3. Bố cục project

| Đường dẫn đề xuất | Nội dung |
|---|---|
| `platformio.ini` | Board đúng thực tế, Arduino framework, thư viện có phiên bản cố định |
| `include/RobotConfig.h` | Cấu trúc dữ liệu chung và cấu hình build |
| `src/main.cpp` | Khởi tạo và lịch chạy, không chứa toàn bộ thuật toán |
| `src/bus/ServoBus.*` | SCSCL và UART |
| `src/model/JointModel.*` | Trạng thái/hiệu chuẩn khớp |
| `src/config/ConfigStore.*` | Cấu hình lưu lâu dài trên ESP32 |
| `src/input/ExistingGamepadAdapter.*` | Điểm tích hợp gamepad có sẵn |
| `src/control/ManualController.*` | Điều khiển manual |
| `src/control/CommandArbiter.*` | Phân quyền nguồn lệnh |
| `src/control/ArmController.*` | Điều phối và máy trạng thái |
| `src/motion/TrajectoryPlanner.*` | Quỹ đạo |
| `src/motion/Kinematics.*` | Động học, được bật khi đủ hiệu chuẩn |
| `src/gripper/GripperController.*` | Cơ cấu gắp |
| `src/auto/AutoExecutor.*` | Chuỗi động tác |
| `src/safety/SafetyMonitor.*` | Kiểm tra và xử lý lỗi |
| `src/telemetry/TelemetryLogger.*` | Log và trạng thái |
| `src/interface/CommandInterface.*` | Giao diện PC/console |
| `test/` | Kiểm tra logic không cần motor và backend bus giả lập |

PlatformIO có hỗ trợ Arduino cho ESP32-S3. Mục board `esp32-s3-devkitc-1` trong tài liệu mặc định là N8 không PSRAM; phải tái sử dụng cấu hình board/USB đang chạy đúng với gamepad, không thay sang cấu hình mẫu rồi làm hỏng tích hợp. UART servo và USB host phải kiểm tra xung đột tài nguyên/chân theo project thực. [S9]

## 7. Manual và tích hợp gamepad hiện có

### 7.1. Giao diện adapter

Đầu ra chuẩn hóa đề xuất của `ExistingGamepadAdapter`:

- `connected`: trạng thái kết nối do driver hiện có cung cấp.
- `axes`: giá trị trục đã chuẩn hóa, quy ước dấu rõ ràng.
- `buttons`: trạng thái và sự kiện nhấn/nhả.
- `reportTimestamp`: thời điểm nhận báo cáo/input hợp lệ.
- Thông tin lỗi hoặc mất kết nối từ tầng USB khi có.

Không mặc định mọi tay cầm gửi report liên tục khi trạng thái không đổi. Cơ chế kiểm tra sống/mất kết nối phải phù hợp hành vi driver hiện có, tránh báo timeout giả chỉ vì giữ nguyên cần điều khiển.

### 7.2. Manual joint jog

Đề xuất cần analog điều khiển **vận tốc mục tiêu**, bộ điều khiển tích phân thành vị trí đặt theo thời gian. Thả cần về giữa làm vận tốc về 0 và giữ tư thế sau giảm tốc; không map tâm joystick thành raw 512.

- Trước hiệu chuẩn góc: jog theo raw/s với hướng vật lý được xác nhận từng khớp.
- Sau hiệu chuẩn góc: có thể jog theo độ/s; dùng cùng pipeline chuyển động.
- Có deadband, giới hạn tốc độ/gia tốc, chế độ chậm để căn chỉnh và deadman nếu bố trí điều khiển yêu cầu.
- Ánh xạ trục/nút, chọn khớp và điều khiển kẹp là cấu hình; chưa tự gán trong tài liệu.
- Giới hạn vị trí không đủ thì không mở jog toàn hành trình. Dùng vùng đã được chủ dự án xác nhận.
- Mất gamepad hoặc nhả deadman: yêu cầu giảm tốc về dừng/giữ theo khả năng hiện tại; không tự tắt torque làm tay rơi.
- Kết nối lại: yêu cầu input về trung tính và điều kiện cho phép mới trước khi tiếp tục; không tự phát lại vận tốc cũ.

### 7.3. Cartesian jog

Module có giao diện cho di chuyển TCP, nhưng phải trả về `NOT_CALIBRATED` khi phép đổi raw ↔ góc hoặc hệ tọa độ chưa hoàn thành. Không cho bộ IK chạy với offset/scale giả.

## 8. Auto, quỹ đạo và động học

### 8.1. Các loại động tác

| Loại | Nội dung |
|---|---|
| `MoveRaw` | Mục tiêu raw của bốn khớp với thời gian/tốc độ phù hợp |
| `MoveJoint` | Mục tiêu góc khớp; chỉ khả dụng khi có hiệu chuẩn góc |
| `MoveTCP` | Mục tiêu TCP và hướng kẹp được hỗ trợ; cần động học đã xác nhận |
| `GripperOpen` / `GripperClose` / `GripperSetRaw` | Điều khiển qua module kẹp |
| `WaitReached` | Chờ đủ điều kiện tới đích hoặc timeout |
| `WaitDuration` | Chờ không chặn xử lý bus, input và safety |
| `Pause` / `Resume` / `Cancel` | Quản lý chuỗi lệnh với điều kiện khôi phục rõ ràng |

Auto có thể phát lại các tư thế raw đã dạy và xác nhận, không cần ép chuyển sang góc ngay. Tuy nhiên không được tự coi nội suy giữa hai tư thế an toàn là toàn bộ đường đi an toàn.

### 8.2. Phân quyền nguồn điều khiển

`CommandArbiter` quản lý nguồn `MANUAL`, `AUTO` hoặc `PC`. Chỉ một nguồn được quyền phát mục tiêu chuyển động tại một thời điểm. Dừng/hủy luôn được xử lý ưu tiên.

Đổi nguồn phải xóa/hủy lệnh còn chờ của nguồn cũ và bắt đầu từ trạng thái điểm đặt hiện tại một cách liên tục. Việc đọc vị trí thực để khởi tạo hoặc điều chỉnh phải có kiểm tra tính hợp lệ; không làm robot nhảy vì lấy một gói feedback cũ làm tư thế mới. Auto không tự tiếp tục sau lỗi hoặc mất nguồn điều khiển nếu chưa có điều kiện resume rõ ràng.

### 8.3. Quỹ đạo nhiều khớp

`SyncWritePos` đồng bộ việc gửi mục tiêu, không đảm bảo các khớp tới đích cùng lúc nếu quãng đường và tốc độ khác nhau.

Bộ planner dùng chung tiến độ thời gian cho các khớp, tạo điểm đặt trung gian, giới hạn vận tốc/gia tốc và giảm giật khi bắt đầu/dừng. Có thể dùng profile hình thang hoặc profile trơn; không gán một hệ số PID ngoài để thay cho planner.

Trong chế độ stream điểm đặt, phải định nghĩa rõ cách dùng `Running Time` và `Goal Velocity`: không vừa tạo profile trên ESP32 vừa vô tình yêu cầu servo khởi động lại một profile dài cho mỗi gói. Tham số tốc độ giao thức cần được kiểm tra trên thiết bị, và phải đủ để bám quỹ đạo mà không loại bỏ giới hạn chuyển động của ứng dụng.

Điều kiện tới đích nên gồm sai lệch vị trí nằm trong dung sai suốt một khoảng ổn định và feedback còn mới; có timeout. Không chỉ dựa vào việc đã gửi gói hoặc cờ `Moving = 0`.

### 8.4. Phạm vi động học

Cấu trúc đã xác nhận là đế yaw và ba khớp pitch song song. Mô hình có thể hỗ trợ vị trí TCP và một thành phần hướng kẹp phù hợp cơ cấu; không hứa điều khiển độc lập toàn bộ pose 6D.

Phần FK/IK phải chứa:

- H=73,45 mm, L1=120 mm, L2=120 mm, khoảng cổ tay–TCP=95 mm.
- Hệ tọa độ và chiều dương được chốt.
- Phép đổi từng raw ↔ góc khớp tương đối, bao gồm offset lắp ráp.
- Kiểm tra mục tiêu ngoài vùng với tới, nghiệm vượt giới hạn và gần kỳ dị.
- Quy tắc chọn nghiệm liên tục theo tư thế hiện tại, tránh đổi nhánh đột ngột.
- Kiểm tra đường đi và va chạm, không chỉ kiểm tra điểm cuối.

Hiện chưa đủ hiệu chuẩn góc để kích hoạt các chức năng đó trên robot thực. Việc biết kích thước hình học chưa thay thế hiệu chuẩn servo.

## 9. Trạng thái, lịch chạy và giám sát

### 9.1. Máy trạng thái đề xuất

| Trạng thái | Hành vi |
|---|---|
| `INIT` | Khởi tạo, kiểm tra đúng năm ID và đọc feedback/config cần thiết |
| `READY` | Đủ điều kiện chờ lệnh, đã biết tư thế hiện tại |
| `MANUAL` | Nhận jog qua nguồn được cấp quyền |
| `AUTO` | Thực thi chuỗi lệnh |
| `STOPPING` | Giảm tốc để dừng khi còn khả năng điều khiển |
| `HOLD` | Giữ điểm đặt sau dừng, tiếp tục giám sát |
| `FAULT` | Chặn lệnh mới, lưu lý do và xử lý theo loại lỗi |
| `DISABLED` | Torque được chủ động tắt; không đồng nghĩa HOLD |
| `CALIBRATION` | Chế độ hiệu chuẩn có phạm vi riêng, không trộn với auto |

Sau boot: kiểm tra ID, đọc vị trí hợp lệ, khởi tạo mục tiêu phù hợp tư thế hiện tại, kiểm tra lỗi/giới hạn rồi mới cho phép vận hành. Không tự chạy về tâm đế 505, kẹp 350 hay raw 512. Việc phần mềm chưa gửi lệnh không bảo đảm bản thân servo không bật torque lúc cấp nguồn; hành vi cấp nguồn của servo phải được kiểm tra riêng.

Không áp dụng một hành động cho mọi lỗi: mất bus không thể bảo đảm gửi được lệnh giữ; quá nhiệt/điện áp lỗi có thể cần xử lý khác với nhả joystick. Phải phân biệt dừng có điều khiển và mất lực giữ. Tay chịu trọng lực cần được đỡ khi chủ động tắt torque hoặc thao tác hiệu chuẩn liên quan.

### 9.2. Lịch chạy khởi điểm đề xuất

| Tác vụ | Nhịp tham khảo |
|---|---:|
| Cập nhật mục tiêu và gửi đồng bộ | 50 Hz / mỗi 20 ms |
| Poll feedback một servo luân phiên qua cả 5 ID | Một ID mỗi 20 ms → mỗi servo khoảng 10 Hz |
| Telemetry về PC | 5–10 Hz |
| Nhận input và kiểm tra cờ lỗi | Liên tục theo vòng lặp/task |

Đây là nhịp khởi điểm để đo, không phải tốc độ tối đa của SCS225 hay cam kết deadline. Khi cần phản ứng kẹp nhanh hơn có thể tăng ưu tiên polling kẹp và tính lại ngân sách thời gian cho cả bus.

Thư viện hiện có các hàm đọc chờ tới timeout. Cần đo cả trường hợp mất servo, đặt timeout/retry có giới hạn và báo deadline miss. Không dùng vòng retry vô hạn; không để log hoặc các lệnh đọc chặn làm gián đoạn xử lý gamepad hiện có. Nếu tách task, dùng hàng đợi và duy nhất một task sở hữu UART.

### 9.3. Dữ liệu cần log

- Timestamp, mode, trạng thái và nguồn đang giữ quyền điều khiển.
- ID, raw mục tiêu, raw đo được, tracking error và tuổi feedback.
- Tốc độ, PWM/load, điện áp, nhiệt độ và current raw.
- Lỗi giao tiếp, byte trạng thái servo, số lần timeout, retry và deadline miss.
- Trạng thái gamepad, deadman, nguồn input và sự kiện đổi mode.
- Trạng thái kẹp và lý do kết thúc thao tác: tới vị trí, tiếp xúc đã được xác nhận, timeout hoặc lỗi.

## 10. Dữ liệu cấu hình máy đọc được

Khối YAML sau là seed specification, không phải file cấu hình đủ điều kiện cho robot tự chạy. Những `null` và `false` có chủ đích; Agent phải giữ trạng thái chưa xác định thay vì thay bằng 0.

```yaml
schema_version: 1
robot:
  arm_dof: 4
  gripper_dof: 1
  controller: ESP32-S3
  build_system: PlatformIO
  framework: Arduino

hardware:
  servo_model: SCS225
  ids: [1, 2, 3, 4, 6]
  joint_ids: {base: 1, shoulder: 2, elbow: 3, wrist: 4, gripper: 6}
  existing_usb_gamepad_reader: true
  reuse_existing_gamepad_implementation: true
  board_variant: null
  uart: {baud: 1000000, format: 8N1, tx_gpio: null, rx_gpio: null}
  converter: {installed: true, direction_control: null, dir_gpio: null}

geometry:
  length_unit: mm
  shoulder_height: 73.45
  upper_arm_length: 120.0
  forearm_length: 120.0
  wrist_to_tcp_distance: 95.0
  shoulder_horizontal_offset_from_base_axis: 0.0
  shoulder_elbow_wrist_axes_parallel: true
  wrist_motion: pitch
  wrist_to_tcp_vector_in_wrist_frame: null
  coordinate_convention_confirmed: false

calibration:
  angle_conversion_ready: false
  base:
    center_raw: 505
    positive_rz_end_raw: 0
    negative_rz_end_raw: 1023
    safe_operating_raw_min: null
    safe_operating_raw_max: null
  shoulder:
    image_markers:
      diagonal_upper_left_raw: 555
      horizontal_right_raw: 1023
    safe_operating_raw_min: null
    safe_operating_raw_max: null
  elbow:
    image_markers:
      diagonal_upper_left_raw: 596
      horizontal_right_raw: 1023
      downward_raw: 220
    safe_operating_raw_min: null
    safe_operating_raw_max: null
  wrist:
    image_markers:
      upward_raw: 476
      horizontal_right_raw: 745
      downward_raw: 1023
    safe_operating_raw_min: null
    safe_operating_raw_max: null

gripper:
  id: 6
  closed_raw: 350
  closed_gap_mm: 6.0
  intermediate_raw: 440
  intermediate_gap_mm: null
  open_raw: 800
  open_gap_mm: 48.0
  normal_raw_range: [350, 800]
  increasing_raw_opens: true
  maintenance_disassembly_raw: 1023
  maintenance_allowed_in_normal_operation: false
  raw_to_gap_linear_confirmed: false
  calibrated_contact_detection: false

control:
  modes: [MANUAL, AUTO]
  single_uart_owner: true
  command_rate_hz_proposed: 50
  feedback_poll_hz_total_proposed: 50
  auto_home_on_boot: false
  normal_operation_writes_eprom: false
  raw_velocity_limits: null
  raw_acceleration_limits: null
  native_servo_speed_policy: null
  feedback_timeout_policy: null
  joint_limits_confirmed: false
  self_collision_rules_confirmed: false
  cartesian_control_enabled: false

payload:
  max_object_mass_g: null
  tool_and_accessory_mass_g: null
```

## 11. Những thông tin còn cần bổ sung

| Dữ liệu | Ảnh hưởng |
|---|---|
| Chân UART, kiểu converter, mức logic, DIR nếu có | Giao tiếp ESP32 thực tế |
| Board/chân USB và API gamepad hiện có | Adapter tích hợp, tránh xung đột tài nguyên |
| Giới hạn raw hiện hành trong từng servo và giới hạn cơ khí đã thử | Manual/auto trong miền vận hành được xác nhận |
| Góc tương đối, chiều dương, zero và scale của từng khớp | MoveJoint, FK/IK, Cartesian jog |
| Vector TCP và quy ước hệ tọa độ | Độ chính xác vị trí đầu kẹp |
| Tốc độ/gia tốc cho phép theo tải | Quỹ đạo, thời gian hoàn thành |
| Tải vật, trọng lượng phụ kiện, vùng va chạm và đường dây | Giới hạn vận hành của cả hệ |
| Đơn vị dòng, bảo vệ dòng/thời gian theo firmware thực | Hiển thị dòng và phát hiện tiếp xúc dựa trên dòng |
| Hành vi torque khi cấp nguồn/mất bus và ngưỡng xử lý lỗi | Khởi động và phục hồi có kiểm soát |

Các mục chưa biết không cản việc dựng module, backend giả lập và giao diện lệnh. Chúng phải chặn đúng các chức năng chuyển động phụ thuộc vào chúng; không bật Cartesian hoặc chạy ngoài vùng đã kiểm tra chỉ để vượt qua một bài demo.

## 12. Tiêu chí kiểm tra và bàn giao

### 12.1. Kiểm tra logic không cần motor

- Ánh xạ chính xác năm ID, không tạo servo ID 5.
- Lệnh out-of-range bị từ chối hoặc xử lý theo chính sách được định nghĩa; không tràn số và không wrap vị trí.
- Mọi lệnh bình thường của kẹp nằm trong 350–800; 1023 không đi qua đường vận hành thường.
- Hàm cần độ/mm trả lỗi rõ nếu chưa hiệu chuẩn; `null` không bị chuyển thành 0.
- Mất input, đổi manual/auto, cancel và timeout không làm phát lại lệnh cũ.
- Planner tôn trọng giới hạn vận tốc/gia tốc theo đơn vị đã chọn và giữ tính liên tục khi dừng.
- Feedback quá hạn hoặc lỗi không được dùng để xác nhận tới đích.
- Không ghi EPROM trong loop, boot thông thường hoặc khi đổi mode.

### 12.2. Kiểm tra tích hợp thực tế

- Build với cấu hình PlatformIO/USB đã chạy được trên board thực.
- Ping và đọc lại đúng cả năm ID; quan sát lỗi và thời gian giao dịch.
- Kiểm tra từng khớp trong khoảng nhỏ đã xác nhận, chiều chuyển động đúng với cấu hình.
- Boot/reset không tạo chuyển động về tư thế mặc định do ứng dụng tự phát lệnh.
- Kiểm tra mất một servo và mất gamepad; phần mềm phản hồi hữu hạn, giữ log nguyên nhân và không tự resume.
- Kiểm tra chuyển mode không gây bước nhảy mục tiêu hoặc hai nguồn cùng ghi bus.
- Đo chuyển động nhiều khớp, theo dõi sai số và nhiệt dưới tải dự kiến.
- Xác minh đường đi auto tại tốc độ thấp và vùng làm việc đã kiểm tra trước khi sử dụng tải lớn hơn.

Kết quả bàn giao phải nêu rõ phần nào mới kiểm tra bằng giả lập/build và phần nào đã chạy trên robot. Không dùng “biên dịch thành công” thay cho xác nhận cơ khí hoặc hiệu chuẩn đúng.

## 13. Nguồn và khả năng truy xuất

### 13.1. Dữ liệu riêng của robot

| Mã | Nguồn | Nội dung đã dùng |
|---|---|---|
| U1 | Mô tả trực tiếp của chủ dự án trong hội thoại ngày 25/09/2026 | 5 SCS225, ID 1/2/3/4/6; H/L1/L2/TCP; trục song song, vai thẳng trục đế; kẹp 800/48 mm và 350/6 mm; gamepad USB đã chạy |
| U2 | `image(3).png`, `image(4).png`, `image(5).png` | Debug và bảng Programming của Feetech FT SCServo Debug V1.9.8.2; snapshot cấu hình và feedback |
| U3 | `image(6).png`, `image(7).png` | Danh sách năm servo và hình cấu trúc cơ khí |
| U4 | `Screenshot 2026-09-25 101254.png` | Các mốc raw, tâm đế 505, chiều rZ, mốc kẹp và tư thế tháo càng |

Nội dung cần thiết từ các ảnh đã được chép thành bảng trong tài liệu này để bản Markdown có thể dùng độc lập. Các tia trên U4 là mốc minh họa; không lấy góc của pixel ảnh làm số đo chính xác.

### 13.2. Tài liệu hãng, mã nguồn và công cụ

| Mã | Nguồn | Phạm vi sử dụng và lưu ý |
|---|---|---|
| S1 | [FTServo_Arduino — Gitee][S1] | Repo chính thức đã clone và đọc source; commit ghi tại mục 4.1 |
| S2 | [FTServo_Arduino — GitHub][S2] | Bản repo chính thức khác để tham khảo |
| S3 | [SCSCL.h][S3] và [SCSCL.cpp][S3b] | API SCSCL, địa chỉ thanh ghi, endian, feedback; đã đọc mã bản clone |
| S4 | [SCS.cpp][S4] và [INST.h][S4b] | Đóng gói giao thức, ACK, lỗi truyền thông, SyncWrite; đã đọc mã bản clone |
| S5 | [Giao thức phiên bản cảm biến biến trở, Feetech 2024][S5] | TTL một dây, 8N1, thứ tự byte, checksum và lệnh; nội dung liên quan đọc qua bản lập chỉ mục tìm kiếm |
| S6 | [SCSerial.cpp][S6] | HardwareSerial, timeout, flush; đã đọc mã bản clone |
| S7 | [Datasheet SCS225 A/0, 19/11/2021][S7] | Thông số điện/cơ và điều khiển; các bảng liên quan được đọc qua bản lập chỉ mục; tải PDF trực tiếp từng thất bại |
| S8 | [Catalog Feetech 2023][S8] | Đối chiếu SCS225 và chỗ khác nhau về dải nguồn/hành trình |
| S9 | [PlatformIO ESP32-S3-DevKitC-1][S9] | Arduino framework, board mặc định N8 không PSRAM và khả năng override cấu hình |
| S10 | [Hướng dẫn nhập môn Feetech 2022][S10] | Baud, ID, ghi cấu hình và khác biệt các dòng; tài liệu dùng chung có cả bảng cho dòng khác, không áp toàn bộ vào SCS225 |
| S11 | [Tài liệu Feetech thứ nhất do người dùng gửi][S11] | Đường dẫn đã thử; trả 502 trong phiên truy cập 23/09/2026, chưa đọc được nội dung |
| S12 | [Tài liệu Feetech thứ hai do người dùng gửi][S12] | Đường dẫn đã thử; trả 502 trong phiên truy cập 23/09/2026, chưa đọc được nội dung |

Các thông số riêng của thiết bị do người dùng cung cấp được giữ nguyên; chỗ khác với datasheet cũ được ghi rõ. Không tuyên bố đã tải/đọc đầy đủ hai trang S11/S12 hoặc toàn bộ PDF khi chỉ truy xuất được các phần đã lập chỉ mục.

[S1]: https://gitee.com/ftservo/FTServo_Arduino
[S2]: https://github.com/ftservo/FTServo_Arduino
[S3]: https://gitee.com/ftservo/FTServo_Arduino/blob/main/src/SCSCL.h
[S3b]: https://gitee.com/ftservo/FTServo_Arduino/blob/main/src/SCSCL.cpp
[S4]: https://gitee.com/ftservo/FTServo_Arduino/blob/main/src/SCS.cpp
[S4b]: https://gitee.com/ftservo/FTServo_Arduino/blob/main/src/INST.h
[S5]: https://www.feetech.cn/Data/feetechrc/upload/file/20240702/%E8%88%B5%E6%9C%BA%E5%8D%8F%E8%AE%AE%E6%89%8B%E5%86%8C-%E7%94%B5%E4%BD%8D%E5%99%A8%E7%89%88%E6%9C%AC.pdf
[S6]: https://gitee.com/ftservo/FTServo_Arduino/blob/main/src/SCSerial.cpp
[S7]: https://www.feetech.cn/Data/feetechrc/upload/file/20211126/6377353179891949627084800.pdf
[S8]: https://www.feetech.cn/Data/feetechrc/upload/file/20230218/%E4%BA%A7%E5%93%81%E6%89%8B%E5%86%8C20230217.pdf
[S9]: https://docs.platformio.org/en/latest/boards/espressif32/esp32-s3-devkitc-1.html
[S10]: https://www.feetech.cn/Data/feetechrc/upload/file/20220618/%E5%85%88%E7%9C%8B%E8%BF%99%E9%87%8C-%E5%85%A5%E6%89%8B%E6%95%99%E7%A8%8B2-1.pdf
[S11]: http://doc.feetech.cn/#/f?q=2506a01d4bf3
[S12]: http://doc.feetech.cn/#/f?q=2506ba160b93

---

## 14. Cập nhật triển khai thực tế: Động học (FK / IK), Pick & Place 6 bước và Telemetry (`RESULT/`)

Phần bổ sung này ghi nhận các module và thông số đã triển khai thực tế trong `include/` và `src/` (mọi nội dung thiết kế nền từ mục `1` đến `13` ở trên được giữ nguyên để đối chiếu).

### 14.1. Bố cục file & cấu hình phần cứng đang chạy (`platformio.ini`, `include/RobotConfig.h`)

| Thành phần | Giá trị / Vai trò thực tế |
|---|---|
| Board PlatformIO (`platformio.ini`) | `esp32-s3-devkitc-1`, `16 MB` Flash QIO + `8 MB` PSRAM OPI (`BOARD_HAS_PSRAM`), `FTServo 2.0.0`, monitor filter `send_on_enter, auto_report` |
| UART1 half-duplex | `uartTx = GPIO13`, `uartRx = GPIO14` (`gpio_pullup_en`), `1 Mbps` 8N1, không chân `DIR`; `FlushedSCSCL` + `ServoBus::transact()` lọc echo chuẩn và `ClippedHeader` |
| File động học | `include/Kinematics.h`, `src/Kinematics.cpp` (FK, IK, sinh quỹ đạo Pick & Place 6 bước) |
| Bộ điều khiển & Serial | `include/ArmControl.h`, `src/ArmControl.cpp`, `src/main.cpp` (USB Host Core 0/1) |
| Xuất báo cáo tự động | `monitor/filter_auto_report.py` → xuất file `.txt` (UTF-8-SIG mở trực tiếp trên Notepad) vào `RESULT/` |
| Bộ kiểm thử host | `test/host/control_test.cpp` (link cùng `src/Kinematics.cpp`) |

### 14.2. Hệ tọa độ, hiệu chuẩn raw ↔ góc và thông số kẹp hiện hành

- **Hệ tọa độ (`Kinematics.h` / `Kinematics.cpp`):** gốc tại giao điểm trục đứng đế với mặt đáy (`Z = 0`), tâm vai tại `(0, 0, H = 73.45 mm)`; `X+` hướng trước, `Y+` hướng trái, `Z+` hướng lên; `Pitch = alpha2 + theta3 + theta4` (âm là chúc xuống, dương là ngửa lên).

| Khớp | ID | `ZERO_RAW` (tại 0°) | `SCALE` (raw / 90°) | Dải config `v6` | Dải EEPROM đã ghi nhận qua `scan` |
|---|---:|---:|---:|---|---|
| Đế (`base` / J1) | 1 | `503.0` | `264.0 / 90` | `0..1023` | `20..1003` (`-170.5° .. +164.7°`) |
| Vai (`shoulder` / J2) | 2 | `1006.0` | `281.0 / 90` | `555..1023` | `570..1003` |
| Khuỷu (`elbow` / J3) | 3 | `599.0` | `272.0 / 90` | `220..1023` | `200..1003` |
| Cổ tay (`wrist` / J4) | 4 | `755.0` | `276.5 / 90` | `476..1023` | `476..1023` (lưu ý `state=0x28` khi gồng tải lâu) |
| Kẹp (`gripper` / G) | 6 | — | — | `350..800` (`1023` dịch vụ nút B) | `350..1023` |

- **Thông số kẹp & Auto cập nhật (`RobotConfig.h`, `StoredConfig v6`):** `gripperClosed = 350`, `gripperOpen = 800`, `gripperContactLoad = 250`, `gripperContactSamples = 2`, `gripperClosingSpeed = 120 raw/s`, `gripperSqueezeExtra = 20 raw`, `feedbackMaxAge = 450 ms`, `autoSpeedFactor = 0.65f`, `autoReachTolerance = 14.0f`, `homeX = 190.0`, `homeY = 0.0`, `homeZ = 120.0`, `homePitch = -45.0`.

### 14.3. Thuật toán FK / IK và không gian làm việc thực tế

1. **Động học thuận (`forwardKinematics`, `forwardKinematicsCyl`):** tính tọa độ Đề-các `(X, Y, Z, Pitch)` và hệ trụ `(Theta1, R, Z, Pitch)` từ `raw[0..3]`.
2. **Động học nghịch (`solveIKCore`, `solveIKAdaptive`):**
   - Tọa độ tâm cổ tay: $r_w = r_{\text{tcp}} - L_3 \cos(\text{Pitch})$, $z_w = (z_{\text{tcp}} - H) - L_3 \sin(\text{Pitch})$.
   - Kiểm tra `r_w >= 5.0 mm`, `30.0 <= d <= 238.5 mm`, dùng nghiệm khuỷu $\theta_3 = -\arccos(\dots)$ và lọc theo giao giới hạn `EEPROM ∩ config`.
   - `solveIKAdaptive()` thử đúng `Pitch` yêu cầu trước, nếu trượt biên thử chúc xuống tối đa `-35°` (bước `1.5°`), rồi mới thử ngửa lên tối đa `+20°`.
3. **Đặc tính không gian làm việc thực tế:** không phải khối cầu đặc; vùng khả dụng thực tế (`R ≈ 10..333.5 mm`, `Z ≈ -135..405 mm`, đỉnh `stand = 408.45 mm`) có **lõi chết quanh tâm vai** do giới hạn khuỷu `ID3 <= 1003` ($d_w \ge 94.08\text{ mm}$) + `r_w < 5`, bị cắt bởi mặt bàn `Z = 0` và tồn tại **khe chết `~24.9°` phía sau lưng** (`-X`) do `ID 1` không quay xuyên vòng `1023 ↔ 0`. Hiện `solveIK` chưa hỗ trợ nhánh lật ngược qua đỉnh vai (`r_tcp < 0`) và chưa có bản đồ tránh vật cản 3D.

### 14.4. Bài toán Pick & Place 6 bước (`generatePickAndPlacePath` & `PPState`)

- **Quỹ đạo khớp bậc 5:** $\text{blend}(u) = 10u^3 - 15u^4 + 6u^5$ (`autoSeconds >= 0.85 s`), yêu cầu ổn định `250 ms` trong `autoReachTolerance` (`14.0 raw`) tại mỗi điểm dừng và `200 ms` pause sau kẹp.
- **6 bước tuần tự:** `Hover Pick` (mở kẹp) → `Pick` (đóng kẹp cảm nhận tải) → `Lift` (nhấc thẳng) → `Hover Place` (bay sang điểm thả) → `Place` (hạ thả, mở kẹp) → `Retract` (rút lên).
- **Cơ chế tối ưu & chống rủi ro phụ:**
  - **Tách `pitch1` / `pitch2`:** Steps `0–2` (Hover Pick/Pick/Lift) dùng góc gắp `actualPitch1`; Steps `3–5` (Hover Place/Place/Retract) mới xoay chuyển sang góc thả `actualPitch2`.
  - **`solveClearanceWaypoint()`:** thay cho trần cứng `175 mm`, ưu tiên giữ đúng `Pitch` và hạ dần độ cao nhấc từng `4 mm` nếu chạm biên (giữ `Hover Pick` ở `z1 + 40`, còn `Hover Place` và `Retract` không tụt xuống dưới `z2`).
  - **`isSegmentClearFK()`:** kiểm tra 3 điểm trung gian (`u = 0.25, 0.50, 0.75`) trên cả 5 đoạn nối; nâng chiều cao hành trình lên `+75 mm` nếu đoạn `Lift -> Hover Place` võng `> 15 mm`, và chặn quỹ đạo nếu võng dưới `min(z1, z2) - 8 mm`.
  - **Giữ vật cứng & chống kẹt mềm (`PPState::Gripping`):** `PP 3/6..5/6` (`holdingObjectInPP`) bỏ qua kiểm tra sai số kẹp `ID6`; khi đóng kẹp giữ `softLeadFloor = feedback[4].position - 55` để tránh lỗi `persistent following error` với vật mềm (`abs(load) < 250`), chốt giữ tại `measured - 20` (`[PICK & PLACE GRIP CLAMP]`) và in `[PICK WARN]` nếu gắp thấp `< 35 mm` với pitch nông `< 50°` hoặc pitch bị chỉnh `> 8°`.

### 14.5. Bộ lệnh Serial, NVS & Telemetry `10 Hz`

- **Lệnh tọa độ & dạy điểm:** `fk`, `save 1`..`save 20` (NVS `"waypoints"`, `SavedPointStore v1`), `points`, `home`, `stand` (`anglesToRaw(0, 90, 0, 0)`), `ik X Y Z [P]` (alias `tcp`), `pick X1 Y1 Z1 X2 Y2 Z2 [P1 [P2]]`, `pick A to B`, `torque on|off`, `grip open|close|<raw>`.
- **Telemetry & chẩn đoán lỗi:** `Auto` in bảng đôi mỗi `100 ms` (`X, Y, Z, Pitch` song song `Raw, ErrMax, AgeMax, Vmin, Load, Fail, St`); `Auto` retry đọc feedback `1` lần khi quá hạn mà `valid && state == 0`; `jointFault()` in snapshot cả 5 servo. Gamepad không ở trung tính sẽ hủy `Auto` (`manual override`).

### 14.6. Lệnh kiểm thử cập nhật & cấu hình YAML bổ sung

```powershell
g++ -std=c++17 -Itest/host -Iinclude test/host/control_test.cpp src/Kinematics.cpp -o .pio/control_test.exe
.\.pio\control_test.exe
pio run
```

```yaml
# Phần bổ sung thực tế áp dụng trên firmware hiện hành (giữ nguyên YAML mục 10 để đối chiếu thiết kế gốc)
implemented_update:
  uart_gpio: {tx: 13, rx: 14, baud: 1000000}
  nvs_config_version: 6
  nvs_waypoints_key: waypoints
  nvs_waypoints_max: 20
  gripper_normal_range: [350, 800]
  gripper_contact_load: 250
  gripper_squeeze_extra: 20
  gripper_soft_lead_cap: 55
  auto_speed_factor: 0.65
  auto_reach_tolerance_raw: 14.0
  feedback_max_age_ms: 450
  telemetry_period_ms: 100
  ik_enabled: true
  pick_and_place_steps: 6
  auto_report_dir: RESULT
```

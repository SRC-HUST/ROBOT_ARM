---
name: src-audit-debug
description: >-
  Kiểm tra toàn bộ mã nguồn trong src/ (cùng include/ và test/ liên quan) để
  tóm tắt nội dung chính, truy vết các đoạn code tiềm ẩn nguy cơ gây ra lỗi
  khi người dùng báo sự cố, và đề xuất hướng khắc phục cũng như cải tiến cho
  dự án ESP32-S3 + SCS225 Robot Arm. Sử dụng khi người dùng hỏi nội dung code
  trong src/, báo thông báo lỗi / hành vi bất thường, hoặc yêu cầu rà soát và
  đề xuất cải tiến firmware.
---

# SRC Audit & Debug Skill (ESP32-S3 + SCS225 Robot Arm)

Skill chuẩn hóa quy trình đọc hiểu, khoanh vùng lỗi và đề xuất cải tiến cho mã nguồn firmware trong `src/` (đối chiếu với `include/` và `test/host/`).

## Nguyên tắc bắt buộc

1. **Luôn đọc code thực tế trước khi kết luận:** Liệt kê toàn bộ file hiện có trong `src/` và `include/` tại thời điểm kiểm tra; không dựa vào trí nhớ hoặc tài liệu cũ (ví dụ `FIRMWARE.md` hay `SCS225_Robot_Arm_Programming_Guide.md` có thể chưa phản ánh bản sửa mới nhất trong `src/`).
2. **Chỉ nêu file, dòng, hàm và hành vi đã đọc trực tiếp:** Mọi kết luận phải gắn kèm đường dẫn file và phạm vi dòng cụ thể.
3. **Không tự ý sửa code khi chưa được yêu cầu:** Khi người dùng báo lỗi để hỏi nguyên nhân/hướng xử lý, chỉ phân tích và đề xuất phương án (trừ khi người dùng yêu cầu sửa trực tiếp). Khi phân tích sự cố, **bắt buộc đi đủ cả Quy trình 2 và Quy trình 3 (đủ 3 mức: Khắc phục ngay / Sửa lỗi triệt để kèm rủi ro hồi quy / Cải tiến bền vững)**, không bỏ sót phần đề xuất cải tiến. Nếu sửa code, giữ nguyên các cơ chế an toàn (giới hạn EEPROM ∩ config, không auto-home về 512 khi boot, không tự ghi EEPROM trong loop, không tự cắt torque khi mất kết nối).

---

## Quy trình 1: Kiểm tra và tóm tắt nội dung chính trong `src/`

Thực hiện khi người dùng muốn nắm cấu trúc hoặc nội dung các file trong `src/`:

1. **Quét danh sách file:** Liệt kê đầy đủ mọi file trong `src/` và các header đi kèm trong `include/`.
2. **Đọc có trọng tâm từng file:** Xác định trách nhiệm module, cấu trúc dữ liệu/trạng thái chính, hàm công khai (`public` API), vòng lặp thời gian thực / task FreeRTOS, và điểm kết nối với phần cứng (GPIO, UART, USB Host).
3. **Tổng hợp báo cáo theo 3 lớp:**
   - **Bản đồ module (`src/` & `include/`):** Mỗi file làm nhiệm vụ gì, gồm các khối chức năng/hàm chính nào (kèm liên kết dòng).
   - **Luồng dữ liệu liên file:** Chuỗi đi của tín hiệu từ Input (USB Gamepad / Serial Console) $\rightarrow$ Bộ phân quyền & Quỹ đạo (`ArmControl`) $\rightarrow$ Động học (`Kinematics`) $\rightarrow$ Bus Servo (`ServoBus`).
   - **Điểm cần lưu ý / lệch đồng bộ:** Ghi nhận nếu có khác biệt giữa mã nguồn `src/` với `include/RobotConfig.h`, `test/`, hoặc tài liệu `*.md`.

---

## Quy trình 2: Truy vết nguyên nhân & đoạn code tiềm ẩn nguy cơ khi báo lỗi

Thực hiện khi người dùng cung cấp log lỗi Serial, mã lỗi hoặc mô tả hiện tượng bất thường trên robot/tay cầm:

1. **Tìm chính xác điểm phát sinh triệu chứng:**
   - Tìm chuỗi log / thông báo lỗi trong `src/` bằng tìm kiếm văn bản (`rg` / `Select-String`).
   - Kiểm tra **toàn bộ điều kiện rẽ nhánh** dẫn tới thông báo đó — đặc biệt cảnh giác những chỗ **nhiều điều kiện khác nhau dùng chung một chuỗi thông báo** (ví dụ lệnh `arm` trong `ArmControl.cpp`).
2. **Truy ngược luồng trạng thái (State & Data Flow):**
   - Lần ngược mọi biến trạng thái (`armed`, `faulted`, `source`, `velocity`, `torqueDisabled`, `neutralRequired`, `fresh(i)`, `gripSenseActive`, `ppState`...) hoặc task/callback có thể thay đổi các biến đó trước khi lỗi xảy ra.
   - Đối chiếu với [danh sách điểm rủi ro đặc thù của dự án](./references/project-risk-checklist.md) để không bỏ sót lỗi ẩn (race condition FreeRTOS, timeout UART half-duplex, trôi cần analog, sai lệch EEPROM vs config, hoặc giới hạn IK/FK).
3. **Phân loại mức độ khả năng & cách kiểm chứng nhanh:**
   - **Phân tách lỗi phần cứng/cơ khí với lỗi phần mềm bằng dữ liệu định lượng:** kiểm tra lại bài toán hình học IK (`r_w`, `z_w`, `d`, `Z_tcp`), thời gian phản ứng (`age` ~400–500 ms kèm tay rơi tự do thường là sụt áp/BMS/lỏng dây bus dưới tải hơn là lỗi thuật toán), và phân biệt lỗi 1 servo (`ID1` xoay góc ~90°) với lỗi cả bus.
   - Xếp các đoạn code nghi ngờ từ khả năng cao nhất đến thấp nhất, giải thích rõ **vì sao đoạn code đó gây ra đúng triệu chứng được báo**.
   - Chỉ ra câu lệnh Serial có sẵn (như `status`, `fk`, `scan`, `bus`, `torque`) hoặc phép thử phần cứng tách biến (giảm tầm với `R`, tăng `Z`, giữ góc `J1=503`) giúp người dùng xác nhận chính xác thủ phạm trong vài giây.

---

## Quy trình 3: Đề xuất hướng khắc phục và cải tiến

Với mỗi lỗi hoặc điểm yếu tìm thấy trong Quy trình 2, trình bày giải pháp theo 3 mức rõ ràng:

1. **Khắc phục ngay (Operational Workaround):** Thao tác đúng quy trình trên Serial Monitor / tay cầm / phần cứng để thoát trạng thái lỗi hoặc tránh va chạm cơ khí.
2. **Sửa lỗi triệt để trong code (Targeted Fix):**
   - Nêu rõ file, hàm, dòng cần sửa và logic thay thế cụ thể.
   - Đánh giá rủi ro hồi quy / tác dụng phụ (ví dụ: bỏ kiểm tra nào có thể gây va chạm cơ khí hoặc giật servo hay không).
3. **Cải tiến bền vững (Hardening & Observability):**
   - Tách thông báo lỗi tường minh theo từng nguyên nhân thay vì gộp chung.
   - Bổ sung telemetry chẩn đoán, đồng bộ lại tài liệu nếu sai lệch với code, và bổ sung test case vào `test/host/control_test.cpp`.

---

## Quy trình 4: Tự cập nhật Skill sau mỗi lần sửa lỗi hoặc tìm ra nguyên nhân mới

Mỗi lần hoàn tất **sửa lỗi code** trong `src/` / `include/` hoặc **xác minh được một kiểu lỗi mới** trên phần cứng thực tế, bắt buộc thực hiện bước tự học để skill ngày càng chính xác hơn:

1. **Cập nhật [project-risk-checklist.md](./references/project-risk-checklist.md):**
   - Ghi lại cặp **Triệu chứng / Log thực tế → Nguyên nhân gốc đã chứng minh → Dấu hiệu phân biệt nhanh → Hướng xử lý chuẩn**.
   - Cập nhật lại số dòng, tên hằng số, cơ chế mới vừa sửa (để không chẩn đoán nhầm theo logic cũ đã vá).
2. **Tinh chỉnh quy tắc trong `SKILL.md` (nếu cần):**
   - Nếu phát hiện lệnh build/test thay đổi, biến trạng thái mới hoặc mẹo khoanh vùng hiệu quả hơn, cập nhật ngay vào quy trình tương ứng của `SKILL.md`.
3. **Gắn regression test:** Mọi lỗi logic đã sửa trong `ArmControl` / `Kinematics` phải có test case tương ứng trong `test/host/control_test.cpp`.

---

## Kiểm chứng sau khi áp dụng sửa đổi

Khi người dùng đồng ý triển khai sửa code trong `src/` hoặc `include/`, bắt buộc chạy lại kiểm tra (và thực hiện Quy trình 4) trước khi kết luận:

1. **Chạy bộ host unit test (bus giả lập, link cùng `src/Kinematics.cpp`):**
   ```powershell
   g++ -std=c++17 -Itest/host -Iinclude test/host/control_test.cpp src/Kinematics.cpp -o .pio/control_test.exe
   .\.pio\control_test.exe
   ```
2. **Kiểm tra biên dịch firmware ESP32-S3 (PlatformIO):**
   ```powershell
   pio run
   # Hoặc nếu pio chưa nằm trong PATH:
   & "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run
   ```
3. **Ghi rõ phạm vi kiểm tra:** Phân biệt rõ phần nào mới kiểm tra bằng host test/biên dịch và phần nào cần kiểm thử thực tế trên robot (nếu chưa nạp mạch thật).

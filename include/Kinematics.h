#pragma once
#include <Arduino.h>
#include <stdint.h>
#include "RobotConfig.h"

namespace robot {

// =========================================================================
// KÍCH THƯỚC CƠ HỌC CÁNH TAY (ĐO TỪ TÂM TRỤC QUAY, ĐƠN VỊ MM)
// =========================================================================
constexpr float KINEMATICS_H_BASE = 73.45f; // Chiều cao vai so với mặt đáy
constexpr float KINEMATICS_L1     = 120.0f; // Cánh tay trên (Tâm vai -> Tâm khuỷu)
constexpr float KINEMATICS_L2     = 120.0f; // Cẳng tay (Tâm khuỷu -> Tâm cổ tay)
constexpr float KINEMATICS_L3     = 95.0f;  // Cổ tay -> Tâm gắp (TCP)

// =========================================================================
// MỐC RAW HIỆU CHUẨN THỰC TẾ
// =========================================================================
// Khớp 1 (Đế):     Raw = 503 tại 0 độ, scale = 264 / 90 độ
// Khớp 2 (Vai):    Raw = 1006 tại 0 độ (nằm ngang), scale = 281 / 90 độ
// Khớp 3 (Khuỷu):  Raw = 599 tại 0 độ (thẳng với Link 1), scale = 272 / 90 độ
// Khớp 4 (Cổ tay): Raw = 755 tại 0 độ (thẳng với Link 2), scale = 276.5 / 90 độ
constexpr float ZERO_RAW_J1 = 503.0f;
constexpr float SCALE_J1    = 264.0f / 90.0f;

constexpr float ZERO_RAW_J2 = 1006.0f;
constexpr float SCALE_J2    = 281.0f / 90.0f;

constexpr float ZERO_RAW_J3 = 599.0f;
constexpr float SCALE_J3    = 272.0f / 90.0f;

constexpr float ZERO_RAW_J4 = 755.0f;
constexpr float SCALE_J4    = 276.5f / 90.0f;

// =========================================================================
// THÔNG SỐ KẸP ID6 (ĐỒNG BỘ VỚI RobotConfig.h)
// =========================================================================
constexpr int KIN_GRIPPER_OPEN_RAW       = gripperOpen;          // Mở hoàn toàn (800)
constexpr int KIN_GRIPPER_CLOSED_RAW     = gripperClosed;        // Đóng sát (350)
constexpr int KIN_GRIPPER_CONTACT_LOAD   = gripperContactLoad;   // Ngưỡng tải PWM nhận diện chạm vật
constexpr int KIN_GRIPPER_SQUEEZE_EXTRA  = gripperSqueezeExtra;  // Ép thêm raw sau khi chạm để khóa chặt
constexpr uint8_t KIN_GRIPPER_LOAD_HITS  = gripperContactSamples;// Số mẫu liên tiếp vượt ngưỡng tải

// Cấu trúc tọa độ Đề-các (Cartesian)
struct CartesianPose {
  float x;     // mm (phía trước robot)
  float y;     // mm (sang trái/phải)
  float z;     // mm (chiều cao so với mặt đáy)
  float pitch; // độ (góc nghiêng đầu kẹp so với mặt ngang: âm là chúc xuống, dương là ngửa lên)
};

// Cấu trúc tọa độ Trụ (Cylindrical)
struct CylindricalPose {
  float theta1; // độ (góc quay đế)
  float r;      // mm (khoảng vươn từ trục đứng đến TCP)
  float z;      // mm (chiều cao)
  float pitch;  // độ (góc nghiêng kẹp)
};

// Cấu trúc góc 4 khớp định vị (độ)
struct JointAngles {
  float theta1; // Đế (yaw)
  float alpha2; // Vai (pitch tuyệt đối so với mặt ngang)
  float theta3; // Khuỷu (pitch tương đối so với Link 1)
  float theta4; // Cổ tay (pitch tương đối so với Link 2)
};

// =========================================================================
// CÁC HÀM QUY ĐỔI GÓC <-> RAW
// =========================================================================
void anglesToRaw(const JointAngles &angles, float outRaw[4]);
void anglesToRaw(float theta1_deg, float alpha2_deg, float theta3_deg, float theta4_deg, float outRaw[4]);

void rawToAngles(const float inRaw[4], JointAngles &outAngles);
void rawToAngles(const float inRaw[4], float &theta1_deg, float &alpha2_deg, float &theta3_deg, float &theta4_deg);

// =========================================================================
// ĐỘNG HỌC THUẬN (FORWARD KINEMATICS - FK)
// =========================================================================
// Tính tọa độ Đề-các (X, Y, Z, Pitch) từ 4 giá trị raw của servo 1, 2, 3, 4
void forwardKinematics(const float raw[4], float &x_mm, float &y_mm, float &z_mm, float &pitch_deg);
void forwardKinematics(const float raw[4], CartesianPose &outPose);

// Tính tọa độ hệ trụ (Theta1, R, Z, Pitch) từ 4 raw
void forwardKinematicsCyl(const float raw[4], float &theta1_deg, float &r_tcp, float &z_tcp, float &pitch_deg);
void forwardKinematicsCyl(const float raw[4], CylindricalPose &outPose);

// =========================================================================
// ĐỘNG HỌC NGHỊCH (INVERSE KINEMATICS - IK)
// =========================================================================
// Giải IK cơ bản: Cho tọa độ mong muốn, tính ra 4 raw servo.
// Trả về true nếu nằm trong vùng với tới và thỏa mãn giới hạn khớp.
bool solveIKCore(float theta1_deg, float r_tcp, float z_tcp, float pitch_deg,
                 float outRaw[4], const int minLimit[4] = nullptr, const int maxLimit[4] = nullptr);

bool solveIK(float x_mm, float y_mm, float z_mm, float pitch_deg,
             float outRaw[4], const int minLimit[4] = nullptr, const int maxLimit[4] = nullptr);

// Giải IK thông minh: Nếu góc pitch mong muốn không với tới được (hoặc đụng biên),
// hàm sẽ tự động điều chỉnh hạ góc chúc mũi kẹp xuống (ưu tiên chúc xuống để gắp)
// rồi mới thử ngửa nhẹ lên, giúp luôn tìm ra tư thế tối ưu nhất.
bool solveIKAdaptive(float x_mm, float y_mm, float z_mm, float &io_pitch_deg,
                     float outRaw[4], const int minLimit[4] = nullptr, const int maxLimit[4] = nullptr);

// =========================================================================
// BÀI TOÁN GẮP THẢ (PICK AND PLACE WAYPOINT GENERATOR)
// =========================================================================
struct PickPlaceWaypoint {
  float raw[5];        // Vị trí 5 servo [1, 2, 3, 4, 6]
  bool gripperClosing; // Trạng thái kẹp đóng/mở
  bool isStopAndAct;   // Điểm dừng thực hiện đóng/mở kẹp và ổn định
  float plannedZ = 0.0f;     // Cao độ TCP mục tiêu đã giải IK (mm)
  float plannedPitch = 0.0f; // Góc đầu kẹp thực tế đã giải IK (độ)
};

// Sinh chuỗi 6 bước tự động gắp thả (tách riêng góc gắp pitch1 và góc thả pitch2):
// 1. Bay đến trên vật (Hover Pick) - mở kẹp, giữ góc gắp pitch1
// 2. Hạ thẳng xuống vật (Pick) - đóng kẹp tại pitch1
// 3. Nhấc thẳng vật lên (Lift) - giữ nguyên góc gắp pitch1 để tránh quẹt bàn
// 4. Bay sang trên điểm thả (Hover Place) - xoay chuyển sang góc thả pitch2
// 5. Hạ xuống điểm thả (Place) - mở kẹp tại pitch2
// 6. Rút nhẹ lên kết thúc (Retract) - giữ góc thả pitch2
int generatePickAndPlacePath(float x1, float y1, float z1, float pitch1,
                             float x2, float y2, float z2, float pitch2,
                             PickPlaceWaypoint outWaypoints[6],
                             const int minLimit[5] = nullptr,
                             const int maxLimit[5] = nullptr);

// Overload tương thích ngược khi dùng chung 1 góc pitch cho cả gắp và thả
int generatePickAndPlacePath(float x1, float y1, float z1,
                             float x2, float y2, float z2,
                             float customPitch,
                             PickPlaceWaypoint outWaypoints[6],
                             const int minLimit[5] = nullptr,
                             const int maxLimit[5] = nullptr);

} // namespace robot

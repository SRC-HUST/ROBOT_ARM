#include "Kinematics.h"
#include <math.h>

namespace robot {

// =========================================================================
// QUY ĐỔI GIỮA GÓC KHỚP VẬT LÝ VÀ RAW SERVO
// =========================================================================
void anglesToRaw(const JointAngles &angles, float outRaw[4]) {
  anglesToRaw(angles.theta1, angles.alpha2, angles.theta3, angles.theta4, outRaw);
}

void anglesToRaw(float theta1_deg, float alpha2_deg, float theta3_deg, float theta4_deg, float outRaw[4]) {
  outRaw[0] = ZERO_RAW_J1 - SCALE_J1 * theta1_deg;
  outRaw[1] = ZERO_RAW_J2 - SCALE_J2 * alpha2_deg;
  outRaw[2] = ZERO_RAW_J3 - SCALE_J3 * theta3_deg;
  outRaw[3] = ZERO_RAW_J4 - SCALE_J4 * theta4_deg;
}

void rawToAngles(const float inRaw[4], JointAngles &outAngles) {
  rawToAngles(inRaw, outAngles.theta1, outAngles.alpha2, outAngles.theta3, outAngles.theta4);
}

void rawToAngles(const float inRaw[4], float &theta1_deg, float &alpha2_deg, float &theta3_deg, float &theta4_deg) {
  theta1_deg = (ZERO_RAW_J1 - inRaw[0]) / SCALE_J1;
  alpha2_deg = (ZERO_RAW_J2 - inRaw[1]) / SCALE_J2;
  theta3_deg = (ZERO_RAW_J3 - inRaw[2]) / SCALE_J3;
  theta4_deg = (ZERO_RAW_J4 - inRaw[3]) / SCALE_J4;
}

// =========================================================================
// ĐỘNG HỌC THUẬN (FORWARD KINEMATICS - FK)
// =========================================================================
void forwardKinematicsCyl(const float raw[4], float &theta1_deg, float &r_tcp, float &z_tcp, float &pitch_deg) {
  float a2, t3, t4;
  rawToAngles(raw, theta1_deg, a2, t3, t4);
  pitch_deg = a2 + t3 + t4;

  float a2_rad    = a2 * DEG_TO_RAD;
  float a23_rad   = (a2 + t3) * DEG_TO_RAD;
  float pitch_rad = pitch_deg * DEG_TO_RAD;

  r_tcp = KINEMATICS_L1 * cosf(a2_rad) + KINEMATICS_L2 * cosf(a23_rad) + KINEMATICS_L3 * cosf(pitch_rad);
  z_tcp = KINEMATICS_H_BASE + KINEMATICS_L1 * sinf(a2_rad) + KINEMATICS_L2 * sinf(a23_rad) + KINEMATICS_L3 * sinf(pitch_rad);
}

void forwardKinematicsCyl(const float raw[4], CylindricalPose &outPose) {
  forwardKinematicsCyl(raw, outPose.theta1, outPose.r, outPose.z, outPose.pitch);
}

void forwardKinematics(const float raw[4], float &x_mm, float &y_mm, float &z_mm, float &pitch_deg) {
  float theta1_deg, r_tcp;
  forwardKinematicsCyl(raw, theta1_deg, r_tcp, z_mm, pitch_deg);
  x_mm = r_tcp * cosf(theta1_deg * DEG_TO_RAD);
  y_mm = r_tcp * sinf(theta1_deg * DEG_TO_RAD);
}

void forwardKinematics(const float raw[4], CartesianPose &outPose) {
  forwardKinematics(raw, outPose.x, outPose.y, outPose.z, outPose.pitch);
}

// =========================================================================
// ĐỘNG HỌC NGHỊCH (INVERSE KINEMATICS - IK)
// =========================================================================
bool solveIKCore(float theta1_deg, float r_tcp, float z_tcp, float pitch_deg,
                 float outRaw[4], const int minLimit[4], const int maxLimit[4]) {
  if (!isfinite(theta1_deg) || !isfinite(r_tcp) || !isfinite(z_tcp) || !isfinite(pitch_deg)) {
    return false;
  }
  float pitch_rad = pitch_deg * DEG_TO_RAD;

  // Tọa độ tâm cổ tay (Wrist Center: R_w, Z_w)
  float r_w = r_tcp - KINEMATICS_L3 * cosf(pitch_rad);
  float z_w = (z_tcp - KINEMATICS_H_BASE) - KINEMATICS_L3 * sinf(pitch_rad);

  // Không cho phép cổ tay thụt quá gần tâm trục quay (tránh tự va chạm)
  if (r_w < 5.0f) return false;

  float d_sq = r_w * r_w + z_w * z_w;
  float d    = sqrtf(d_sq);

  // Kiểm tra giới hạn với tới của 2 khâu L1, L2 (tối đa 240mm)
  if (d > 238.5f || d < 30.0f) return false;

  // Định lý hàm cos tính góc khuỷu theta3
  float cos_theta3 = (d_sq - KINEMATICS_L1 * KINEMATICS_L1 - KINEMATICS_L2 * KINEMATICS_L2) /
                     (2.0f * KINEMATICS_L1 * KINEMATICS_L2);
  cos_theta3 = fmaxf(-1.0f, fminf(1.0f, cos_theta3));

  // Chọn nghiệm khuỷu chúc tự nhiên (Elbow-down / Negative)
  float theta3_rad = -acosf(cos_theta3);

  float beta       = atan2f(z_w, r_w);
  float psi        = atan2f(KINEMATICS_L2 * sinf(-theta3_rad), KINEMATICS_L1 + KINEMATICS_L2 * cosf(theta3_rad));
  float alpha2_deg = (beta + psi) * RAD_TO_DEG;
  float theta3_deg = theta3_rad * RAD_TO_DEG;
  float theta4_deg = pitch_deg - (alpha2_deg + theta3_deg);

  anglesToRaw(theta1_deg, alpha2_deg, theta3_deg, theta4_deg, outRaw);

  // Kiểm tra giới hạn servo an toàn nếu có truyền vào
  if (minLimit && maxLimit) {
    for (int i = 0; i < 4; i++) {
      int r = lroundf(outRaw[i]);
      if (r < minLimit[i] || r > maxLimit[i]) return false;
    }
  }
  return true;
}

bool solveIK(float x_mm, float y_mm, float z_mm, float pitch_deg,
             float outRaw[4], const int minLimit[4], const int maxLimit[4]) {
  float r_tcp      = sqrtf(x_mm * x_mm + y_mm * y_mm);
  float theta1_deg = atan2f(y_mm, x_mm) * RAD_TO_DEG;
  return solveIKCore(theta1_deg, r_tcp, z_mm, pitch_deg, outRaw, minLimit, maxLimit);
}

bool solveIKAdaptive(float x_mm, float y_mm, float z_mm, float &io_pitch_deg,
                     float outRaw[4], const int minLimit[4], const int maxLimit[4]) {
  float r_tcp      = sqrtf(x_mm * x_mm + y_mm * y_mm);
  float theta1_deg = atan2f(y_mm, x_mm) * RAD_TO_DEG;

  // Thử giải ngay với góc pitch người dùng yêu cầu
  if (solveIKCore(theta1_deg, r_tcp, z_mm, io_pitch_deg, outRaw, minLimit, maxLimit)) {
    return true;
  }

  // Ưu tiên 1: Chúc đầu kẹp xuống sâu hơn (-delta) để gắp vật trên bàn dễ dàng, không bị vểnh
  for (float delta = 1.5f; delta <= 35.0f; delta += 1.5f) {
    if (solveIKCore(theta1_deg, r_tcp, z_mm, io_pitch_deg - delta, outRaw, minLimit, maxLimit)) {
      io_pitch_deg -= delta;
      return true;
    }
  }

  // Ưu tiên 2: Nếu chúc xuống không được (tầm với xa ở biên cao), mới thử ngửa nhẹ lên (+delta)
  for (float delta = 1.5f; delta <= 20.0f; delta += 1.5f) {
    if (solveIKCore(theta1_deg, r_tcp, z_mm, io_pitch_deg + delta, outRaw, minLimit, maxLimit)) {
      io_pitch_deg += delta;
      return true;
    }
  }

  return false;
}

// =========================================================================
// SINH QUỸ ĐẠO BÀI TOÁN GẮP THẢ (PICK AND PLACE)
// =========================================================================
namespace {

constexpr float PICK_CLEARANCE_OFFSET_MM = 40.0f;
constexpr float PICK_BOOST_OFFSET_MM     = 75.0f;
constexpr float PICK_CLEARANCE_STEP_MM   = 4.0f;

// Giải waypoint trên cao: ưu tiên giữ đúng góc prefPitch, chỉ hạ dần cao độ từ zHigh -> zLow
// nếu chạm trần tầm với; cuối cùng mới dùng solveIKAdaptive để tránh vặn cổ tay bất ngờ.
bool solveClearanceWaypoint(float x, float y, float zHigh, float zLow,
                            float prefPitch, bool allowPitchAdapt,
                            float outRaw[4], float &outZ, float &outPitch,
                            const int minLimit[4], const int maxLimit[4]) {
  if (zHigh < zLow) zHigh = zLow;
  const int passes = allowPitchAdapt ? 2 : 1;
  for (int pass = 0; pass < passes; ++pass) {
    for (float candZ = zHigh; candZ >= zLow - 0.01f; candZ -= PICK_CLEARANCE_STEP_MM) {
      const float z = fmaxf(candZ, zLow);
      float candPitch = prefPitch;
      const bool ok = (pass == 0)
                          ? solveIK(x, y, z, candPitch, outRaw, minLimit, maxLimit)
                          : solveIKAdaptive(x, y, z, candPitch, outRaw, minLimit, maxLimit);
      if (ok) {
        outZ = z;
        outPitch = candPitch;
        return true;
      }
      if (z <= zLow + 0.01f) break;
    }
    if (solveIK(x, y, zLow, prefPitch, outRaw, minLimit, maxLimit)) {
      outZ = zLow;
      outPitch = prefPitch;
      return true;
    }
  }
  return false;
}

// Kiểm tra nội suy khớp giữa 2 waypoint không để đầu kẹp võng quá thấp xuống mặt bàn/vật.
bool isSegmentClearFK(const float rawA[4], float zA,
                      const float rawB[4], float zB,
                      float minFloorZ, float maxEndpointSagMm) {
  const float minEndZ = fminf(zA, zB);
  float interp[4];
  for (int s = 1; s <= 3; ++s) {
    const float u = 0.25f * static_cast<float>(s);
    for (int j = 0; j < 4; ++j) {
      interp[j] = rawA[j] + (rawB[j] - rawA[j]) * u;
    }
    float x, y, z, pitch;
    forwardKinematics(interp, x, y, z, pitch);
    if (!isfinite(z) || z < minFloorZ || z < minEndZ - maxEndpointSagMm) {
      return false;
    }
  }
  return true;
}

void fillWaypoint(PickPlaceWaypoint &wp, const float raw4[4], float gripperRaw,
                  bool gripperClosing, bool stopAndAct, float z, float pitch) {
  for (int j = 0; j < 4; ++j) wp.raw[j] = raw4[j];
  wp.raw[4] = gripperRaw;
  wp.gripperClosing = gripperClosing;
  wp.isStopAndAct = stopAndAct;
  wp.plannedZ = z;
  wp.plannedPitch = pitch;
}

} // namespace

int generatePickAndPlacePath(float x1, float y1, float z1, float pitch1,
                             float x2, float y2, float z2, float pitch2,
                             PickPlaceWaypoint outWaypoints[6],
                             const int minLimit[5],
                             const int maxLimit[5]) {
  if (!isfinite(x1) || !isfinite(y1) || !isfinite(z1) || !isfinite(pitch1) ||
      !isfinite(x2) || !isfinite(y2) || !isfinite(z2) || !isfinite(pitch2)) {
    return 0;
  }
  float gOpen = static_cast<float>(KIN_GRIPPER_OPEN_RAW);
  float gClose = static_cast<float>(KIN_GRIPPER_CLOSED_RAW);
  if (minLimit && maxLimit) {
    if (minLimit[4] > maxLimit[4]) return 0;
    gOpen = fmaxf((float)minLimit[4], fminf((float)maxLimit[4], gOpen));
    gClose = fmaxf((float)minLimit[4], fminf((float)maxLimit[4], gClose));
  }

  const int *posMin4 = minLimit ? minLimit : nullptr;
  const int *posMax4 = maxLimit ? maxLimit : nullptr;

  // 1. Giải hai điểm gốc Pick & Place trước để khóa góc kẹp tự nhiên tại từng đầu
  float rawPick[4], rawPlace[4];
  float actualPitch1 = pitch1;
  float actualPitch2 = pitch2;
  if (!solveIKAdaptive(x1, y1, z1, actualPitch1, rawPick, posMin4, posMax4) ||
      !solveIKAdaptive(x2, y2, z2, actualPitch2, rawPlace, posMin4, posMax4)) {
    return 0;
  }

  // 2. Step 0 (Hover Pick): chỉ nhấc phía trên điểm gắp (không bị z2 kéo lên làm cứng thanh L1)
  float rawHoverPick[4], zHoverPick = z1, pitchHoverPick = actualPitch1;
  if (!solveClearanceWaypoint(x1, y1, z1 + PICK_CLEARANCE_OFFSET_MM, z1, actualPitch1, true,
                              rawHoverPick, zHoverPick, pitchHoverPick, posMin4, posMax4)) {
    return 0;
  }

  // 3. Step 2 (Lift) & Step 3 (Hover Place): giữ pitch1 khi nhấc thẳng đứng rồi chuyển pitch2 trên cao
  const float zHighMax = fmaxf(z1, z2);
  const float minTableFloor = fminf(z1, z2) - 8.0f;
  float rawLift[4], zLift = zHoverPick, pitchLift = actualPitch1;
  float rawHoverPlace[4], zHoverPlace = z2, pitchHoverPlace = actualPitch2;
  bool transitOk = false;

  const float transitOffsets[2] = {PICK_CLEARANCE_OFFSET_MM, PICK_BOOST_OFFSET_MM};
  for (int attempt = 0; attempt < 2; ++attempt) {
    const float targetTransitZ = zHighMax + transitOffsets[attempt];
    float candLiftRaw[4], candLiftZ = zHoverPick, candLiftPitch = actualPitch1;
    // Giữ tối thiểu >= zHoverPick nếu cùng góc pitch1; fallback xuống z1 khi biên giới hạn chặt
    bool okLift = solveClearanceWaypoint(x1, y1, targetTransitZ, zHoverPick, actualPitch1, false,
                                         candLiftRaw, candLiftZ, candLiftPitch, posMin4, posMax4);
    if (!okLift) {
      okLift = solveClearanceWaypoint(x1, y1, targetTransitZ, z1, actualPitch1, true,
                                      candLiftRaw, candLiftZ, candLiftPitch, posMin4, posMax4);
    }

    float candPlaceRaw[4], candPlaceZ = z2, candPlacePitch = actualPitch2;
    const bool okHoverPlace = solveClearanceWaypoint(x2, y2, targetTransitZ, z2, actualPitch2, true,
                                                     candPlaceRaw, candPlaceZ, candPlacePitch, posMin4, posMax4);
    if (!okLift || !okHoverPlace) continue;

    for (int j = 0; j < 4; ++j) {
      rawLift[j] = candLiftRaw[j];
      rawHoverPlace[j] = candPlaceRaw[j];
    }
    zLift = candLiftZ;
    pitchLift = candLiftPitch;
    zHoverPlace = candPlaceZ;
    pitchHoverPlace = candPlacePitch;
    transitOk = true;

    // Nếu xoay pitch lớn khiến đoạn chuyển tiếp võng >15mm, thử nâng thêm độ cao hành trình ở lần thứ 2
    if (isSegmentClearFK(rawLift, zLift, rawHoverPlace, zHoverPlace, minTableFloor, 15.0f)) {
      break;
    }
  }
  if (!transitOk) return 0;

  // 4. Step 5 (Retract): rút thẳng phía trên điểm thả với góc pitch2 (không tụt dưới z2)
  float rawRetract[4], zRetract = z2, pitchRetract = actualPitch2;
  if (!solveClearanceWaypoint(x2, y2, z2 + PICK_CLEARANCE_OFFSET_MM, z2, actualPitch2, true,
                              rawRetract, zRetract, pitchRetract, posMin4, posMax4)) {
    return 0;
  }

  fillWaypoint(outWaypoints[0], rawHoverPick,  gOpen,  false, false, zHoverPick,  pitchHoverPick);
  fillWaypoint(outWaypoints[1], rawPick,       gOpen,  true,  true,  z1,          actualPitch1);
  fillWaypoint(outWaypoints[2], rawLift,       gClose, true,  false, zLift,       pitchLift);
  fillWaypoint(outWaypoints[3], rawHoverPlace, gClose, true,  false, zHoverPlace, pitchHoverPlace);
  fillWaypoint(outWaypoints[4], rawPlace,      gClose, false, true,  z2,          actualPitch2);
  fillWaypoint(outWaypoints[5], rawRetract,    gOpen,  false, false, zRetract,    pitchRetract);

  // Kiểm tra cuối cùng dọc cả 5 đoạn nối: cấm võng thấp hơn mặt bàn/điểm gốc > 8mm
  for (int i = 0; i < 5; ++i) {
    if (!isSegmentClearFK(outWaypoints[i].raw, outWaypoints[i].plannedZ,
                          outWaypoints[i + 1].raw, outWaypoints[i + 1].plannedZ,
                          minTableFloor, 40.0f)) {
      return 0;
    }
  }
  return 6;
}

int generatePickAndPlacePath(float x1, float y1, float z1,
                             float x2, float y2, float z2,
                             float customPitch,
                             PickPlaceWaypoint outWaypoints[6],
                             const int minLimit[5],
                             const int maxLimit[5]) {
  return generatePickAndPlacePath(x1, y1, z1, customPitch,
                                  x2, y2, z2, customPitch,
                                  outWaypoints, minLimit, maxLimit);
}

} // namespace robot

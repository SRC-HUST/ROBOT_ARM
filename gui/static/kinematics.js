// Exact JS port of include/Kinematics.h, include/RobotConfig.h, and src/Kinematics.cpp

export const KIN = {
  H_BASE: 73.45,
  L1: 120.0,
  L2: 120.0,
  L3: 95.0,
  ZERO_RAW: [503.0, 1006.0, 599.0, 755.0],
  SCALE: [264.0 / 90.0, 281.0 / 90.0, 272.0 / 90.0, 276.5 / 90.0],
  DEFAULT_MIN: [0, 555, 220, 476, 350],
  DEFAULT_MAX: [1023, 1023, 1023, 1023, 800],
  GRIP_CLOSED: 350,
  GRIP_OPEN: 800,
  HOME_POSE: { x: 190.0, y: 0.0, z: 120.0, pitch: -45.0 },
  RW_MIN: 5.0,
  D_MIN: 30.0,
  D_MAX: 238.5,
  DEG_TO_RAD: Math.PI / 180,
  RAD_TO_DEG: 180 / Math.PI,
};

export function rawToAngles(raw4) {
  return {
    theta1: (KIN.ZERO_RAW[0] - raw4[0]) / KIN.SCALE[0],
    alpha2: (KIN.ZERO_RAW[1] - raw4[1]) / KIN.SCALE[1],
    theta3: (KIN.ZERO_RAW[2] - raw4[2]) / KIN.SCALE[2],
    theta4: (KIN.ZERO_RAW[3] - raw4[3]) / KIN.SCALE[3],
  };
}

export function anglesToRaw(theta1Deg, alpha2Deg, theta3Deg, theta4Deg) {
  return [
    KIN.ZERO_RAW[0] - KIN.SCALE[0] * theta1Deg,
    KIN.ZERO_RAW[1] - KIN.SCALE[1] * alpha2Deg,
    KIN.ZERO_RAW[2] - KIN.SCALE[2] * theta3Deg,
    KIN.ZERO_RAW[3] - KIN.SCALE[3] * theta4Deg,
  ];
}

export function forwardKinematics(raw4) {
  const { theta1, alpha2, theta3, theta4 } = rawToAngles(raw4);
  const pitch = alpha2 + theta3 + theta4;

  const t1 = theta1 * KIN.DEG_TO_RAD;
  const a2 = alpha2 * KIN.DEG_TO_RAD;
  const a23 = (alpha2 + theta3) * KIN.DEG_TO_RAD;
  const pRad = pitch * KIN.DEG_TO_RAD;

  const rElbow = KIN.L1 * Math.cos(a2);
  const zElbow = KIN.H_BASE + KIN.L1 * Math.sin(a2);

  const rWrist = rElbow + KIN.L2 * Math.cos(a23);
  const zWrist = zElbow + KIN.L2 * Math.sin(a23);

  const rTcp = rWrist + KIN.L3 * Math.cos(pRad);
  const zTcp = zWrist + KIN.L3 * Math.sin(pRad);

  const c1 = Math.cos(t1);
  const s1 = Math.sin(t1);

  return {
    x: rTcp * c1,
    y: rTcp * s1,
    z: zTcp,
    r: rTcp,
    pitch,
    theta1,
    alpha2,
    theta3,
    theta4,
    joints: {
      base: [0, 0, 0],
      shoulder: [0, 0, KIN.H_BASE],
      elbow: [rElbow * c1, rElbow * s1, zElbow],
      wrist: [rWrist * c1, rWrist * s1, zWrist],
      tcp: [rTcp * c1, rTcp * s1, zTcp],
    },
  };
}

export function solveIKCore(theta1Deg, rTcp, zTcp, pitchDeg, minLimit = KIN.DEFAULT_MIN, maxLimit = KIN.DEFAULT_MAX) {
  if (!Number.isFinite(theta1Deg) || !Number.isFinite(rTcp) || !Number.isFinite(zTcp) || !Number.isFinite(pitchDeg)) {
    return { ok: false, reason: 'INVALID_INPUT', detail: 'Tọa độ không hợp lệ' };
  }
  const pitchRad = pitchDeg * KIN.DEG_TO_RAD;
  const r_w = rTcp - KIN.L3 * Math.cos(pitchRad);
  const z_w = (zTcp - KIN.H_BASE) - KIN.L3 * Math.sin(pitchRad);

  if (r_w < KIN.RW_MIN) {
    return {
      ok: false,
      reason: 'DEAD_RW',
      detail: `Điểm chết lõi trụ đế (r_w = ${r_w.toFixed(1)} < 5.0 mm)`,
      r_w,
      z_w,
      d: Math.hypot(r_w, z_w),
    };
  }

  const d_sq = r_w * r_w + z_w * z_w;
  const d = Math.sqrt(d_sq);

  if (d < KIN.D_MIN) {
    return {
      ok: false,
      reason: 'DEAD_D_MIN',
      detail: `Điểm chết gần tâm vai (d = ${d.toFixed(1)} < 30.0 mm)`,
      r_w,
      z_w,
      d,
    };
  }
  if (d > KIN.D_MAX) {
    return {
      ok: false,
      reason: 'OUT_OF_REACH',
      detail: `Ngoài tầm với / kỳ dị duỗi thẳng (d = ${d.toFixed(1)} > 238.5 mm)`,
      r_w,
      z_w,
      d,
    };
  }

  let cosTheta3 = (d_sq - KIN.L1 * KIN.L1 - KIN.L2 * KIN.L2) / (2.0 * KIN.L1 * KIN.L2);
  cosTheta3 = Math.max(-1.0, Math.min(1.0, cosTheta3));
  const theta3Rad = -Math.acos(cosTheta3);

  const beta = Math.atan2(z_w, r_w);
  const psi = Math.atan2(KIN.L2 * Math.sin(-theta3Rad), KIN.L1 + KIN.L2 * Math.cos(theta3Rad));
  const alpha2Deg = (beta + psi) * KIN.RAD_TO_DEG;
  const theta3Deg = theta3Rad * KIN.RAD_TO_DEG;
  const theta4Deg = pitchDeg - (alpha2Deg + theta3Deg);

  const raw4 = anglesToRaw(theta1Deg, alpha2Deg, theta3Deg, theta4Deg);

  if (minLimit && maxLimit) {
    const names = ['J1 (Đế)', 'J2 (Vai)', 'J3 (Khuỷu)', 'J4 (Cổ tay)'];
    for (let i = 0; i < 4; i++) {
      const r = Math.round(raw4[i]);
      if (r < minLimit[i] || r > maxLimit[i]) {
        return {
          ok: false,
          reason: `LIMIT_J${i + 1}`,
          detail: `Vượt giới hạn ${names[i]}: raw=${r} ngoài [${minLimit[i]}..${maxLimit[i]}]`,
          raw4,
          r_w,
          z_w,
          d,
        };
      }
    }
  }

  return {
    ok: true,
    adapted: false,
    pitch: pitchDeg,
    raw4,
    angles: { theta1: theta1Deg, alpha2: alpha2Deg, theta3: theta3Deg, theta4: theta4Deg },
    r_w,
    z_w,
    d,
  };
}

export function solveIK(x, y, z, pitchDeg, minLimit = KIN.DEFAULT_MIN, maxLimit = KIN.DEFAULT_MAX) {
  const rTcp = Math.hypot(x, y);
  const theta1Deg = Math.atan2(y, x) * KIN.RAD_TO_DEG;
  return solveIKCore(theta1Deg, rTcp, z, pitchDeg, minLimit, maxLimit);
}

export function solveIKAdaptive(x, y, z, pitchDeg, minLimit = KIN.DEFAULT_MIN, maxLimit = KIN.DEFAULT_MAX) {
  const rTcp = Math.hypot(x, y);
  const theta1Deg = Math.atan2(y, x) * KIN.RAD_TO_DEG;

  const exact = solveIKCore(theta1Deg, rTcp, z, pitchDeg, minLimit, maxLimit);
  if (exact.ok) return exact;

  for (let delta = 1.5; delta <= 35.0 + 1e-4; delta += 1.5) {
    const res = solveIKCore(theta1Deg, rTcp, z, pitchDeg - delta, minLimit, maxLimit);
    if (res.ok) {
      return { ...res, adapted: true, originalPitch: pitchDeg, originalReason: exact.detail };
    }
  }

  for (let delta = 1.5; delta <= 20.0 + 1e-4; delta += 1.5) {
    const res = solveIKCore(theta1Deg, rTcp, z, pitchDeg + delta, minLimit, maxLimit);
    if (res.ok) {
      return { ...res, adapted: true, originalPitch: pitchDeg, originalReason: exact.detail };
    }
  }

  return { ...exact, adapted: false };
}

function solveClearanceWaypoint(x, y, zHigh, zLow, prefPitch, allowPitchAdapt, minLimit, maxLimit) {
  let hi = zHigh < zLow ? zLow : zHigh;
  const passes = allowPitchAdapt ? 2 : 1;
  for (let pass = 0; pass < passes; pass++) {
    for (let candZ = hi; candZ >= zLow - 0.01; candZ -= 4.0) {
      const z = Math.max(candZ, zLow);
      const sol = (pass === 0)
        ? solveIK(x, y, z, prefPitch, minLimit, maxLimit)
        : solveIKAdaptive(x, y, z, prefPitch, minLimit, maxLimit);
      if (sol.ok) {
        return { ok: true, raw4: sol.raw4, z, pitch: sol.pitch, adapted: sol.adapted };
      }
      if (z <= zLow + 0.01) break;
    }
    const lowSol = solveIK(x, y, zLow, prefPitch, minLimit, maxLimit);
    if (lowSol.ok) {
      return { ok: true, raw4: lowSol.raw4, z: zLow, pitch: prefPitch, adapted: false };
    }
  }
  return { ok: false };
}

function isSegmentClearFK(rawA, zA, rawB, zB, minFloorZ, maxEndpointSagMm) {
  const minEndZ = Math.min(zA, zB);
  const interp = [0, 0, 0, 0];
  for (let s = 1; s <= 3; s++) {
    const u = 0.25 * s;
    for (let j = 0; j < 4; j++) {
      interp[j] = rawA[j] + (rawB[j] - rawA[j]) * u;
    }
    const fk = forwardKinematics(interp);
    if (!Number.isFinite(fk.z) || fk.z < minFloorZ || fk.z < minEndZ - maxEndpointSagMm) {
      return false;
    }
  }
  return true;
}

export function generatePickAndPlacePath(x1, y1, z1, pitch1, x2, y2, z2, pitch2, minLimit = KIN.DEFAULT_MIN, maxLimit = KIN.DEFAULT_MAX) {
  if (![x1, y1, z1, pitch1, x2, y2, z2, pitch2].every(Number.isFinite)) {
    return { ok: false, failedStep: 'Input', detail: 'Tọa độ không hợp lệ' };
  }
  const solPick = solveIKAdaptive(x1, y1, z1, pitch1, minLimit, maxLimit);
  if (!solPick.ok) {
    return { ok: false, failedStep: '2. Pick', detail: solPick.detail };
  }
  const solPlace = solveIKAdaptive(x2, y2, z2, pitch2, minLimit, maxLimit);
  if (!solPlace.ok) {
    return { ok: false, failedStep: '5. Place', detail: solPlace.detail };
  }

  const hoverPick = solveClearanceWaypoint(x1, y1, z1 + 40.0, z1, solPick.pitch, true, minLimit, maxLimit);
  if (!hoverPick.ok) {
    return { ok: false, failedStep: '1. Hover Pick', detail: 'Không tìm được cao độ tiếp cận hợp lệ' };
  }

  const zHighMax = Math.max(z1, z2);
  const minTableFloor = Math.min(z1, z2) - 8.0;
  let liftSol = null;
  let hoverPlaceSol = null;

  for (const offset of [40.0, 75.0]) {
    const targetTransitZ = zHighMax + offset;
    let candLift = solveClearanceWaypoint(x1, y1, targetTransitZ, hoverPick.z, solPick.pitch, false, minLimit, maxLimit);
    if (!candLift.ok) {
      candLift = solveClearanceWaypoint(x1, y1, targetTransitZ, z1, solPick.pitch, true, minLimit, maxLimit);
    }
    const candPlace = solveClearanceWaypoint(x2, y2, targetTransitZ, z2, solPlace.pitch, true, minLimit, maxLimit);
    if (!candLift.ok || !candPlace.ok) continue;

    liftSol = candLift;
    hoverPlaceSol = candPlace;
    if (isSegmentClearFK(candLift.raw4, candLift.z, candPlace.raw4, candPlace.z, minTableFloor, 15.0)) {
      break;
    }
  }
  if (!liftSol || !hoverPlaceSol) {
    return { ok: false, failedStep: '3-4. Transit', detail: 'Không tìm được đường chuyển tiếp an toàn' };
  }

  const retractSol = solveClearanceWaypoint(x2, y2, z2 + 40.0, z2, solPlace.pitch, true, minLimit, maxLimit);
  if (!retractSol.ok) {
    return { ok: false, failedStep: '6. Retract', detail: 'Không tìm được điểm rút tay hợp lệ' };
  }

  const waypoints = [
    { name: '1. Hover Pick', x: x1, y: y1, z: hoverPick.z, pitch: hoverPick.pitch, adapted: hoverPick.adapted, gripClosed: false, stopAndAct: false, raw5: [...hoverPick.raw4, KIN.GRIP_OPEN] },
    { name: '2. Pick', x: x1, y: y1, z: z1, pitch: solPick.pitch, adapted: solPick.adapted, gripClosed: false, actionClose: true, stopAndAct: true, raw5: [...solPick.raw4, KIN.GRIP_OPEN] },
    { name: '3. Lift', x: x1, y: y1, z: liftSol.z, pitch: liftSol.pitch, adapted: liftSol.adapted, gripClosed: true, stopAndAct: false, raw5: [...liftSol.raw4, KIN.GRIP_CLOSED] },
    { name: '4. Hover Place', x: x2, y: y2, z: hoverPlaceSol.z, pitch: hoverPlaceSol.pitch, adapted: hoverPlaceSol.adapted, gripClosed: true, stopAndAct: false, raw5: [...hoverPlaceSol.raw4, KIN.GRIP_CLOSED] },
    { name: '5. Place', x: x2, y: y2, z: z2, pitch: solPlace.pitch, adapted: solPlace.adapted, gripClosed: true, actionClose: false, stopAndAct: true, raw5: [...solPlace.raw4, KIN.GRIP_CLOSED] },
    { name: '6. Retract', x: x2, y: y2, z: retractSol.z, pitch: retractSol.pitch, adapted: retractSol.adapted, gripClosed: false, stopAndAct: false, raw5: [...retractSol.raw4, KIN.GRIP_OPEN] },
  ];

  for (let i = 0; i < 5; i++) {
    if (!isSegmentClearFK(waypoints[i].raw5, waypoints[i].z, waypoints[i + 1].raw5, waypoints[i + 1].z, minTableFloor, 40.0)) {
      return { ok: false, failedStep: `${waypoints[i].name} → ${waypoints[i + 1].name}`, detail: 'Đoạn chuyển tiếp bị võng xuống thấp hơn mặt bàn an toàn (> 8mm)' };
    }
  }

  return {
    ok: true,
    zClearance: Math.max(liftSol.z, hoverPlaceSol.z),
    waypoints,
  };
}

// Classify a single point (x, y, z) for workspace & dead-zone coloring:
// 0 = out of outer reach, 1 = exact pitch, 2 = adaptive pitch, 3 = dead core (r_w < 5 or d < 30), 4 = joint limit blocked
export function classifyWorkspacePoint(x, y, z, pitchDeg, minLimit, maxLimit) {
  const rTcp = Math.hypot(x, y);
  const theta1Deg = Math.atan2(y, x) * KIN.RAD_TO_DEG;

  const exact = solveIKCore(theta1Deg, rTcp, z, pitchDeg, minLimit, maxLimit);
  if (exact.ok) return 1;

  // Check if adaptive succeeds
  for (let delta = 1.5; delta <= 35.0 + 1e-4; delta += 1.5) {
    if (solveIKCore(theta1Deg, rTcp, z, pitchDeg - delta, minLimit, maxLimit).ok) return 2;
  }
  for (let delta = 1.5; delta <= 20.0 + 1e-4; delta += 1.5) {
    if (solveIKCore(theta1Deg, rTcp, z, pitchDeg + delta, minLimit, maxLimit).ok) return 2;
  }

  if (exact.reason === 'DEAD_RW' || exact.reason === 'DEAD_D_MIN') return 3;
  if (exact.reason && exact.reason.startsWith('LIMIT_')) return 4;
  return 0;
}

export function computeAutoDurationSec(startRaw5, endRaw5) {
  const speeds = [500, 400, 500, 500, 350];
  const accels = [1000, 800, 1000, 1000, 1000];
  let dur = 0.85;
  for (let i = 0; i < 5; i++) {
    const d = Math.abs(endRaw5[i] - startRaw5[i]);
    dur = Math.max(dur, 1.875 * d / (speeds[i] * 0.65), Math.sqrt(5.774 * d / accels[i]));
  }
  return dur;
}

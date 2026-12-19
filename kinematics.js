/**
 * kinematics.js — Pure, zero-dependency kinematics for the GateIn 4-DOF RRRR Arm
 * Convention: Standard Denavit-Hartenberg (DH) + fixed Cylinder Tool Transform (T4 -> TCP)
 * Units: millimeters (mm) for lengths, degrees (deg) at the API boundary, radians internally.
 *
 * Exact Geometry Verified from GateIn_4Axis_Articulated.STEP:
 *   d1   = 150.0 mm  (01 Base 50 mm + 03 Shoulder Column 100 mm -> Shoulder pivot Z = 150 mm)
 *   L2   = 300.0 mm  (04_Upper_Arm_300: shoulder pivot to elbow pivot)
 *   L3   = 250.0 mm  (05_Forearm_250: elbow pivot to wrist pivot)
 *   L4   =  50.0 mm  (Wrist pivot to 08_Steel_Cylinder base inside 07_Gripper_Block V-jaws)
 *   Lcyl = 100.0 mm  (08_Steel_Cylinder length, Ø63.68 mm, 2.500 kg AISI 1045 steel)
 *
 *   Arm flange reach (phi = 0 deg, to cylinder base O4):   L2 + L3 + L4 = 600.0 mm
 *   Cylinder COM offset from wrist pivot:                  L4 + Lcyl/2  = 100.0 mm (matches Rev 3 2.51 N·m)
 *   Cylinder insertion tip (TCP) offset from wrist pivot:  L4 + Lcyl    = 150.0 mm
 *   Max vertical-insertion reach (phi = -90 deg):          L2 + L3      = 550.0 mm (even at Z_tip = 0!)
 */

export const ROBOT_PARAMS = Object.freeze({
  d1: 150,
  L2: 300,
  L3: 250,
  L4: 50,
  Lcyl: 100,
  cylinderDiameter: 63.68,
  cylinderMassKg: 2.5,
  get Leff() {
    return this.L4 + this.Lcyl; // 150 mm wrist pivot -> cylinder bottom insertion tip (TCP)
  },
  maxArmReach: 600,       // Wrist-to-cylinder-base stretched horizontally (phi = 0)
  maxTipReach: 700,       // Wrist-to-cylinder-tip stretched horizontally (phi = 0)
  maxWristReach: 550,     // L2 + L3 (vertical-insertion horizontal reach at Z_tip = 0!)
  minWristReach: 50,      // |L2 - L3|
  jointLimitsDeg: [
    [-180, 180], // theta1: base yaw
    [-30, 165],  // theta2: shoulder pitch
    [-155, 155], // theta3: elbow pitch
    [-150, 150], // theta4: wrist pitch
  ],
});

export const DEG2RAD = Math.PI / 180;
export const RAD2DEG = 180 / Math.PI;

/**
 * 4x4 Identity matrix (row-major: M[row][col])
 */
export function identity4() {
  return [
    [1, 0, 0, 0],
    [0, 1, 0, 0],
    [0, 0, 1, 0],
    [0, 0, 0, 1],
  ];
}

/**
 * Explicit 4x4 homogeneous matrix multiplication: C = A * B
 */
export function multiply4x4(A, B) {
  const C = [
    [0, 0, 0, 0],
    [0, 0, 0, 0],
    [0, 0, 0, 0],
    [0, 0, 0, 0],
  ];
  for (let row = 0; row < 4; row++) {
    for (let col = 0; col < 4; col++) {
      C[row][col] =
        A[row][0] * B[0][col] +
        A[row][1] * B[1][col] +
        A[row][2] * B[2][col] +
        A[row][3] * B[3][col];
    }
  }
  return C;
}

/**
 * Standard Denavit-Hartenberg (DH) transformation matrix:
 *   A_i = Rot_z(theta) * Trans_z(d) * Trans_x(a) * Rot_x(alpha)
 */
export function dhMatrix(thetaRad, d, a, alphaRad) {
  const ct = Math.cos(thetaRad);
  const st = Math.sin(thetaRad);
  const ca = Math.cos(alphaRad);
  const sa = Math.sin(alphaRad);

  return [
    [ct, -st * ca,  st * sa, a * ct],
    [st,  ct * ca, -ct * sa, a * st],
    [ 0,       sa,       ca,      d],
    [ 0,        0,        0,      1],
  ];
}

/**
 * Pure translation along local +X axis (used for Cylinder Tool Transform T4 -> TCP)
 */
export function transX4(dx) {
  return [
    [1, 0, 0, dx],
    [0, 1, 0,  0],
    [0, 0, 1,  0],
    [0, 0, 0,  1],
  ];
}

export function extractPosition(T) {
  return { x: T[0][3], y: T[1][3], z: T[2][3] };
}

export function extractAxes(T) {
  return {
    xAxis: [T[0][0], T[1][0], T[2][0]],
    yAxis: [T[0][1], T[1][1], T[2][1]],
    zAxis: [T[0][2], T[1][2], T[2][2]],
  };
}

/**
 * Forward Kinematics (FK):
 * Computes Standard DH matrices A1..A4, cumulative T01..T04 (up to gripper/cylinder base at L4=50 mm),
 * plus fixed tool transform T4_TCP (Trans_x(100 mm)) -> T0_TCP (bottom insertion tip of Ø63.68×100 mm cylinder).
 */
export function forwardKinematics(jointsDeg, params = ROBOT_PARAMS) {
  const [t1, t2, t3, t4] = jointsDeg;
  const { d1, L2, L3, L4, Lcyl } = params;

  const dhTable = [
    { joint: 1, name: 'Base Yaw',       thetaDeg: t1, d: d1, a: 0,  alphaDeg: 90 },
    { joint: 2, name: 'Shoulder Pitch', thetaDeg: t2, d: 0,  a: L2, alphaDeg: 0  },
    { joint: 3, name: 'Elbow Pitch',    thetaDeg: t3, d: 0,  a: L3, alphaDeg: 0  },
    { joint: 4, name: 'Wrist Pitch',    thetaDeg: t4, d: 0,  a: L4, alphaDeg: 0  },
  ];

  const A = dhTable.map((row) =>
    dhMatrix(row.thetaDeg * DEG2RAD, row.d, row.a, row.alphaDeg * DEG2RAD)
  );

  const T00 = identity4();
  const T01 = A[0];
  const T02 = multiply4x4(T01, A[1]);
  const T03 = multiply4x4(T02, A[2]);
  const T04 = multiply4x4(T03, A[3]); // Gripper / cylinder base (50 mm past wrist)

  // Fixed tool transform from Cylinder Base {4} to Cylinder Insertion Tip {TCP} (+100 mm along +X4)
  const T4_TCP = transX4(Lcyl);
  const T0_TCP = multiply4x4(T04, T4_TCP);

  // Cylinder COM frame (+50 mm past {4}, i.e., 100 mm past wrist pivot)
  const T0_COM = multiply4x4(T04, transX4(Lcyl / 2));

  const frames = [T00, T01, T02, T03, T04, T0_TCP];
  const jointPositions = frames.map(extractPosition);

  const flangePos = jointPositions[4];
  const tipPos = jointPositions[5];
  const comPos = extractPosition(T0_COM);
  const phiDeg = t2 + t3 + t4;

  return {
    jointsDeg: [t1, t2, t3, t4],
    dhTable,
    A: { A1: A[0], A2: A[1], A3: A[2], A4: A[3], T4_TCP },
    T: { T00, T01, T02, T03, T04, T0_TCP, T0_COM },
    frames,
    jointPositions,
    flange: {
      x: flangePos.x,
      y: flangePos.y,
      z: flangePos.z,
      r: Math.hypot(flangePos.x, flangePos.y),
    },
    cylinderCOM: comPos,
    endEffector: {
      x: tipPos.x,
      y: tipPos.y,
      z: tipPos.z,
      r: Math.hypot(tipPos.x, tipPos.y),
      phiDeg,
    },
  };
}

/**
 * Closed-Form Analytical Inverse Kinematics (IK):
 * Solves joint angles [theta1, theta2, theta3, theta4] for a target CYLINDER INSERTION TIP (TCP)
 * position (x, y, z) in mm and tool pitch phiDeg (use -90 deg for vertical peg-in-hole).
 *
 * Uses Leff = L4 + Lcyl = 50 + 100 = 150 mm from wrist pivot to cylinder tip.
 * Notice: when phi = -90 deg, zw = z - d1 + Leff = z - 150 + 150 = z!
 */
export function inverseKinematics(x, y, z, phiDeg = -90, elbow = 'up', params = ROBOT_PARAMS) {
  const { d1, L2, L3, L4, Lcyl } = params;
  const Leff = L4 + Lcyl;
  const phi = phiDeg * DEG2RAD;

  // Step 1: Base yaw aligns vertical arm plane with (x, y)
  const r = Math.hypot(x, y);
  const theta1 = r < 1e-9 ? 0 : Math.atan2(y, x);

  // Step 2: Subtract Leff = L4 + Lcyl (150 mm) along pitch phi to find wrist coordinates (rw, zw)
  const rw = r - Leff * Math.cos(phi);
  const zw = (z - d1) - Leff * Math.sin(phi);

  // Step 3: Law of Cosines for elbow angle theta3
  const distSq = rw * rw + zw * zw;
  const wristDist = Math.sqrt(distSq);
  const D = (distSq - L2 * L2 - L3 * L3) / (2 * L2 * L3);

  const EPS = 1e-9;
  if (D > 1 + EPS || D < -1 - EPS) {
    return {
      reachable: false,
      reason:
        wristDist > L2 + L3
          ? `Wrist distance (${wristDist.toFixed(1)} mm) exceeds max wrist reach (${L2 + L3} mm).`
          : `Wrist distance (${wristDist.toFixed(1)} mm) is inside inner dead zone (${Math.abs(L2 - L3)} mm).`,
      steps: { r, rw, zw, wristDist, D, Leff },
      jointsDeg: null,
      fk: null,
    };
  }

  const Dclamped = Math.max(-1, Math.min(1, D));
  const sinTerm = Math.sqrt(Math.max(0, 1 - Dclamped * Dclamped));

  // Elbow-up uses negative sine so the elbow stays high above the fixture & table
  const theta3 = elbow === 'up'
    ? Math.atan2(-sinTerm, Dclamped)
    : Math.atan2(sinTerm, Dclamped);

  // Step 4: Shoulder pitch theta2
  const theta2 =
    Math.atan2(zw, rw) - Math.atan2(L3 * Math.sin(theta3), L2 + L3 * Math.cos(theta3));

  // Step 5: Wrist pitch theta4 enforces total pitch phi = theta2 + theta3 + theta4
  const theta4 = phi - theta2 - theta3;

  const jointsDeg = [
    theta1 * RAD2DEG,
    theta2 * RAD2DEG,
    theta3 * RAD2DEG,
    theta4 * RAD2DEG,
  ];

  // Round-trip verification via FK
  const fk = forwardKinematics(jointsDeg, params);
  const positionErrorMm = Math.hypot(
    fk.endEffector.x - x,
    fk.endEffector.y - y,
    fk.endEffector.z - z
  );

  const limitViolations = [];
  jointsDeg.forEach((angle, idx) => {
    const [minDeg, maxDeg] = params.jointLimitsDeg[idx];
    if (angle < minDeg || angle > maxDeg) {
      limitViolations.push(`θ${idx + 1} (${angle.toFixed(1)}°) outside [${minDeg}°, ${maxDeg}°]`);
    }
  });

  const nearSingularity = Math.abs(Dclamped) > 0.985;

  return {
    reachable: true,
    reason: null,
    elbow,
    nearSingularity,
    limitViolations,
    positionErrorMm,
    steps: { r, rw, zw, wristDist, D: Dclamped, Leff },
    jointsDeg,
    fk,
  };
}

function smoothStep01(u) {
  const t = Math.max(0, Math.min(1, u));
  return 0.5 - 0.5 * Math.cos(Math.PI * t);
}

/**
 * Shortest signed angular difference (radians) from a0 to a1 in [-pi, pi]
 */
function shortestAngleDelta(a0, a1) {
  let d = a1 - a0;
  while (d > Math.PI) d -= 2 * Math.PI;
  while (d < -Math.PI) d += 2 * Math.PI;
  return d;
}

/**
 * Smooth cylindrical-arc transit between two Cartesian points (avoids passing through the base column!)
 */
function interpolateCylindrical(p0, p1, u, arcLiftMm = 25) {
  const r0 = Math.hypot(p0.x, p0.y);
  const r1 = Math.hypot(p1.x, p1.y);
  const a0 = Math.atan2(p0.y, p0.x);
  const a1 = Math.atan2(p1.y, p1.x);
  const r = r0 + (r1 - r0) * u;
  const a = a0 + shortestAngleDelta(a0, a1) * u;
  const z = p0.z + (p1.z - p0.z) * u + arcLiftMm * Math.sin(Math.PI * u);
  return { x: r * Math.cos(a), y: r * Math.sin(a), z };
}

// Default Start/Pick Station (+45 deg azimuth, r=353.6 mm) paired with Target Hole (280, -280) (-45 deg, r=396.0 mm)
// -> Exact 90.0 deg base-yaw transfer matching the Rev 2 90-deg transfer acceleration case!
export const HOME_POSE = Object.freeze({ x: 250, y: 250, z: 185, phiDeg: -90 });

/**
 * Full Industrial Reach -> Align -> Vertical Insert -> Dwell -> Vertical Extract -> Return Trajectory:
 *   Starts at configurable startPose (default: 250, 250, 185 -> +45 deg), swings cleanly across
 *   to the target hole (default: 280, -280 -> -45 deg, exact 90 deg transfer!), inserts Ø63.68×100 mm
 *   steel cylinder vertically 60 mm deep, extracts vertically, and returns to startPose.
 */
export function samplePegInHolePose(progress01, holeConfig, startPose = HOME_POSE) {
  const {
    x = 280,
    y = -280,
    holeTopZ = 95,
    insertDepth = 60,
    clearance = 60,
  } = holeConfig;

  const home = startPose || HOME_POSE;
  const above = { x, y, z: holeTopZ + clearance };
  const zBottom = holeTopZ - insertDepth;

  if (progress01 < 0.08) {
    return {
      x: home.x,
      y: home.y,
      z: home.z,
      phiDeg: -90,
      phase: `Start Station (${home.x.toFixed(0)}, ${home.y.toFixed(0)}, ${home.z.toFixed(0)})`,
    };
  }
  if (progress01 < 0.32) {
    const u = smoothStep01((progress01 - 0.08) / 0.24);
    const p = interpolateCylindrical(home, above, u, 25);
    return { ...p, phiDeg: -90, phase: `Reaching Hole (${x.toFixed(0)}, ${y.toFixed(0)}) via IK...` };
  }
  if (progress01 < 0.50) {
    const u = smoothStep01((progress01 - 0.32) / 0.18);
    const z = above.z + (zBottom - above.z) * u;
    return { x, y, z, phiDeg: -90, phase: 'Inserting Ø63.7 mm Cylinder (Vertical ↓)' };
  }
  if (progress01 < 0.60) {
    return { x, y, z: zBottom, phiDeg: -90, phase: 'Seated 60 mm in Hole (Dwell)' };
  }
  if (progress01 < 0.78) {
    const u = smoothStep01((progress01 - 0.60) / 0.18);
    const z = zBottom + (above.z - zBottom) * u;
    return { x, y, z, phiDeg: -90, phase: 'Extracting Cylinder (Vertical ↑)' };
  }
  const u = smoothStep01((progress01 - 0.78) / 0.22);
  const p = interpolateCylindrical(above, home, u, 25);
  return {
    ...p,
    phiDeg: -90,
    phase: u > 0.92 ? 'Cycle Complete — Back at Start Station' : 'Returning to Start Station...',
  };
}

/**
 * Out-of-Reach Fail & Retry Scenario Planner (for Jury Workspace-Limit Demo):
 *   Starts at configurable startPose (default: 250, 250, 185).
 *   Attempt 1 places the hole FAR outside the 550 mm vertical workspace at (520, -260) -> r = 581.4 mm.
 *   The arm swings across toward it, hits its 550 mm boundary, and IK explicitly reports |D| > 1 (UNREACHABLE).
 *   Then the hole is repositioned inside valid reach at (430, -210) -> r = 478.5 mm,
 *   and Attempt 2 reaches it, inserts vertically 60 mm, extracts cleanly, and returns to startPose!
 */
export function sampleFailAndRetryPose(progress01, startPose = HOME_POSE) {
  const home = startPose || HOME_POSE;
  const farHole = { x: 520, y: -260 };   // r = 581.4 mm > 550 mm (UNREACHABLE!)
  const okHole  = { x: 430, y: -210 };   // r = 478.5 mm < 550 mm (REACHABLE!)
  const zAbove = 155;
  const zBottom = 35;

  if (progress01 < 0.24) {
    const u = smoothStep01(progress01 / 0.24);
    const p = interpolateCylindrical(home, { x: farHole.x, y: farHole.y, z: zAbove }, u, 20);
    return {
      holeX: farHole.x,
      holeY: farHole.y,
      ...p,
      phiDeg: -90,
      phase: 'Attempt 1: Reaching Far Hole (520, -260 · r=581 mm)...',
      statusType: 'attempt',
    };
  }
  if (progress01 < 0.42) {
    return {
      holeX: farHole.x,
      holeY: farHole.y,
      x: farHole.x,
      y: farHole.y,
      z: zAbove,
      phiDeg: -90,
      phase: 'FAILED: r=581.4 mm > 550 mm (|D|>1) — Replanning!',
      statusType: 'fail',
    };
  }
  if (progress01 < 0.56) {
    const u = smoothStep01((progress01 - 0.42) / 0.14);
    const hx = farHole.x + (okHole.x - farHole.x) * u;
    const hy = farHole.y + (okHole.y - farHole.y) * u;
    return {
      holeX: hx,
      holeY: hy,
      x: hx,
      y: hy,
      z: zAbove,
      phiDeg: -90,
      phase: 'Retry: Relocating Hole to (430, -210 · r=479 mm)...',
      statusType: 'retry',
    };
  }
  if (progress01 < 0.72) {
    const u = smoothStep01((progress01 - 0.56) / 0.16);
    const z = zAbove + (zBottom - zAbove) * u;
    return {
      holeX: okHole.x,
      holeY: okHole.y,
      x: okHole.x,
      y: okHole.y,
      z,
      phiDeg: -90,
      phase: 'Attempt 2: Inserting at (430, -210) ↓',
      statusType: 'ok',
    };
  }
  if (progress01 < 0.80) {
    return {
      holeX: okHole.x,
      holeY: okHole.y,
      x: okHole.x,
      y: okHole.y,
      z: zBottom,
      phiDeg: -90,
      phase: 'Attempt 2: Seated 60 mm in Hole (Dwell)',
      statusType: 'ok',
    };
  }
  if (progress01 < 0.92) {
    const u = smoothStep01((progress01 - 0.80) / 0.12);
    const z = zBottom + (zAbove - zBottom) * u;
    return {
      holeX: okHole.x,
      holeY: okHole.y,
      x: okHole.x,
      y: okHole.y,
      z,
      phiDeg: -90,
      phase: 'Attempt 2: Extracting Vertically ↑',
      statusType: 'ok',
    };
  }
  const u = smoothStep01((progress01 - 0.92) / 0.08);
  const p = interpolateCylindrical({ x: okHole.x, y: okHole.y, z: zAbove }, home, u, 20);
  return {
    holeX: okHole.x,
    holeY: okHole.y,
    ...p,
    phiDeg: -90,
    phase: 'Attempt 2 SUCCESS — Returning Home!',
    statusType: 'ok',
  };
}


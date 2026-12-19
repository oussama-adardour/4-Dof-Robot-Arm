/**
 * verify_kinematics.mjs — Automated verification of FK, IK, CAD offsets, reach boundaries,
 * and vertical Ø63.68×100 mm steel cylinder Peg-in-Hole trajectory.
 *
 * Run with: node verify_kinematics.mjs
 */

import assert from 'node:assert/strict';
import {
  ROBOT_PARAMS,
  forwardKinematics,
  inverseKinematics,
  samplePegInHolePose,
  sampleFailAndRetryPose,
} from './kinematics.js';

function approx(actual, expected, tol = 1e-6, label = '') {
  assert.ok(
    Math.abs(actual - expected) <= tol,
    `${label}: expected ${expected}, got ${actual} (diff=${Math.abs(actual - expected)})`
  );
}

// 1. Zero-angle pose: [0, 0, 0, 0]
//    Flange O4 (cylinder base) at (600, 0, 150)
//    Cylinder COM at (650, 0, 150) -> 100 mm past wrist (matches Rev 3 2.51 N·m!)
//    Cylinder tip TCP at (700, 0, 150) -> 150 mm past wrist
const fkZero = forwardKinematics([0, 0, 0, 0]);
approx(fkZero.flange.x, 600, 1e-9, 'Zero pose flange X (L2+L3+L4 = 600 mm)');
approx(fkZero.cylinderCOM.x, 650, 1e-9, 'Zero pose cylinder COM X (650 mm -> 100 mm past wrist)');
approx(fkZero.endEffector.x, 700, 1e-9, 'Zero pose cylinder tip X (700 mm)');
approx(fkZero.endEffector.y, 0,   1e-9, 'Zero pose Y');
approx(fkZero.endEffector.z, 150, 1e-9, 'Zero pose Z (= d1)');

// 2. Vertical downward orientation check: phi = -90 deg -> X axis must be [0, 0, -1]
const fkVert = forwardKinematics([35, 60, -90, -60]);
approx(fkVert.endEffector.phiDeg, -90, 1e-9, 'Vertical pitch');
approx(fkVert.T.T0_TCP[0][0], 0,  1e-9, 'Vertical X_tcp.x');
approx(fkVert.T.T0_TCP[1][0], 0,  1e-9, 'Vertical X_tcp.y');
approx(fkVert.T.T0_TCP[2][0], -1, 1e-9, 'Vertical X_tcp.z (pointing straight down)');

// 3. FK(IK(target)) round-trip across diverse poses
const testTargets = [
  { x: 320, y: 120, z: 155, phi: -90, elbow: 'up' },  // Above hole
  { x: 320, y: 120, z: 35,  phi: -90, elbow: 'up' },  // Seated 60 mm in hole
  { x: -200, y: 250, z: 100, phi: -90, elbow: 'up' },
  { x: 300, y: -150, z: 180, phi: -90, elbow: 'down' },
  { x: 420, y: 0, z: 200, phi: -45, elbow: 'up' },
  { x: 700, y: 0, z: 150, phi: 0,   elbow: 'up' },    // Exact 700 mm horizontal tip stretch
  { x: 550, y: 0, z: 0,   phi: -90, elbow: 'up' },    // Exact 550 mm vertical reach at table Z=0! (d1 == Leff == 150)
];

for (const t of testTargets) {
  const ik = inverseKinematics(t.x, t.y, t.z, t.phi, t.elbow);
  assert.equal(ik.reachable, true, `Should be reachable: ${JSON.stringify(t)}`);
  assert.ok(ik.positionErrorMm < 1e-9, `Round-trip error too high: ${ik.positionErrorMm}`);
  approx(ik.fk.endEffector.phiDeg, t.phi, 1e-9, `Pitch match for ${JSON.stringify(t)}`);
}

// 4. Unreachable boundary checks
assert.equal(inverseKinematics(701, 0, 150, 0, 'up').reachable, false, '701 mm tip horizontal must be unreachable');
assert.equal(inverseKinematics(551, 0, 0, -90, 'up').reachable, false, '551 mm vertical insertion must be unreachable');

// 5. Full 90-degree transfer verification: Start (250, 250, 185; +45°) -> Hole (280, -280; -45°)
const startStation = { x: 250, y: 250, z: 185, phiDeg: -90 };
const hole = { x: 280, y: -280, holeTopZ: 95, insertDepth: 60, clearance: 60 };
for (let i = 0; i <= 100; i++) {
  const p = i / 100;
  const pose = samplePegInHolePose(p, hole, startStation);
  const ik = inverseKinematics(pose.x, pose.y, pose.z, pose.phiDeg, 'up');
  assert.equal(ik.reachable, true, `Trajectory step ${i}% must be reachable`);
  approx(ik.fk.endEffector.phiDeg, -90, 1e-9, `Strict vertical pitch at step ${i}%`);
  approx(ik.fk.T.T0_TCP[2][0], -1, 1e-9, `Cylinder strictly vertical at step ${i}%`);
  // During insert/dwell/extract (32%..78%), X and Y must stay locked on exact hole center!
  if (p >= 0.32 && p <= 0.78) {
    approx(ik.fk.endEffector.x, hole.x, 1e-9, `Zero X drift during insert/extract at ${i}%`);
    approx(ik.fk.endEffector.y, hole.y, 1e-9, `Zero Y drift during insert/extract at ${i}%`);
    const wristZ = ik.fk.jointPositions[3].z;
    const jawBottomZ = wristZ - 66;
    assert.ok(jawBottomZ > hole.holeTopZ + 10, `V-jaw clearance violation at step ${i}%: jawZ=${jawBottomZ}`);
  }
}

// 6. Out-of-Reach Fail & Retry scenario check
const failSample = sampleFailAndRetryPose(0.30);
const failIK = inverseKinematics(failSample.x, failSample.y, failSample.z, failSample.phiDeg, 'up');
assert.equal(failIK.reachable, false, 'Attempt 1 far hole (520, -260) must fail IK reachability');

const retrySeated = sampleFailAndRetryPose(0.76);
const retryIK = inverseKinematics(retrySeated.x, retrySeated.y, retrySeated.z, retrySeated.phiDeg, 'up');
assert.equal(retryIK.reachable, true, 'Attempt 2 relocated hole (430, -210) must succeed');
assert.ok(retryIK.positionErrorMm < 1e-9, 'Attempt 2 seated round-trip error < 1e-9 mm');

console.log('ALL CAD-SYNCED KINEMATICS TESTS PASSED');
console.log(`Params: d1=${ROBOT_PARAMS.d1}, L2=${ROBOT_PARAMS.L2}, L3=${ROBOT_PARAMS.L3}, L4=${ROBOT_PARAMS.L4} + Lcyl=${ROBOT_PARAMS.Lcyl} mm`);
console.log(`Zero pose -> Flange O4: (${fkZero.flange.x}, 0, ${fkZero.flange.z}) | COM: (${fkZero.cylinderCOM.x}, 0, ${fkZero.cylinderCOM.z}) | Tip TCP: (${fkZero.endEffector.x}, 0, ${fkZero.endEffector.z}) mm`);

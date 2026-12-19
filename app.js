/**
 * app.js — Connects UI controls, kinematics.js, and CAD-matched scene.js
 */

import {
  ROBOT_PARAMS,
  HOME_POSE,
  forwardKinematics,
  inverseKinematics,
  samplePegInHolePose,
  sampleFailAndRetryPose,
} from './kinematics.js';
import { RobotScene } from './scene.js';

const viewportEl = document.getElementById('viewport');
const robotScene = new RobotScene(viewportEl);

const state = {
  jointsDeg: [45.0, 62, -95, -57],
  selectedMatrix: 'T0_TCP',
  elbow: 'up',
  startPose: { x: 250, y: 250, z: 185, phiDeg: -90 }, // +45° azimuth, r = 353.6 mm
  ikTarget: { x: 280, y: -280, z: 155, phiDeg: -90 }, // -45° azimuth, r = 396.0 mm (exact 90° transfer!)
  hole: { x: 280, y: -280, holeTopZ: 95, insertDepth: 60, clearance: 60 },
  cycleMode: null, // 'normal' | 'fail-retry' | null
  cycleStartMs: 0,
  cycleDurationMs: 9000,
  failRetryDurationMs: 12000,
};

function fmt(n, digits = 3) {
  const val = Math.abs(n) < 1e-6 ? 0 : n;
  return val.toFixed(digits);
}

function renderMatrixHTML(M, label, formula) {
  let rowsHtml = '';
  for (let r = 0; r < 4; r++) {
    rowsHtml += '<tr>';
    for (let c = 0; c < 4; c++) {
      let cls = 'cell-bottom';
      let digits = 3;
      if (r < 3 && c < 3) {
        cls = 'cell-rot';
        digits = 3;
      } else if (r < 3 && c === 3) {
        cls = 'cell-pos';
        digits = 2;
      } else {
        digits = 0;
      }
      rowsHtml += `<td class="${cls}">${fmt(M[r][c], digits)}</td>`;
    }
    rowsHtml += '</tr>';
  }
  return `
    <div class="matrix-header">
      <span class="matrix-name">${label}</span>
      <span class="matrix-formula">${formula}</span>
    </div>
    <table class="matrix-grid"><tbody>${rowsHtml}</tbody></table>
    <div class="matrix-legend">
      <span><i class="dot rot"></i>Rotation 3×3</span>
      <span><i class="dot pos"></i>Position (mm)</span>
    </div>
  `;
}

function renderDHTable(dhTable) {
  const tbody = document.getElementById('dh-table-body');
  tbody.innerHTML =
    dhTable
      .map(
        (row) => `
      <tr>
        <td>J${row.joint}</td>
        <td>${row.name}</td>
        <td class="val-var">${fmt(row.thetaDeg, 1)}°</td>
        <td>${row.d}</td>
        <td>${row.a}</td>
        <td>${row.alphaDeg}°</td>
      </tr>`
      )
      .join('') +
    `
      <tr>
        <td>Tool</td>
        <td>Steel Cylinder (TCP)</td>
        <td>0.0°</td>
        <td>0</td>
        <td>${ROBOT_PARAMS.Lcyl}</td>
        <td>0°</td>
      </tr>`;
}

function renderSelectedMatrix(fk) {
  const map = {
    A1:     { M: fk.A.A1,     label: 'A₁ (Base → Shoulder)',          formula: 'Rot_z(θ₁)·Trans_z(150)·Rot_x(90°)' },
    A2:     { M: fk.A.A2,     label: 'A₂ (Shoulder → Elbow)',         formula: 'Rot_z(θ₂)·Trans_x(300)' },
    A3:     { M: fk.A.A3,     label: 'A₃ (Elbow → Wrist)',            formula: 'Rot_z(θ₃)·Trans_x(250)' },
    A4:     { M: fk.A.A4,     label: 'A₄ (Wrist → Cylinder Base)',    formula: 'Rot_z(θ₄)·Trans_x(50)' },
    T4_TCP: { M: fk.A.T4_TCP, label: 'T₄→TCP (Cylinder Offset)',      formula: 'Trans_x(100 mm)' },
    T01:    { M: fk.T.T01,    label: 'T₀¹ (Base → Shoulder)',         formula: 'A₁' },
    T02:    { M: fk.T.T02,    label: 'T₀² (Base → Elbow)',            formula: 'A₁ · A₂' },
    T03:    { M: fk.T.T03,    label: 'T₀³ (Base → Wrist)',            formula: 'A₁ · A₂ · A₃' },
    T04:    { M: fk.T.T04,    label: 'T₀⁴ (Base → Gripper/Cyl Base)', formula: 'A₁ · A₂ · A₃ · A₄' },
    T0_TCP: { M: fk.T.T0_TCP, label: 'T₀→TCP (Base → Cylinder Tip)',  formula: 'T₀⁴ · Trans_x(100)' },
  };
  const info = map[state.selectedMatrix] || map.T0_TCP;
  document.getElementById('matrix-display').innerHTML = renderMatrixHTML(info.M, info.label, info.formula);

  document.getElementById('live-t04-card').innerHTML = renderMatrixHTML(
    fk.T.T0_TCP,
    'Live T₀→TCP = T₀⁴ · Trans_x(100)',
    'Base → Cylinder Tip'
  );
}

function syncFKSliders() {
  state.jointsDeg.forEach((deg, i) => {
    const slider = document.getElementById(`j${i + 1}-slider`);
    const valEl = document.getElementById(`j${i + 1}-val`);
    if (slider) slider.value = deg.toFixed(1);
    if (valEl) valEl.textContent = `${fmt(deg, 1)}°`;
  });
}

function updateHUD(fk, ikInfo = null) {
  const { x, y, z, r, phiDeg } = fk.endEffector;
  document.getElementById('hud-x').textContent = `${fmt(x, 1)} mm`;
  document.getElementById('hud-y').textContent = `${fmt(y, 1)} mm`;
  document.getElementById('hud-z').textContent = `${fmt(z, 1)} mm`;
  document.getElementById('hud-r').textContent = `${fmt(r, 1)} mm`;
  document.getElementById('hud-phi').textContent = `${fmt(phiDeg, 1)}°`;

  const badge = document.getElementById('status-badge');
  if (ikInfo && !ikInfo.reachable) {
    badge.textContent = 'UNREACHABLE';
    badge.className = 'badge badge-err';
  } else if (ikInfo && ikInfo.nearSingularity) {
    badge.textContent = 'NEAR SINGULARITY';
    badge.className = 'badge badge-warn';
  } else {
    badge.textContent = 'REACHABLE';
    badge.className = 'badge badge-ok';
  }
}

function renderIKSteps(ik) {
  const el = document.getElementById('ik-steps-box');
  if (!ik) return;

  if (!ik.reachable) {
    el.innerHTML = `
      <div class="ik-error">${ik.reason}</div>
      <div class="ik-step-row"><span>r = √(x²+y²)</span><strong>${fmt(ik.steps.r, 2)} mm</strong></div>
      <div class="ik-step-row"><span>Wrist (r_w, z_w) [L_eff=150]</span><strong>(${fmt(ik.steps.rw, 1)}, ${fmt(ik.steps.zw, 1)}) mm</strong></div>
      <div class="ik-step-row"><span>cos(θ₃) = D</span><strong class="err-txt">${fmt(ik.steps.D, 4)} (|D| &gt; 1)</strong></div>
    `;
    return;
  }

  const [t1, t2, t3, t4] = ik.jointsDeg;
  const warnHtml = ik.limitViolations.length
    ? `<div class="ik-warn">Joint limit note: ${ik.limitViolations.join('; ')}</div>`
    : '';

  el.innerHTML = `
    ${warnHtml}
    <div class="ik-step-row"><span>1. Base yaw θ₁ = atan2(y, x)</span><strong>${fmt(t1, 2)}°</strong></div>
    <div class="ik-step-row"><span>2. Wrist (r_w, z_w) [L_eff=150]</span><strong>(${fmt(ik.steps.rw, 1)}, ${fmt(ik.steps.zw, 1)}) mm</strong></div>
    <div class="ik-step-row"><span>3. Law of Cosines D</span><strong>${fmt(ik.steps.D, 4)}</strong></div>
    <div class="ik-step-row"><span>4. Elbow θ₃ (${ik.elbow})</span><strong>${fmt(t3, 2)}°</strong></div>
    <div class="ik-step-row"><span>5. Shoulder θ₂</span><strong>${fmt(t2, 2)}°</strong></div>
    <div class="ik-step-row"><span>6. Wrist θ₄ = φ − θ₂ − θ₃</span><strong>${fmt(t4, 2)}°</strong></div>
    <div class="ik-step-row verify"><span>FK(IK) Round-Trip Error</span><strong>${ik.positionErrorMm.toExponential(2)} mm</strong></div>
  `;
}

function applyFK(jointsDeg, recordTrail = false) {
  state.jointsDeg = [...jointsDeg];
  const fk = forwardKinematics(state.jointsDeg, ROBOT_PARAMS);
  robotScene.updateFromFK(fk, recordTrail);
  syncFKSliders();
  renderDHTable(fk.dhTable);
  renderSelectedMatrix(fk);
  updateHUD(fk, null);
}

function applyIK(x, y, z, phiDeg, recordTrail = false) {
  state.ikTarget = { x, y, z, phiDeg };
  robotScene.setTargetMarker(x, y, z, true);

  const ik = inverseKinematics(x, y, z, phiDeg, state.elbow, ROBOT_PARAMS);
  renderIKSteps(ik);

  if (ik.reachable) {
    state.jointsDeg = [...ik.jointsDeg];
    robotScene.updateFromFK(ik.fk, recordTrail);
    syncFKSliders();
    renderDHTable(ik.fk.dhTable);
    renderSelectedMatrix(ik.fk);
    updateHUD(ik.fk, ik);
  } else {
    const currentFk = forwardKinematics(state.jointsDeg, ROBOT_PARAMS);
    updateHUD(currentFk, ik);
  }
  return ik;
}

// --- Tabs ---
document.querySelectorAll('.tab-btn').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.tab-btn').forEach((b) => b.classList.remove('active'));
    document.querySelectorAll('.tab-panel').forEach((p) => p.classList.remove('active'));
    btn.classList.add('active');
    document.getElementById(btn.dataset.tab).classList.add('active');
  });
});

// --- FK Sliders ---
for (let i = 0; i < 4; i++) {
  const slider = document.getElementById(`j${i + 1}-slider`);
  slider.addEventListener('input', () => {
    stopCycle();
    robotScene.setTargetMarker(0, 0, 0, false);
    const next = [...state.jointsDeg];
    next[i] = parseFloat(slider.value);
    applyFK(next, false);
  });
}

// --- FK Presets ---
document.getElementById('pose-ready').addEventListener('click', () => {
  stopCycle();
  applyIK(state.hole.x, state.hole.y, state.hole.holeTopZ + state.hole.clearance, -90, false);
});
document.getElementById('pose-zero').addEventListener('click', () => {
  stopCycle();
  robotScene.setTargetMarker(0, 0, 0, false);
  applyFK([0, 0, 0, 0], false);
});
document.getElementById('pose-home').addEventListener('click', () => {
  stopCycle();
  robotScene.setTargetMarker(0, 0, 0, false);
  applyFK([0, 55, -80, -65], false);
});

// --- Initial Gripper Position (Start Station) Controls ---
function readStartInputs(moveArm = true) {
  stopCycle();
  const sx = parseFloat(document.getElementById('start-x').value) || 0;
  const sy = parseFloat(document.getElementById('start-y').value) || 0;
  const sz = parseFloat(document.getElementById('start-z').value) || 185;
  state.startPose = { x: sx, y: sy, z: sz, phiDeg: -90 };
  robotScene.setStartPosition(sx, sy);
  if (moveArm) {
    robotScene.clearTrail();
    const ik = applyIK(sx, sy, sz, -90, false);
    phaseLabel.textContent = ik.reachable
      ? `Start (${sx}, ${sy}, ${sz}) → Target Hole (${state.hole.x}, ${state.hole.y}) — Ready`
      : `Start (${sx}, ${sy}, ${sz}) is OUT OF REACH!`;
    phaseLabel.classList.toggle('phase-fail', !ik.reachable);
    phaseLabel.classList.toggle('phase-ok', ik.reachable);
  }
}
['start-x', 'start-y', 'start-z'].forEach((id) => {
  document.getElementById(id).addEventListener('input', () => readStartInputs(true));
});
document.getElementById('btn-go-start').addEventListener('click', () => readStartInputs(true));

// --- IK Inputs ---
const ikInputs = ['ik-x', 'ik-y', 'ik-z', 'ik-phi'];
function readIKInputsAndSolve() {
  stopCycle();
  const x = parseFloat(document.getElementById('ik-x').value) || 0;
  const y = parseFloat(document.getElementById('ik-y').value) || 0;
  const z = parseFloat(document.getElementById('ik-z').value) || 0;
  const phi = parseFloat(document.getElementById('ik-phi').value) || 0;
  state.hole.x = x;
  state.hole.y = y;
  robotScene.setHolePosition(x, y);
  applyIK(x, y, z, phi, false);
}
ikInputs.forEach((id) => {
  document.getElementById(id).addEventListener('input', readIKInputsAndSolve);
});

document.getElementById('elbow-select').addEventListener('change', (e) => {
  state.elbow = e.target.value;
  applyIK(state.ikTarget.x, state.ikTarget.y, state.ikTarget.z, state.ikTarget.phiDeg, false);
});

// --- Quick Hole Destination Presets ---
document.querySelectorAll('.hole-preset').forEach((btn) => {
  btn.addEventListener('click', () => {
    stopCycle();
    const x = parseFloat(btn.dataset.x);
    const y = parseFloat(btn.dataset.y);
    const z = state.hole.holeTopZ + state.hole.clearance;
    document.getElementById('ik-x').value = x;
    document.getElementById('ik-y').value = y;
    document.getElementById('ik-z').value = z;
    document.getElementById('ik-phi').value = -90;
    state.hole.x = x;
    state.hole.y = y;
    robotScene.setHolePosition(x, y);
    robotScene.clearTrail();
    const ik = applyIK(x, y, z, -90, false);
    phaseLabel.textContent = ik.reachable
      ? `Hole moved to (${x}, ${y}) · r=${Math.hypot(x, y).toFixed(1)} mm — Ready`
      : `Hole at (${x}, ${y}) · r=${Math.hypot(x, y).toFixed(1)} mm — OUT OF REACH!`;
    phaseLabel.classList.toggle('phase-fail', !ik.reachable);
    phaseLabel.classList.toggle('phase-ok', ik.reachable);
  });
});

// --- Matrix Selector ---
document.querySelectorAll('.mat-chip').forEach((chip) => {
  chip.addEventListener('click', () => {
    document.querySelectorAll('.mat-chip').forEach((c) => c.classList.remove('active'));
    chip.classList.add('active');
    state.selectedMatrix = chip.dataset.mat;
    renderSelectedMatrix(forwardKinematics(state.jointsDeg, ROBOT_PARAMS));
  });
});

// --- Viewport Toggles & Camera ---
document.getElementById('toggle-frames').addEventListener('change', (e) => {
  robotScene.setShowFrames(e.target.checked);
});
document.getElementById('toggle-workspace').addEventListener('change', (e) => {
  robotScene.setShowWorkspace(e.target.checked);
});
document.getElementById('cam-iso').addEventListener('click', () => robotScene.setCameraPreset('iso'));
document.getElementById('cam-side').addEventListener('click', () => robotScene.setCameraPreset('side'));
document.getElementById('cam-top').addEventListener('click', () => robotScene.setCameraPreset('top'));
document.getElementById('clear-trail').addEventListener('click', () => robotScene.clearTrail());

// --- Peg-in-Hole Insertion & Extraction + Fail-and-Retry Cycle ---
const playBtn = document.getElementById('btn-play-cycle');
const failRetryBtn = document.getElementById('btn-play-fail-retry');
const phaseLabel = document.getElementById('cycle-phase');

function stopCycle() {
  state.cycleMode = null;
  playBtn.textContent = '▶ Play Insert & Extract Cycle';
  playBtn.classList.remove('playing');
  failRetryBtn.textContent = '⚠ Demo: Out-of-Reach Fail & Retry';
  failRetryBtn.classList.remove('playing');
  phaseLabel.classList.remove('phase-fail', 'phase-ok');
}

playBtn.addEventListener('click', () => {
  if (state.cycleMode === 'normal') {
    stopCycle();
    return;
  }
  stopCycle();
  state.hole.x = parseFloat(document.getElementById('ik-x').value) || 320;
  state.hole.y = parseFloat(document.getElementById('ik-y').value) || 120;
  robotScene.setHolePosition(state.hole.x, state.hole.y);
  robotScene.clearTrail();

  state.cycleMode = 'normal';
  state.cycleStartMs = performance.now();
  playBtn.textContent = '⏹ Stop Cycle';
  playBtn.classList.add('playing');
});

failRetryBtn.addEventListener('click', () => {
  if (state.cycleMode === 'fail-retry') {
    stopCycle();
    return;
  }
  stopCycle();
  robotScene.clearTrail();
  state.cycleMode = 'fail-retry';
  state.cycleStartMs = performance.now();
  failRetryBtn.textContent = '⏹ Stop Fail & Retry Demo';
  failRetryBtn.classList.add('playing');
});

function tickCycle(now) {
  if (state.cycleMode === 'normal') {
    const elapsed = (now - state.cycleStartMs) % state.cycleDurationMs;
    const progress = elapsed / state.cycleDurationMs;
    const pose = samplePegInHolePose(progress, state.hole, state.startPose);

    document.getElementById('ik-z').value = pose.z.toFixed(1);
    document.getElementById('ik-phi').value = pose.phiDeg.toFixed(0);
    phaseLabel.textContent = pose.phase;
    phaseLabel.classList.remove('phase-fail', 'phase-ok');

    applyIK(pose.x, pose.y, pose.z, pose.phiDeg, true);
  } else if (state.cycleMode === 'fail-retry') {
    const elapsed = (now - state.cycleStartMs) % state.failRetryDurationMs;
    const progress = elapsed / state.failRetryDurationMs;
    const pose = sampleFailAndRetryPose(progress, state.startPose);

    state.hole.x = pose.holeX;
    state.hole.y = pose.holeY;
    robotScene.setHolePosition(pose.holeX, pose.holeY);

    document.getElementById('ik-x').value = pose.x.toFixed(1);
    document.getElementById('ik-y').value = pose.y.toFixed(1);
    document.getElementById('ik-z').value = pose.z.toFixed(1);
    document.getElementById('ik-phi').value = pose.phiDeg.toFixed(0);
    phaseLabel.textContent = pose.phase;
    phaseLabel.classList.toggle('phase-fail', pose.statusType === 'fail');
    phaseLabel.classList.toggle('phase-ok', pose.statusType === 'ok');

    const ik = applyIK(pose.x, pose.y, pose.z, pose.phiDeg, pose.statusType !== 'fail');
    if (!ik.reachable) {
      // Visually extend arm to its physical boundary along the same azimuth so the jury sees it fall short!
      const az = Math.atan2(pose.y, pose.x);
      const maxR = Math.sqrt(Math.max(100, 548 * 548 - pose.z * pose.z));
      const clamped = inverseKinematics(maxR * Math.cos(az), maxR * Math.sin(az), pose.z, -90, state.elbow, ROBOT_PARAMS);
      if (clamped.reachable) {
        state.jointsDeg = [...clamped.jointsDeg];
        robotScene.updateFromFK(clamped.fk, false);
        syncFKSliders();
        renderDHTable(clamped.fk.dhTable);
        renderSelectedMatrix(clamped.fk);
        updateHUD(clamped.fk, ik); // Keep UNREACHABLE badge visible!
      }
    }
  }
  requestAnimationFrame(tickCycle);
}

// Initialize with Start Station at (250, 250, 185) (+45°) and Target Hole at (280, -280) (-45°) -> 90° transfer!
robotScene.setStartPosition(state.startPose.x, state.startPose.y);
robotScene.setHolePosition(state.hole.x, state.hole.y);
applyIK(state.startPose.x, state.startPose.y, state.startPose.z, state.startPose.phiDeg, false);
phaseLabel.textContent = `Start (250, 250, 185 · +45°) → Hole (280, −280 · −45°) [90° Transfer]`;
requestAnimationFrame(tickCycle);

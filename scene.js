/**
 * scene.js — Three.js 3D viewport matched to GateIn_4Axis_Articulated.STEP
 *
 * Exact SolidWorks STEP Geometry Reproduced:
 *   - 01_Base_Plate:           210 × 180 × 50 mm aluminum plate + Ø118 mm yaw housing
 *   - 02_Yaw_Turntable:        Ø124 × 20 mm turntable
 *   - 03_Shoulder_Column:      80 × 88 mm twin-clevis column rising to Z = 150 mm + 10_Shoulder_Drive (64×64×80)
 *   - 04_Upper_Arm_300:        Twin 10 × 64 mm 6061-T6 side plates (44 mm gap) + twin 5 mm internal stiffening webs
 *                              + 11_Elbow_Drive (56×56×70) mounted at X = 300 mm
 *   - 05_Forearm_250:          Twin 9 × 50 mm 6061-T6 side plates (26 mm gap) + twin 5 mm internal stiffening webs
 *                              + 12_Wrist_Drive (42×42×52) mounted at X = 250 mm
 *   - 06_Wrist_Pitch_Carrier:  0 → 33 mm from wrist pivot (22 × 18 mm neck + Ø36 mm hub)
 *   - 07_Gripper_Block:        33 → 66 mm (87 × 39 mm body + V-jaws gripping top 16 mm of cylinder)
 *   - 08_Steel_Cylinder:       Ø63.68 × 100 mm AISI 1045 steel cylinder (50 → 150 mm from wrist pivot)
 *
 * Coordinate Conversion (Robotics Z-up -> Three.js Y-up, right-handed -90 deg about X):
 *   X_t =  X_r,   Y_t =  Z_r,   Z_t = -Y_r
 */

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { extractAxes, extractPosition } from './kinematics.js';

export function robotToThree(x, y, z) {
  return new THREE.Vector3(x, z, -y);
}

/**
 * Convert a 4x4 robot DH matrix (Z-up) into a Three.js Matrix4 (Y-up).
 * Local group coordinates inside an object driven by this matrix match the DH frame directly:
 *   local +X = DH X_i,  local +Y = DH Y_i,  local +Z = DH Z_i (joint axis).
 */
function dhFrameToThreeMatrix4(T) {
  const pos = extractPosition(T);
  const { xAxis, yAxis, zAxis } = extractAxes(T);

  const vx = robotToThree(xAxis[0], xAxis[1], xAxis[2]).normalize();
  const vy = robotToThree(yAxis[0], yAxis[1], yAxis[2]).normalize();
  const vz = robotToThree(zAxis[0], zAxis[1], zAxis[2]).normalize();
  const p = robotToThree(pos.x, pos.y, pos.z);

  const m = new THREE.Matrix4();
  m.makeBasis(vx, vy, vz);
  m.setPosition(p);
  return m;
}

function createFrameTriad(axisLength = 58) {
  const group = new THREE.Group();
  const headLen = axisLength * 0.22;
  const headWidth = axisLength * 0.11;

  group.add(new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), axisLength, 0xff4d4f, headLen, headWidth));
  group.add(new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), axisLength, 0x38d399, headLen, headWidth));
  group.add(new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), axisLength, 0x3b82f6, headLen, headWidth));
  return group;
}

/**
 * Build a machined 6061-T6 twin-plate box-braced link in DH Frame {i} coordinates:
 *   Note: in Standard DH, link i spans from joint i at local (-L, 0, 0) to joint i+1 at local (0, 0, 0)
 *   along local +X_i, with joint rotation axes along local Z_i.
 */
function createTwinPlateLink({
  length,
  plateHeight,
  plateThick,
  innerGap,
  webThick,
  webOffsetY,
  slotHeight,
  shaftDia,
  driveSize,
  materials,
}) {
  const group = new THREE.Group();
  const halfGap = innerGap / 2;
  const zSide = halfGap + plateThick / 2;

  // Build each side plate with upper/lower rails around the lightening slot + rounded end bosses
  const bossRadius = plateHeight / 2;
  const railHeight = (plateHeight - slotHeight) / 2;
  const railCenterY = (slotHeight + railHeight) / 2;
  const slotSpan = length - 105; // matches X=55..250 (upper) & X=55..200 (forearm)

  for (const sign of [-1, 1]) {
    const z = sign * zSide;

    // Rounded end bosses at proximal (-length) and distal (0)
    const bossGeo = new THREE.CylinderGeometry(bossRadius, bossRadius, plateThick, 28);
    bossGeo.rotateX(Math.PI / 2); // Align cylinder axis with local Z (joint axis)
    const bossProx = new THREE.Mesh(bossGeo, materials.alu6061);
    bossProx.position.set(-length, 0, z);
    bossProx.castShadow = true;
    bossProx.receiveShadow = true;
    group.add(bossProx);

    const bossDist = new THREE.Mesh(bossGeo, materials.alu6061);
    bossDist.position.set(0, 0, z);
    bossDist.castShadow = true;
    bossDist.receiveShadow = true;
    group.add(bossDist);

    // Solid end transitions flanking the central lightening slot
    const endPadLen = Math.max(20, (length - slotSpan) / 2);
    const padGeo = new THREE.BoxGeometry(endPadLen, plateHeight, plateThick);
    const padProx = new THREE.Mesh(padGeo, materials.alu6061);
    padProx.position.set(-length + endPadLen / 2, 0, z);
    padProx.castShadow = true;
    group.add(padProx);

    const padDist = new THREE.Mesh(padGeo, materials.alu6061);
    padDist.position.set(-endPadLen / 2, 0, z);
    padDist.castShadow = true;
    group.add(padDist);

    // Top and bottom side-plate rails framing the central lightening slot
    const railGeo = new THREE.BoxGeometry(slotSpan, railHeight, plateThick);
    const railTop = new THREE.Mesh(railGeo, materials.alu6061);
    railTop.position.set(-length / 2, railCenterY, z);
    railTop.castShadow = true;
    group.add(railTop);

    const railBot = new THREE.Mesh(railGeo, materials.alu6061);
    railBot.position.set(-length / 2, -railCenterY, z);
    railBot.castShadow = true;
    group.add(railBot);
  }

  // Two internal horizontal 5 mm stiffening webs connecting the two side plates
  const webLen = length - 87; // matches X=46..259 (upper) & X=46..209 (forearm)
  const webGeo = new THREE.BoxGeometry(webLen, webThick, innerGap);
  for (const sign of [-1, 1]) {
    const web = new THREE.Mesh(webGeo, materials.aluWeb);
    web.position.set(-length / 2, sign * webOffsetY, 0);
    web.castShadow = true;
    group.add(web);
  }

  // Steel pivot shaft journal at proximal joint (-length, 0, 0)
  const shaftLen = innerGap + 2 * plateThick + 22;
  const shaftGeo = new THREE.CylinderGeometry(shaftDia / 2, shaftDia / 2, shaftLen, 24);
  shaftGeo.rotateX(Math.PI / 2);
  const shaft = new THREE.Mesh(shaftGeo, materials.steelShaft);
  shaft.position.set(-length, 0, 0);
  shaft.castShadow = true;
  group.add(shaft);

  // Servo Drive envelope mounted at distal joint (0, 0, +Z side) matching 11_Elbow_Drive / 12_Wrist_Drive
  if (driveSize) {
    const [dw, dh, dl] = driveSize;
    const driveGeo = new THREE.BoxGeometry(dw, dh, dl);
    const drive = new THREE.Mesh(driveGeo, materials.driveMotor);
    drive.position.set(0, 0, halfGap + plateThick + dl / 2);
    drive.castShadow = true;
    group.add(drive);
  }

  return group;
}

export class RobotScene {
  constructor(container) {
    this.container = container;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x0b101b);

    const w = container.clientWidth || 800;
    const h = container.clientHeight || 600;

    this.camera = new THREE.PerspectiveCamera(42, w / h, 5, 4500);
    this.camera.position.set(740, 520, 740);

    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setSize(w, h);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    container.appendChild(this.renderer.domElement);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.07;
    this.controls.target.set(170, 160, -40);
    this.controls.update();

    // Lighting
    const hemi = new THREE.HemisphereLight(0xe0f2fe, 0x1e293b, 0.95);
    this.scene.add(hemi);

    const keyLight = new THREE.DirectionalLight(0xffffff, 1.4);
    keyLight.position.set(550, 950, 500);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.set(1024, 1024);
    keyLight.shadow.camera.near = 100;
    keyLight.shadow.camera.far = 2400;
    const d = 800;
    keyLight.shadow.camera.left = -d;
    keyLight.shadow.camera.right = d;
    keyLight.shadow.camera.top = d;
    keyLight.shadow.camera.bottom = -d;
    this.scene.add(keyLight);

    const rimLight = new THREE.DirectionalLight(0x60a5fa, 0.5);
    rimLight.position.set(-550, 380, -450);
    this.scene.add(rimLight);

    this._buildWorkbench();
    this._buildWorkspaceRings();
    this._buildRobotMesh();
    this._buildStartPad();
    this._buildHoleFixture();
    this._buildDHFrames();
    this._buildTargetMarker();

    this.trailPoints = [];
    this.maxTrailPoints = 180;
    const trailGeo = new THREE.BufferGeometry();
    const trailMat = new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.85 });
    this.trailLine = new THREE.Line(trailGeo, trailMat);
    this.scene.add(this.trailLine);

    window.addEventListener('resize', () => this.resize());
    this._animate();
  }

  _buildWorkbench() {
    const floorGeo = new THREE.PlaneGeometry(2000, 2000);
    const floorMat = new THREE.MeshStandardMaterial({
      color: 0x0f172a,
      roughness: 0.88,
      metalness: 0.1,
    });
    const floor = new THREE.Mesh(floorGeo, floorMat);
    floor.rotation.x = -Math.PI / 2;
    floor.position.y = -0.5;
    floor.receiveShadow = true;
    this.scene.add(floor);

    const grid = new THREE.GridHelper(1600, 32, 0x334155, 0x1e293b);
    this.scene.add(grid);
  }

  _buildWorkspaceRings() {
    this.workspaceGroup = new THREE.Group();

    const makeRing = (radius, color, opacity) => {
      const pts = [];
      const segments = 96;
      for (let i = 0; i <= segments; i++) {
        const a = (i / segments) * Math.PI * 2;
        pts.push(new THREE.Vector3(Math.cos(a) * radius, 1.5, -Math.sin(a) * radius));
      }
      const geo = new THREE.BufferGeometry().setFromPoints(pts);
      const mat = new THREE.LineBasicMaterial({ color, transparent: true, opacity });
      return new THREE.Line(geo, mat);
    };

    // 600 mm arm-flange horizontal stretch (L2+L3+L4)
    this.workspaceGroup.add(makeRing(600, 0x64748b, 0.5));
    // 550 mm vertical-insertion reach (L2+L3; exact at Z_tip = 0 because d1 = Leff = 150 mm!)
    this.workspaceGroup.add(makeRing(550, 0x38bdf8, 0.7));
    // 150 mm inner singularity clearance ring
    this.workspaceGroup.add(makeRing(150, 0xf59e0b, 0.45));

    this.scene.add(this.workspaceGroup);
  }

  _buildRobotMesh() {
    const materials = {
      baseAlu:    new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.65, roughness: 0.35 }),
      alu6061:    new THREE.MeshStandardMaterial({ color: 0xcbd5e1, metalness: 0.72, roughness: 0.28 }),
      aluWeb:     new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.68, roughness: 0.34 }),
      steelShaft: new THREE.MeshStandardMaterial({ color: 0x64748b, metalness: 0.85, roughness: 0.22 }),
      driveMotor: new THREE.MeshStandardMaterial({ color: 0x1e293b, metalness: 0.45, roughness: 0.45 }),
      gripper:    new THREE.MeshStandardMaterial({ color: 0xf97316, metalness: 0.35, roughness: 0.38 }),
      aisi1045:   new THREE.MeshStandardMaterial({ color: 0x38bdf8, metalness: 0.75, roughness: 0.22 }),
    };

    // === A1: Stationary Base (01_Base_Plate: 210 × 180 × 50 mm + Ø118 mm bearing boss) ===
    const basePlate = new THREE.Mesh(new THREE.BoxGeometry(210, 18, 180), materials.baseAlu);
    basePlate.position.set(0, 9, 0);
    basePlate.castShadow = true;
    basePlate.receiveShadow = true;
    this.scene.add(basePlate);

    const yawHousing = new THREE.Mesh(new THREE.CylinderGeometry(59, 62, 32, 36), materials.baseAlu);
    yawHousing.position.set(0, 18 + 16, 0); // Top at Z_robot = 50 mm
    yawHousing.castShadow = true;
    yawHousing.receiveShadow = true;
    this.scene.add(yawHousing);

    // 4 Corner mounting bolts at (±84, ±69) matching STEP
    const boltGeo = new THREE.CylinderGeometry(5.5, 5.5, 6, 16);
    for (const bx of [-84, 84]) {
      for (const bz of [-69, 69]) {
        const bolt = new THREE.Mesh(boltGeo, materials.steelShaft);
        bolt.position.set(bx, 20, bz);
        this.scene.add(bolt);
      }
    }

    // === A2: Rotating Column attached to Frame {1} (Origin at Shoulder Z=150, +Y1 points UP!) ===
    this.columnGroup = new THREE.Group();
    // 02_Yaw_Turntable (Ø124 × 20 mm) at y1 = -100 mm (Z_robot = 50 mm)
    const turntable = new THREE.Mesh(new THREE.CylinderGeometry(62, 62, 16, 36), materials.aluWeb);
    turntable.position.set(0, -92, 0);
    turntable.castShadow = true;
    this.columnGroup.add(turntable);

    // 03_Shoulder_Column twin clevis walls rising from turntable to shoulder pivot (y1 = -92..0)
    const colBack = new THREE.Mesh(new THREE.BoxGeometry(80, 92, 16), materials.alu6061);
    colBack.position.set(0, -46, 0);
    colBack.castShadow = true;
    this.columnGroup.add(colBack);

    const colEarGeo = new THREE.BoxGeometry(68, 92, 11);
    const earPos = new THREE.Mesh(colEarGeo, materials.alu6061);
    earPos.position.set(0, -46, 37.5);
    earPos.castShadow = true;
    this.columnGroup.add(earPos);

    const earNeg = new THREE.Mesh(colEarGeo, materials.alu6061);
    earNeg.position.set(0, -46, -37.5);
    earNeg.castShadow = true;
    this.columnGroup.add(earNeg);

    // 10_Shoulder_Drive (64 × 64 × 80 mm) mounted on -Z1 side of shoulder column
    const shDrive = new THREE.Mesh(new THREE.BoxGeometry(64, 64, 80), materials.driveMotor);
    shDrive.position.set(0, 0, -43 - 40);
    shDrive.castShadow = true;
    this.columnGroup.add(shDrive);
    this.scene.add(this.columnGroup);

    // === A3: 04_Upper_Arm_300 + 11_Elbow_Drive (attached to Frame {2}) ===
    this.upperArmGroup = createTwinPlateLink({
      length: 300,
      plateHeight: 64,
      plateThick: 10,
      innerGap: 44,
      webThick: 5,
      webOffsetY: 21.5,
      slotHeight: 20,
      shaftDia: 24,
      driveSize: [56, 56, 70],
      materials,
    });
    this.scene.add(this.upperArmGroup);

    // === A4: 05_Forearm_250 + 12_Wrist_Drive (attached to Frame {3}) ===
    this.forearmGroup = createTwinPlateLink({
      length: 250,
      plateHeight: 50,
      plateThick: 9,
      innerGap: 26,
      webThick: 5,
      webOffsetY: 16.5,
      slotHeight: 16,
      shaftDia: 20,
      driveSize: [42, 42, 52],
      materials,
    });
    this.scene.add(this.forearmGroup);

    // === A5: Wrist Carrier + Gripper V-Jaws + Ø63.68×100 mm Steel Cylinder (attached to Frame {4}) ===
    // In Frame {4}: wrist pivot is at (-50, 0, 0), cylinder base is at (0, 0, 0),
    // cylinder COM is at (+50, 0, 0), and cylinder bottom insertion tip (TCP) is at (+100, 0, 0)!
    this.endEffectorGroup = new THREE.Group();

    // 06_Wrist_Pitch_Carrier: Ø36 mm hub at (-50, 0, 0) + 18 × 22 mm neck (-50 -> -17)
    const wristHubGeo = new THREE.CylinderGeometry(18, 18, 26, 24);
    wristHubGeo.rotateX(Math.PI / 2);
    const wristHub = new THREE.Mesh(wristHubGeo, materials.alu6061);
    wristHub.position.set(-50, 0, 0);
    wristHub.castShadow = true;
    this.endEffectorGroup.add(wristHub);

    const wristShaftGeo = new THREE.CylinderGeometry(8, 8, 44, 20);
    wristShaftGeo.rotateX(Math.PI / 2);
    const wristShaft = new THREE.Mesh(wristShaftGeo, materials.steelShaft);
    wristShaft.position.set(-50, 0, 0);
    this.endEffectorGroup.add(wristShaft);

    const wristNeck = new THREE.Mesh(new THREE.BoxGeometry(20, 18, 22), materials.alu6061);
    wristNeck.position.set(-27, 0, 0);
    wristNeck.castShadow = true;
    this.endEffectorGroup.add(wristNeck);

    // 07_Gripper_Block: base flange (-17 -> -8, 87×39 mm) + twin V-jaws (-8 -> +16, gripping top 16 mm of cylinder!)
    const gripperBase = new THREE.Mesh(new THREE.BoxGeometry(9, 87, 39), materials.gripper);
    gripperBase.position.set(-12.5, 0, 0);
    gripperBase.castShadow = true;
    this.endEffectorGroup.add(gripperBase);

    const jawGeo = new THREE.BoxGeometry(24, 15, 36);
    const jawTop = new THREE.Mesh(jawGeo, materials.gripper);
    jawTop.position.set(4, 34.5, 0); // Spans x = -8..+16 (top 16 mm of cylinder!)
    jawTop.castShadow = true;
    this.endEffectorGroup.add(jawTop);

    const jawBot = new THREE.Mesh(jawGeo, materials.gripper);
    jawBot.position.set(4, -34.5, 0);
    jawBot.castShadow = true;
    this.endEffectorGroup.add(jawBot);

    // 08_Steel_Cylinder: Ø63.68 mm × 100.0 mm AISI 1045 Steel Cylinder (2.500 kg)
    // Spans x = 0 mm (O4) to x = +100 mm (TCP insertion tip!)
    const cylGeo = new THREE.CylinderGeometry(31.84, 31.84, 100, 36);
    cylGeo.rotateZ(-Math.PI / 2); // Align cylinder axis along +X4
    const cylMesh = new THREE.Mesh(cylGeo, materials.aisi1045);
    cylMesh.position.set(50, 0, 0); // COM at +50 mm from O4 (= 100 mm from wrist pivot!)
    cylMesh.castShadow = true;
    cylMesh.receiveShadow = true;
    this.endEffectorGroup.add(cylMesh);

    // Subtle metallic band at cylinder COM (+50) and bright yellow TCP marker at insertion tip (+100)
    const comBandGeo = new THREE.CylinderGeometry(32.1, 32.1, 2.5, 36);
    comBandGeo.rotateZ(-Math.PI / 2);
    const comBand = new THREE.Mesh(comBandGeo, new THREE.MeshBasicMaterial({ color: 0xfacc15 }));
    comBand.position.set(50, 0, 0);
    this.endEffectorGroup.add(comBand);

    const tcpDot = new THREE.Mesh(
      new THREE.SphereGeometry(4, 16, 16),
      new THREE.MeshBasicMaterial({ color: 0xfef08a })
    );
    tcpDot.position.set(100, 0, 0);
    this.endEffectorGroup.add(tcpDot);

    this.scene.add(this.endEffectorGroup);
  }

  _buildStartPad() {
    // Visual green/emerald Start / Pick Station pad on the workbench under the initial gripper pose
    this.startPadGroup = new THREE.Group();
    const padMesh = new THREE.Mesh(
      new THREE.CylinderGeometry(42, 46, 8, 32),
      new THREE.MeshStandardMaterial({ color: 0x065f46, metalness: 0.35, roughness: 0.55 })
    );
    padMesh.position.y = 4;
    padMesh.receiveShadow = true;
    this.startPadGroup.add(padMesh);

    const ringGeo = new THREE.RingGeometry(34, 41, 32);
    ringGeo.rotateX(-Math.PI / 2);
    const ringMesh = new THREE.Mesh(
      ringGeo,
      new THREE.MeshBasicMaterial({ color: 0x34d399, side: THREE.DoubleSide })
    );
    ringMesh.position.y = 8.4;
    this.startPadGroup.add(ringMesh);

    this.scene.add(this.startPadGroup);
    this.setStartPosition(250, 250);
  }

  setStartPosition(x, y) {
    this.startPadGroup.position.copy(robotToThree(x, y, 0));
  }

  _buildHoleFixture() {
    this.fixtureGroup = new THREE.Group();

    // Sized for the exact Ø63.68 mm steel cylinder: Ø67 mm bore (1.66 mm radial clearance)
    // Block height = 95 mm, bore depth = 65 mm -> cylinder inserts 60 mm cleanly with 24 mm jaw clearance!
    const blockHeight = 95;
    const boreDepth = 65;
    const boreRadius = 33.5;

    const blockMat = new THREE.MeshStandardMaterial({
      color: 0x475569,
      metalness: 0.4,
      roughness: 0.55,
      transparent: true,
      opacity: 0.55, // Translucent so jury clearly watches the Ø63.7 mm steel cylinder slide inside
    });

    const outerMesh = new THREE.Mesh(new THREE.CylinderGeometry(58, 62, blockHeight, 40), blockMat);
    outerMesh.position.y = blockHeight / 2;
    outerMesh.receiveShadow = true;
    this.fixtureGroup.add(outerMesh);

    const boreMesh = new THREE.Mesh(
      new THREE.CylinderGeometry(boreRadius, boreRadius, boreDepth, 36, 1, true),
      new THREE.MeshStandardMaterial({ color: 0x020617, side: THREE.DoubleSide, roughness: 0.9 })
    );
    boreMesh.position.y = blockHeight - boreDepth / 2 + 0.3;
    this.fixtureGroup.add(boreMesh);

    // Lead-in chamfer highlight ring at hole entrance (Z = 95 mm)
    const rimGeo = new THREE.RingGeometry(boreRadius, boreRadius + 5, 36);
    rimGeo.rotateX(-Math.PI / 2);
    const rimMesh = new THREE.Mesh(rimGeo, new THREE.MeshBasicMaterial({ color: 0x38bdf8, side: THREE.DoubleSide }));
    rimMesh.position.y = blockHeight + 0.6;
    this.fixtureGroup.add(rimMesh);

    this.scene.add(this.fixtureGroup);
    this.setHolePosition(320, 120);
  }

  _buildDHFrames() {
    this.framesGroup = new THREE.Group();
    this.frameTriads = [];
    // Frames {0}, {1}, {2}, {3}, {4} (cylinder base), {TCP} (cylinder tip)
    for (let i = 0; i < 6; i++) {
      const size = i === 0 ? 80 : i === 5 ? 48 : 58;
      const triad = createFrameTriad(size);
      this.framesGroup.add(triad);
      this.frameTriads.push(triad);
    }
    this.scene.add(this.framesGroup);
  }

  _buildTargetMarker() {
    const geo = new THREE.OctahedronGeometry(8, 0);
    const mat = new THREE.MeshBasicMaterial({ color: 0xf43f5e, wireframe: true });
    this.targetMarker = new THREE.Mesh(geo, mat);
    this.targetMarker.visible = false;
    this.scene.add(this.targetMarker);
  }

  setHolePosition(x, y) {
    this.fixtureGroup.position.copy(robotToThree(x, y, 0));
  }

  setTargetMarker(x, y, z, visible = true) {
    this.targetMarker.position.copy(robotToThree(x, y, z));
    this.targetMarker.visible = visible;
  }

  setShowFrames(show) {
    this.framesGroup.visible = show;
  }

  setShowWorkspace(show) {
    this.workspaceGroup.visible = show;
  }

  clearTrail() {
    this.trailPoints = [];
    this.trailLine.geometry.setFromPoints([]);
  }

  setCameraPreset(preset) {
    if (preset === 'iso') {
      this.camera.position.set(740, 520, 740);
      this.controls.target.set(170, 160, -40);
    } else if (preset === 'side') {
      this.camera.position.set(220, 240, 980);
      this.controls.target.set(220, 160, 0);
    } else if (preset === 'top') {
      this.camera.position.set(170, 1150, 10);
      this.controls.target.set(170, 0, 0);
    }
    this.controls.update();
  }

  /**
   * Drive every rigid subassembly directly from its exact 4x4 DH matrix!
   */
  updateFromFK(fkResult, recordTrail = false) {
    const setGroupMatrix = (grp, T) => {
      grp.matrixAutoUpdate = false;
      grp.matrix.copy(dhFrameToThreeMatrix4(T));
    };

    setGroupMatrix(this.columnGroup, fkResult.T.T01);
    setGroupMatrix(this.upperArmGroup, fkResult.T.T02);
    setGroupMatrix(this.forearmGroup, fkResult.T.T03);
    setGroupMatrix(this.endEffectorGroup, fkResult.T.T04);

    fkResult.frames.forEach((T, idx) => {
      if (this.frameTriads[idx]) {
        setGroupMatrix(this.frameTriads[idx], T);
      }
    });

    if (recordTrail) {
      const tip = fkResult.endEffector;
      const pTip = robotToThree(tip.x, tip.y, tip.z);
      const last = this.trailPoints[this.trailPoints.length - 1];
      if (!last || last.distanceTo(pTip) > 2) {
        this.trailPoints.push(pTip);
        if (this.trailPoints.length > this.maxTrailPoints) {
          this.trailPoints.shift();
        }
        this.trailLine.geometry.setFromPoints(this.trailPoints);
      }
    }
  }

  resize() {
    const w = this.container.clientWidth;
    const h = this.container.clientHeight;
    if (!w || !h) return;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }

  _animate() {
    requestAnimationFrame(() => this._animate());
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }
}

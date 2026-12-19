# Project Rules: GateIn 4-DOF Industrial Robotic Arm Kinematics Demo

- **Owner**: Mechatronics engineer preparing for the GateIn competition jury Q&A; keep all math, code, and explanations 100% transparent with zero black-box kinematics libraries.
- **Kinematics Convention**: Standard Denavit–Hartenberg (DH) + fixed Cylinder Tool Transform $T_4^{\text{TCP}} = \text{Trans}_x(100\text{ mm})$, units in `mm` and `deg`.
- **CAD-Verified Geometry (`GateIn_4Axis_Articulated.STEP`)**:
  - `d1 = 150 mm` (Base plate `50 mm` + Shoulder column `100 mm`), `a1 = 0 mm`
  - `L2 = 300 mm` (`04_Upper_Arm_300`: twin `10×64 mm` 6061-T6 plates + twin `5 mm` internal webs, $I_{zz} = 627{,}880\text{ mm}^4$)
  - `L3 = 250 mm` (`05_Forearm_250`: twin `9×50 mm` 6061-T6 plates + twin `5 mm` internal webs, $I_{zz} = 252{,}683\text{ mm}^4$)
  - `L4 = 50 mm` (Wrist pivot $\to$ `08_Steel_Cylinder` base inside `07_Gripper_Block` V-jaws; arm reach $L_2+L_3+L_4 = 600\text{ mm}$)
  - `Lcyl = 100 mm` (`08_Steel_Cylinder`: `Ø63.68 × 100 mm`, `2.500 kg` AISI 1045 steel $\implies$ COM at `100 mm` past wrist matching Rev 3 `2.51 N·m`, insertion tip TCP at `150 mm` past wrist)
  - Because `d1 = Leff = 150 mm`, vertical-insertion reach ($\phi = -90^\circ$) at table level $Z = 0$ is the full `550 mm` ($L_2 + L_3$).
- **Key Files**:
  - `kinematics.js` — pure Standard DH FK ($A_1\dots A_4$, $T_0^1\dots T_0^4$, $T_4^{\text{TCP}}$, $T_0^{\text{TCP}}$), closed-form IK, and peg-in-hole trajectory planner.
  - `scene.js` — Three.js 3D CAD-matched assembly with explicit Z-up → Y-up conversion (`robotToThree(x, y, z) = (x, z, -y)`).
  - `verify_kinematics.mjs` — run `node verify_kinematics.mjs` after any math edits to confirm `< 1e-9 mm` round-trip accuracy and V-jaw clearance.

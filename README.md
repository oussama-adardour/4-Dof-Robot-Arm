# GateIn 4-DOF Industrial Robotic Arm — CAD-Matched 3D Kinematics Demo

Interactive browser demo built from scratch with **zero black-box kinematics libraries**, synced directly to `GateIn_4Axis_Articulated.STEP` for presenting **Forward Kinematics (FK)**, **Inverse Kinematics (IK)**, **Standard DH + Tool matrices**, and **vertical insertion & extraction** of the `Ø63.68 × 100 mm` (`2.5 kg` AISI 1045) steel cylinder.

## CAD-Verified Geometry (`GateIn_4Axis_Articulated.STEP`)
- **Base + Shoulder Column ($d_1$):** `150 mm` (`01_Base_Plate` `50 mm` + `03_Shoulder_Column` `100 mm`)
- **Upper Arm ($L_2$):** `300 mm` (`04_Upper_Arm_300`, 6061-T6 twin-plate box beam, $I_{zz} = 627{,}880\text{ mm}^4$)
- **Forearm ($L_3$):** `250 mm` (`05_Forearm_250`, 6061-T6 twin-plate box beam, $I_{zz} = 252{,}683\text{ mm}^4$)
- **Wrist to Cylinder Base ($L_4$):** `50 mm` (arm flange reach $L_2 + L_3 + L_4 = 600\text{ mm}$)
- **Steel Cylinder Tool Offset ($L_{\text{cyl}}$):** `100 mm` (`Ø63.68 × 100 mm`, `2.500 kg` AISI 1045 steel)
  - Wrist $\to$ Cylinder COM = `100 mm` (matches Rev 3 static wrist torque `2.51 N·m`)
  - Wrist $\to$ Cylinder Tip (TCP) = `150 mm` ($T_0^{\text{TCP}} = T_0^4 \cdot \text{Trans}_x(100)$)
  - Because $d_1 = L_{\text{eff}} = 150\text{ mm}$, vertical-insertion reach ($\phi = -90^\circ$) at table level $Z = 0$ is the full **`550 mm`**!

## How to Run Locally
```bash
cd /home/oussama/.gemini/antigravity/scratch/robot-arm-4dof-kinematics
python3 -m http.server 8000
```
Open `http://localhost:8000` in your browser.

To run the automated math + jaw-clearance verification tests:
```bash
node verify_kinematics.mjs
```

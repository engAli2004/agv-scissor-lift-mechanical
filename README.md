
# AGV with Cable-Actuated Scissor Lift — Mechanical Design & Fabrication

https://github.com/user-attachments/assets/7626c9b0-1762-4b5e-bbbd-71423b213190
https://github.com/user-attachments/assets/ef22e6d3-2c4c-46fe-b234-27e6620262a9


> Mechanical subsystem of an Autonomous Guided Vehicle (AGV) with integrated payload lift — designed, simulated, fabricated, load-tested, and iterated as part of a six-member multidisciplinary project in the Mechanical Engineering program at Université Saint-Joseph de Beyrouth (ESIB), April 2026.

**My role:** Mechanical lead — chassis and scissor-lift design (SolidWorks), differential-drive and scissor-lift kinematics, MATLAB/Simulink simulation, motor and actuation selection, FDM fabrication, structural load testing, and failure analysis & redesign.

---

## 1. What the robot does

The AGV navigates a factory-floor simulation environment autonomously: it reads QR codes to identify material destinations, plans collision-free paths with A*, avoids obstacles using ultrasonic sensing and camera-based detection, and reports status to a mobile app over Bluetooth. A scissor-lift mechanism lets it pick up and deposit payloads vertically — extending the platform from pure navigation to material handling.

This repository covers the **mechanical subsystem**: the mobile base and the lifting mechanism that everything else rides on.

<img width="655" height="425" alt="AGV MODEL" src="https://github.com/user-attachments/assets/2a249a29-6cef-4e85-8651-0290fee975da" />

## 2. Key specifications (achieved)

| Parameter | Requirement | Achieved |
|---|---|---|
| Chassis footprint | ≤ 400 × 300 mm | 400 × 300 mm |
| Payload tray | 200 × 85 × 15 mm | 200 × 85 × 15 mm |
| Operational payload | 1–2 kg | ✔ |
| Maximum design load | 4–5 kg | 4 kg load test passed (5 kg not yet tested) |
| Vertical stroke | ≥ 100 mm | 100 mm (measured) |
| Transit speed | Stable with elevated payload | 0.25 m/s (60 RPM, PWM-limited) |
| Structural Factor of Safety | ≥ 2.5 | Pins: ≥ 2.5 after steel upgrade (see 5); PLA links and plates not yet checked |

## 3. Design process

### 3.1 Architecture selection — weighted decision matrices

Each major mechanical decision was made with a weighted Pugh matrix rather than intuition:

| Decision | Options considered | Selected | Why |
|---|---|---|---|
| Mobility | Differential drive, Ackermann, omni-wheel | **Differential drive** (4.3/5) | Zero-radius turning inside the 400 × 300 mm footprint; easily manufacturable |
| Lifting mechanism | Scissor lift, lead screw, robotic arm | **Single-stage scissor lift** (4.1/5) | Collapses fully flat; 3D-printable; stable platform |
| Lift actuation | Motor + cable winch, linear actuator, rack & pinion | **Cable winch** (4.1/5) | Commercial linear actuators unavailable locally — a 22 RPM geared motor + spool delivers the required pull force |

### 3.2 Kinematics

**Differential drive.** Forward and angular velocity as a function of independent wheel speeds:

$$v = \frac{R}{2}(\omega_r + \omega_l) \qquad \omega = \frac{R}{L}(\omega_r - \omega_l)$$

with wheel radius R = 40 mm. The 188 RPM drive motors are PWM-limited to 60 RPM, giving 0.25 m/s — chosen to keep the platform dynamically stable with the payload elevated.

 
**Scissor lift.** Vertical stroke as a function of link angle:

$$h = L\sin(\theta), \qquad L = 140\ \text{mm}, \quad \theta \in [20^\circ, 70^\circ]$$

The defining challenge is the collapsed state: the horizontal cable force scales as

$$F_h = \frac{W}{\tan(\theta)}$$

so at θ = 20° the required pull force is heavily amplified: with the 4 kg test load (W ≈ 39 N), F_h ≈ 108 N at 20° versus ≈ 14 N at 70°, about 7.5 times more. This sized the winch motor torque (12 V, 22 RPM geared motor driving a custom spool).
<img width="483" height="317" alt="ScissorLift_kinematics" src="https://github.com/user-attachments/assets/a70c6bae-dbeb-4bc8-8c3c-06b330bb2b0e" />



### 3.3 Simulation before fabrication

The kinematic model was checked in **MATLAB/Simulink** (discrete integration, Ts = 0.001 s) before any part was printed: equal wheel velocities produce a straight trajectory and different velocities the expected planar curve. This is a qualitative check of the model; the robot's real trajectory was not measured against it.

<img width="1820" height="603" alt="simulation" src="https://github.com/user-attachments/assets/bcc065b8-5d98-4993-b1ee-c0c3fded3a27" />
<img width="1426" height="520" alt="Simulink_model" src="https://github.com/user-attachments/assets/3e8b447a-8a97-432a-9808-fea3e784daeb" />


## 4. Implementation

Hybrid manufacturing: custom FDM 3D-printed PLA structure + off-the-shelf electromechanical hardware (local availability was a hard constraint).

- **Chassis:** three-tier PLA plates, 400 × 300 mm — 10 mm lower plate, 15 mm reinforced upper plate with a recessed cutout for the collapsed scissor mechanism.
- **Drive:** dual 12 V / 188 RPM geared motors, 80 mm rubber wheels, front passive ball caster for three-point kinematic ground contact.
- **Lift:** four 140 mm PLA links (62.5 mm pivot spacing, 120 mm base offset), actuated by a 12 V / 22 RPM winch motor through a spool-and-cable system pulling the lower sliding joint.

| Component | Spec | Qty |
|---|---|---|
| Base plates | 400 × 300 mm PLA, 10 / 15 mm | 3 |
| Payload tray | 200 × 85 × 15 mm PLA | 1 |
| Scissor links | 140 mm, 62.5 mm pivot spacing | 4 |
| Drive motors | 12 V DC geared, 188 RPM | 2 |
| Winch motor | 12 V DC geared, 22 RPM | 1 |
| Wheels | 80 mm rubber tread | 2 |
| Pivot pins | PLA → **upgraded to steel rods** | 4 |
| Ball caster | passive | 1 |


## 5. Load-test failure and redesign — the interesting part

During 4 kg load testing, the central scissor pivot pins **sheared catastrophically**.

<img width="675" height="293" alt="Mechanical_Iteration" src="https://github.com/user-attachments/assets/553833db-6b59-4917-be83-dbea39c6ce3a" />

**Root-cause analysis.** Using the average shear stress formulation

$$\tau = \frac{V}{A}$$

the internal shear force at the central pivots exceeded the ultimate shear strength of FDM-printed PLA — worst along the anisotropic layer-adhesion lines inherent to 3D printing.

**Fix.** PLA pins replaced with solid steel rods. The 4 kg re-test passed with no visible deformation of the pins.

**Pin safety factor.** FoS = τ_allow / (V / A), with V the shear force on the central pivot at θ = 20°, A = π d²/4 the pin cross-section, and τ_allow the shear strength of the steel rod. The pin diameter and steel grade were not recorded in the report, so the FoS is not quantified here; the 4 kg re-test is the validation.

**Bonus finding — tolerance stack-up.** Theory predicted an 83–94 mm stroke (140 mm × (sin 70° − sin 20°) ≈ 84 mm for the ideal linkage); the measured stroke was ~100 mm. The extra travel came from slot over-travel (±0.2 mm FDM accuracy), pin–hole running clearance, and PLA micro-compliance under load — a useful real-world lesson in why assemblies never match ideal geometry.

## 6. Results

- ✔ Stable transit at **0.25 m/s** with payload elevated
- ✔ **100 mm** measured vertical stroke (requirement: ≥ 100 mm)
- ✔ **4 kg load test passed** after the steel pivot upgrade
- ✔ Kinematic model checked in simulation; the robot drove as expected in straight lines and arcs (trajectory not measured)

## 7. Full system & team

The mechanical platform carries a complete autonomy stack built by the team: ESP32 real-time motor control and embedded A* re-planning, Raspberry Pi 5 mission planning, monocular visual SLAM (ORB + Essential Matrix + triangulation), YOLOv8 + QR perception, and a Flutter BLE monitoring app.

| Member | Domain |
|---|---|
| **Ali Nasser Aldine** | Mechanical design, simulation & fabrication *(this repo)* |
| Ali Ballan | Electrical architecture & power distribution |
| Mostafa Younes | A* planning & ESP32–RPi integration |
| Hussein Chalhoub | Raspberry Pi & visual SLAM |
| Komayl Dbouk | QR & object detection |
| Hussein Chreif | Flutter mobile application |

Supervisor: Dr. Tina Yaacoub — Université Saint-Joseph de Beyrouth, École Supérieure d'Ingénieurs de Beyrouth (ESIB).

## 8. Future work

- Replace winch + cable with a linear actuator or lead screw for closed-loop vertical positioning
- Migrate structural plates and links from PLA to CNC-machined aluminum for higher payload capacity
- High-resolution encoders + PID wheel control to correct trajectory drift from floor friction and shifting center of gravity

## 9. Files in this repository
| Path | Contents |
|---|---|
| `AGV/CAD/AGV_FinalDesign.SLDASM` | SolidWorks assembly of the final design |
| `AGV/CAD/*.PNG` | Renders of the model and the pin redesign |
| `AGV/MATLAB Simulation/ddrKINEMATICS.m` | Parameters for the differential-drive model (wheel radius 0.04 m, wheel base 0.26 m) |
| `AGV/MATLAB Simulation/DDR_Simulink.slx` | Simulink model of the differential-drive kinematics |
| `AGV_Final_Report.pdf` | Full team report (all subsystems) |

Note: a SolidWorks assembly needs its part files (`.SLDPRT`) to open with geometry. The renders in `AGV/CAD/` show the geometry.

## License
MIT. See [LICENSE](LICENSE).

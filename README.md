# 4R Cup-Transfer Robot

**Group B2 · Introduction to Robotics · Taiwan Tech (NTUST) · Fall 2026**

We designed and simulated a four-revolute-joint arm that lifts a secured cup from A, carries it upright, and lowers it at B. The study connects the SolidWorks geometry, the equations of motion, and the Python verification for one complete transfer.

[Transfer video (MP4)](07_Cup_Holder_Simulation/results/07_Cup_Holder_Transfer_CAD.mp4) · [Final report (PDF)](07_Cup_Holder_Simulation/results/Cup_Holder_Arm_Project.pdf) · [Verification data](07_Cup_Holder_Simulation/results/07_Verification.json) · [Run the simulation](#run-the-simulation)

![The CAD arm with an upright cup at A, mid-transfer, and B](07_Cup_Holder_Simulation/results/07_cad_poses.png)

*The three views show the prescribed motion. The cup is drawn in green.*

The planned transfer takes **4.50 s**. The CAD sweep found zero overlapping volume between the three link solids at **241 sampled poses**. In the continuous torque-only replay, the wrist reached its position limit before B. These tests address the planned geometry and the motion produced by the torque inputs.

## Contents

- [Motivation and mechanical design](#motivation-and-mechanical-design)
- [Forward and inverse kinematics](#forward-and-inverse-kinematics)
- [Jacobian and statics](#jacobian-and-statics)
- [Payload and dynamics](#payload-and-dynamics)
- [Trajectory generation](#trajectory-generation)
- [Simulation and verification](#simulation-and-verification)
- [Possible prototype components](#possible-prototype-components)
- [Run the simulation](#run-the-simulation)
- [Repository map](#repository-map)

## Motivation and mechanical design

A cup-transfer arm must control the orientation of its payload as well as its position. We start with the cup already seated and secured. The task is to reach two specified points, maintain a vertical cup axis throughout the planned transfer, and estimate the joint torques for actuator sizing.

| Joint | Role in the transfer |
| --- | --- |
| Base, $q_1$ | Rotates about the vertical axis and sets the heading |
| Shoulder, $q_2$ | Raises the upper arm and changes the reach |
| Elbow, $q_3$ | Sets the forearm angle and changes the wrist position |
| Wrist, $q_4$ | Compensates the combined shoulder and elbow pitch |

The base frame starts at table level on the yaw axis. Positive $z$ points up, positive $x$ points forward at zero yaw, and positive $y$ completes the right-handed frame. The tool centre point (TCP) is at the centre of the holder floor. The upper arm and forearm measure **250 mm** and **200 mm** between joint centres. The shoulder is **120 mm** above the table, and the TCP is **80 mm** from the wrist axis. The measured elbow offset is **+12 mm** along the pitch-joint axis. That direction points toward negative base $y$ at zero yaw.

The supplied STEP contains the upper arm, forked forearm, and wrist with its holder. The analytical model supplies the base and shoulder location. The moving CAD solids use 6061 aluminium mass properties in the rigid-body model. [SolidWorks assembly](SolidWorks/Cup_Holder_Arm_GroupB2.SLDASM) · [STEP export](SolidWorks/Cup_Holder_Arm_GroupB2.STEP)

## Forward and inverse kinematics

### Forward kinematics

The four revolute joints use Craig's modified Denavit–Hartenberg convention. The chain starts with a fixed 120 mm rise to shoulder height and ends with an 80 mm tool transform. The tool axes are assigned so positive tool $z$ points out of the cup.

| Joint | $\alpha_{i-1}$ (rad) | $a_{i-1}$ (m) | $d_i$ (m) | $\theta_i$ |
| --- | ---: | ---: | ---: | --- |
| Base | 0 | 0 | 0 | $q_1$ |
| Shoulder | $+\pi/2$ | 0 | 0 | $q_2$ |
| Elbow | 0 | 0.250 | +0.012 | $q_3$ |
| Wrist | 0 | 0.200 | 0 | $q_4$ |

Let $\phi=q_2+q_3$ and $\beta=\phi+q_4$. With arm lengths $L_A,L_B,L_T$, shoulder height $h$, and offset $d_3$, the TCP coordinates are

$$
\begin{aligned}
u &= L_A\cos q_2 + L_B\cos\phi + L_T\cos\beta,\\
x &= u\cos q_1 + d_3\sin q_1,\\
y &= u\sin q_1 - d_3\cos q_1,\\
z &= h + L_A\sin q_2 + L_B\sin\phi + L_T\sin\beta.
\end{aligned}
$$

For an upright cup, $\beta=0$, so **$q_4=-(q_2+q_3)$**. The physical arm has four joints and the upright task uses three independent joint coordinates. The cup can turn with the base while its axis stays vertical. The zero joint pose gives a TCP of **(530, −12, 120) mm**. The modified-DH chain and the closed-form expression agreed across 6,000 numerical poses. [Wrist compensation video](07_Cup_Holder_Simulation/results/01_Wrist_Compensation_CAD.mp4)

### Inverse kinematics

The solver recovers the signed arm-plane reach as $u=\pm\sqrt{x^2+y^2-d_3^2}$. Either sign can yield a solution. After subtracting the tool extension and shoulder height, the wrist coordinates in the arm plane are $w=u-L_T$ and $v=z-h$. Their distance from the shoulder must lie between **50 mm and 450 mm** for the two links to reach.

$$
D=\frac{w^2+v^2-L_A^2-L_B^2}{2L_A L_B},
\qquad q_3=\pm\arccos D
$$

For each valid elbow branch, the shoulder angle follows from the wrist-vector direction and the two-link triangle. Base yaw is $\operatorname{atan2}(y,x)+\operatorname{atan2}(d_3,u)$, and the wrist completes the upright constraint.

| Joint | Adopted limits (°) | A (°) | B (°) |
| --- | ---: | ---: | ---: |
| Base | −90 to +90 | −21.393 | 46.945 |
| Shoulder | 0 to +110 | 54.836 | 59.625 |
| Elbow | −120 to 0 | −93.291 | −102.345 |
| Wrist | −90 to +90 | 38.454 | 42.720 |

The two geometric candidates at A and the four at B reduce to one admissible solution at each point after applying the limits. Both belong to the same positive-reach, negative-elbow branch. The Cartesian path follows this branch continuously. [Inverse kinematics solver](07_Cup_Holder_Simulation/03_Inverse_Kinematics_Cup_Holder.py) · [Endpoint CAD check](07_Cup_Holder_Simulation/03_Cup_Holder_CAD_Endpoint_Check.py)

## Jacobian and statics

The geometric Jacobian maps four joint rates to TCP linear and angular velocity. During upright motion, the wrist rate follows $\dot q_4=-(\dot q_2+\dot q_3)$. The reduced position Jacobian $J_u$ therefore maps three independent rates to TCP velocity.

$$
\det J_u=-u L_A L_B \sin q_3
$$

The upright task loses rank at zero signed reach or at a straight or fully folded elbow. The chosen route has a continuous lower bound of **0.01428 m³/rad³** on the absolute determinant. Its smallest sampled singular value is **0.1377 m/rad**.

Gravity acts at the centre of mass of each body. The statics calculation maps each force to joint load using its centre-of-mass Jacobian and sums the torques needed to hold the pose. The base axis is vertical, so it has zero gravitational holding torque. The shoulder carries the largest gravity load.

| 0.500 kg design load | Base (N·m) | Shoulder (N·m) | Elbow (N·m) | Wrist (N·m) |
| --- | ---: | ---: | ---: | ---: |
| Holding at A | 0.000 | 3.504 | 1.829 | 0.518 |
| Holding at B | 0.000 | 3.219 | 1.748 | 0.518 |

[Jacobian and statics code](07_Cup_Holder_Simulation/04_Jacobian_Cup_Holder.py)

## Payload and dynamics

The measured empty cup weighs **0.300 kg**. Its outside base diameter is **53 mm** and its useful fill depth is **65 mm**. With the inferred Ø43 mm cylindrical interior, filling to 80% of the useful depth gives **52 mm of water**, or about **75.5 mL**.

| Load case | Mass (kg) | Representation |
| --- | ---: | --- |
| Nominal cup | 0.3755 | Rigid cup and water, with combined centre of mass 40.873 mm above the holder floor |
| Design load | 0.5000 | Centred point mass applied at the TCP for sizing |

The CAD model contributes masses of **0.35963 kg** for the upper arm, **0.33092 kg** for the forearm, and **0.17543 kg** for the wrist and holder. Each rigid link uses its SolidWorks centre of mass and inertia tensor in the model frame. The two payloads follow identical joint references.

$$
\tau=M(q)\ddot q+c(q,\dot q)+g(q)
$$

Inverse dynamics uses the planned motion to calculate all four actuator torques. The mass matrix $M$ accounts for inertia, $c$ collects velocity-dependent terms, and $g$ accounts for gravity. Newton–Euler and Lagrange calculations provide independent numerical checks. Forward dynamics instead integrates the motion from applied torques and an initial state. [Rigid-body dynamics code](07_Cup_Holder_Simulation/05_Dynamics_Cup_Holder.py)

## Trajectory generation

The TCP follows three straight Cartesian segments. Each waypoint is a stop point with zero assigned dwell. The horizontal segment is **412.3 mm** long, and the full TCP path is **532.3 mm** including the lift and descent.

| Time (s) | TCP in the base frame, $(x,y,z)$ (mm) | Event |
| ---: | --- | --- |
| 0.00 | (350, −150, 200) | Start at A |
| 1.00 | (350, −150, 260) | Lift complete |
| 3.50 | (250, 250, 260) | Horizontal transfer complete |
| 4.50 | (250, 250, 200) | Arrive at B |

![Cartesian path from A to B and the TCP coordinates over time](07_Cup_Holder_Simulation/results/cartesian_path.png)

For each segment, the quintic law uses the fraction $s=10\xi^3-15\xi^4+6\xi^5$, where $\xi$ is the normalised time from 0 to 1. This gives zero velocity and acceleration at each join. With the same schedule, the cubic reaches a lower peak TCP speed (**0.247 m/s** versus **0.309 m/s**) and has a **0.535 m/s²** acceleration jump at the joins. The quintic has a zero acceleration jump, giving a continuous joint acceleration and continuous ideal torque on the selected branch. [Timing comparison](07_Cup_Holder_Simulation/results/timing_comparison.png) · [Joint motion](07_Cup_Holder_Simulation/results/joint_motion.png) · [Trajectory code](07_Cup_Holder_Simulation/06_Trajectories_Cup_Holder.py)

## Simulation and verification

### Reference and CAD

The reference is evaluated at **1,201 unique time samples**. The CAD check uses a separate grid of **241 spatial poses** so the checks are spread across the path. The script first removes the small elbow and wrist rotations present in the STEP export, then applies the calculated joint angles.

| Check | Criterion | Result |
| --- | --- | --- |
| Endpoint poses | A and B with the cup axis vertical | Both endpoint CAD checks passed |
| Joint position | Within all adopted limits throughout the reference | Continuous bounds give at least **10.60°** to a position limit |
| Joint rates and accelerations | Within the joint-specific planning targets | Highest sampled fractions **77.8%** for rate and **65.4%** for acceleration |
| Link interference | Zero common volume for the three STEP solid pairs at the sampled poses | **0 mm³** for all pairs |
| Table clearance | Positive height above the table plane at the sampled poses | Minimum height **100 mm** |
| Clearance at the holder | Separate forearm and holder solids in the sampled poses | Minimum distance **0.500 mm** |

The upper arm and forearm touch at the intended elbow faces with zero common volume. The sweep covers the three supplied solids and the table plane. [CAD and numerical verification](07_Cup_Holder_Simulation/results/07_Verification.json)

### Actuator demand

Peak values are absolute joint torques. RMS values are calculated over the 4.50 s transfer. The shoulder has the largest torque demand. The yaw joint reaches the highest speed, **58.35°/s**.

| Joint | Nominal peak (N·m) | Nominal RMS (N·m) | Design peak (N·m) | Design RMS (N·m) |
| --- | ---: | ---: | ---: | ---: |
| Base | 0.076 | 0.040 | 0.090 | 0.047 |
| Shoulder | 3.136 | 2.714 | **3.617** | **3.145** |
| Elbow | 1.728 | 1.647 | 2.050 | 1.952 |
| Wrist | 0.435 | 0.421 | 0.536 | 0.518 |

![Joint torque histories for the nominal cup and the design load](07_Cup_Holder_Simulation/results/actuator_torques.png)

[Joint torque comparison video](07_Cup_Holder_Simulation/results/02_Joint_Torques_CAD.mp4)

### Forward dynamics

Short windows restart from the reference every **0.125 s**. Both payloads pass the local consistency limits of **0.01 mm** TCP error and **0.01°** tilt error. The continuous replay starts at A and carries the integrated state forward with torque inputs alone. The four joints, including the wrist, are free to respond.

| Load | Time to the +90° wrist limit (s) | Maximum TCP deviation (mm) | Maximum tilt (°) |
| --- | ---: | ---: | ---: |
| Nominal cup | 2.760 | 36.1 | 57.0 |
| Design load | 3.674 | 25.8 | 57.4 |

![TCP error and cup tilt during the continuous torque-only replays](07_Cup_Holder_Simulation/results/07_forward_replay.png)

The local checks establish numerical consistency in the rigid model over short intervals. The continuous results show why a prototype needs joint-angle feedback to correct tracking deviations. [Open-loop replay video](07_Cup_Holder_Simulation/results/03_Open_Loop_Comparison_CAD.mp4)

## Possible prototype components

| Component | Purpose and proposed check |
| --- | --- |
| Rigid base, shafts, and bearings | Support the yaw and pitch axes. Check fits, stiffness, and assembly clearances. |
| Centring insert and retention | A Ø53 mm cup base in the Ø78 mm recess leaves **12.5 mm radial clearance** in the ideal geometry. An insert would centre the cup before retention tests. |
| Motors and reducers | Use the calculated joint torque and speed histories to select drives. Check gearbox efficiency, friction, added inertia, holding time, and repeated duty. |
| Joint encoders and feedback control | Measure all four joint angles. Compare TCP position and cup tilt with the reference during tracking tests. |

For illustration, a **50:1** shoulder reducer at **80%** efficiency would convert the simulated shoulder peak to about **0.090 N·m** on the motor side. The shoulder's peak joint speed of **21.41°/s** would correspond to about **178 rpm** at the motor. These are separate maxima. Drive selection uses the corresponding torque and speed throughout the motion and the complete duty cycle.

The prototype will need clearance checks on the complete hardware and repeatable tests of tracking, cup retention, and free-surface motion under acceleration.

## Run the simulation

Activate a **Python 3.12** environment. From the repository root, run

```sh
cd 07_Cup_Holder_Simulation
python -m pip install -r requirements.txt cadquery==2.7.0
python 07_Simulation_Cup_Holder.py --check-cad --output-dir results_local
```

To check A and B before running the sweep, run `python 03_Cup_Holder_CAD_Endpoint_Check.py` from the simulation folder. For the numerical run alone, install the packages in `requirements.txt` and omit `--check-cad`. With FFmpeg and an H.264 encoder on PATH, `--video` renders the original prescribed-motion animation.

<details>
<summary>Windows with Anaconda</summary>

Open **Anaconda PowerShell Prompt** from the repository root and use a dedicated Python 3.12 environment.

```powershell
Set-Location .\07_Cup_Holder_Simulation
conda create -n cup-holder-312 --override-channels -c conda-forge python=3.12 pip -y
conda run -n cup-holder-312 python -m pip install -r requirements.txt cadquery==2.7.0
conda run --no-capture-output -n cup-holder-312 python .\07_Simulation_Cup_Holder.py --check-cad --output-dir results_local
```

</details>

| Output | Contents |
| --- | --- |
| [`07_Verification.json`](07_Cup_Holder_Simulation/results/07_Verification.json) | Path bounds, torque data, CAD checks, and replay summaries |
| [`07_Reference.csv`](07_Cup_Holder_Simulation/results/07_Reference.csv) | TCP, joint states, and torque histories for both load cases |
| [Local and continuous replay CSVs](07_Cup_Holder_Simulation/results/) | Integrated joint states with time, position error, and cup tilt |

The commands write the regenerated results to `results_local/` so they can be compared with the results in the repository.

## Repository map

| Folder | Contents |
| --- | --- |
| [00 · Project coordination](00_Project_Coordination/) | Task definition, conventions, and chapter index |
| [01 · Design and reference frames](01_Design_and_Reference_Frames/) | Arm dimensions, CAD geometry, joint axes, and TCP |
| [02 · Forward kinematics](02_Modified_DH_and_Forward_Kinematics/) | Modified DH derivation and sign checks against the STEP |
| [03 · Inverse kinematics](03_Inverse_Kinematics/) | Geometric solution branches and endpoint selection |
| [04 · Jacobian and statics](04_Jacobian_and_Statics/) | Velocity mapping, singularities, and holding torques |
| [05 · Dynamics](05_Dynamics/) | CAD inertias, rigid payload models, and inverse dynamics |
| [06 · Trajectory generation](06_Trajectory_Generation/) | Waypoints, cubic and quintic comparison, and joint references |
| [07 · Integrated simulation](07_Cup_Holder_Simulation/) | Runnable Python code, plots, videos, and verification files |
| [SolidWorks](SolidWorks/) | Assembly, part files, and STEP geometry |

The derivations use John J. Craig's *Introduction to Robotics: Mechanics and Control*, third edition, and Shuhao Liang's *Introduction to Robotics* course notes. The linked project report documents the detailed calculations, tests, and references.

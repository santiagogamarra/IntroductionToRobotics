# 4R Cup-Transfer Robot

**Group B2 · Introduction to Robotics · Taiwan Tech (NTUST) · Fall 2026**

We designed and simulated a four-joint arm that transfers a secured cup from A to B while keeping it upright. The reference motion lifts the cup by 60 mm, carries it across the table, and lowers it at B in **4.50 s**.

[Transfer video (MP4)](07_Cup_Holder_Simulation/results/07_Cup_Holder_Transfer_CAD.mp4) · [Final report (PDF)](07_Cup_Holder_Simulation/results/Cup_Holder_Arm_Project.pdf) · [Run the simulation](#run-the-simulation)

![Three CAD poses of the cup-holder arm at A, mid-transfer, and B](07_Cup_Holder_Simulation/results/07_cad_poses.png)

*The arm follows the prescribed path. The green outline shows the cup.*

## What the simulation showed

| Check | Result | Evidence |
| --- | --- | --- |
| Upright transfer | The reference reaches B in **4.50 s**, with zero cup tilt in the kinematic model. | [TCP path](07_Cup_Holder_Simulation/results/cartesian_path.png) |
| CAD clearance | The three STEP solids had **zero overlapping volume** across **241 sampled poses**. The lowest point stayed **100 mm above the table** in those poses. | [Verification JSON](07_Cup_Holder_Simulation/results/07_Verification.json) |
| Actuator demand | The peak shoulder torque was **3.617 N·m** at the joint for the **0.500 kg** design load. The RMS value over the transfer was **3.145 N·m**. | [Joint torque plots](07_Cup_Holder_Simulation/results/actuator_torques.png) |
| Open-loop replay | With the calculated torques applied without feedback, the wrist reached its **+90°** limit before B at **2.760 s** for the nominal cup and **3.674 s** for the design load. | [Replay comparison](07_Cup_Holder_Simulation/results/07_forward_replay.png) |

The wrist reaching its limit in the open-loop replay motivates joint feedback for the prototype. Physical tests would measure tracking error, cup retention, and liquid motion. [Open-loop comparison video](07_Cup_Holder_Simulation/results/03_Open_Loop_Comparison_CAD.mp4)

## How the arm keeps the cup upright

The base sets the heading. The shoulder and elbow position the cup, and the wrist cancels their combined pitch with `q4 = -(q2 + q3)`. The tool centre point (TCP) is at the centre of the holder floor. It moves from **A = (350, −150, 200) mm** to **B = (250, 250, 200) mm** in the base frame.

The nominal load is **0.3755 kg** for the cup and water model. We ran the same trajectory with a **0.500 kg** point load at the TCP for actuator sizing. [Wrist compensation video](07_Cup_Holder_Simulation/results/01_Wrist_Compensation_CAD.mp4)

## Run the simulation

Activate a **Python 3.12** environment and run these commands from the repository root.

```sh
cd 07_Cup_Holder_Simulation
python -m pip install -r requirements.txt cadquery==2.7.0
python 07_Simulation_Cup_Holder.py --check-cad --output-dir results_local
```

The run saves the verified trajectory, torque histories, plots, and `07_Verification.json` in `results_local/`. To check only A and B, run `python 03_Cup_Holder_CAD_Endpoint_Check.py` in the simulation folder. [Windows and Anaconda setup](07_Cup_Holder_Simulation/README.md#windows-setup-with-anaconda)

## Project files

| Folder | What you will find |
| --- | --- |
| [00 · Project coordination](00_Project_Coordination/) | Task definition and model conventions |
| [01 · Design and reference frames](01_Design_and_Reference_Frames/) | Arm geometry, joint axes, and TCP |
| [02 · Forward kinematics](02_Modified_DH_and_Forward_Kinematics/) | Modified DH parameters and calculation of the tool pose |
| [03 · Inverse kinematics](03_Inverse_Kinematics/) | Joint solutions for A and B and how we selected a branch |
| [04 · Jacobian and statics](04_Jacobian_and_Statics/) | Velocity mapping, singularities, and holding torque |
| [05 · Dynamics](05_Dynamics/) | Rigid-body model, payload cases, and actuator torque |
| [06 · Trajectory generation](06_Trajectory_Generation/) | Lift, horizontal transfer, descent, and quintic timing |
| [07 · Integrated simulation](07_Cup_Holder_Simulation/) | Python scripts, the CAD sweep, and open-loop dynamics |
| [SolidWorks](SolidWorks/) | Native parts, the [assembly](SolidWorks/Cup_Holder_Arm_GroupB2.SLDASM), and the [STEP export](SolidWorks/Cup_Holder_Arm_GroupB2.STEP) |

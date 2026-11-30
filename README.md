# Analysis of a Cup Holder Serial-Link Robotic Hand

**Introduction to Robotics · UPTP 1151 · Group B2 (Monday) · Fall 2026**

This final project studies a fixed-base, four-revolute-joint (4R) robotic arm that lifts, transfers, and lowers a cup while keeping its axis vertical. The base rotates about the vertical axis. The shoulder and elbow position the cup, and the wrist compensates for their combined pitch. The cup starts seated in the holder.

## Project files

- **[SolidWorks models](SolidWorks/)** include the [Group B2 assembly](SolidWorks/Cup_Holder_Arm_GroupB2.SLDASM), [STEP export](SolidWorks/Cup_Holder_Arm_GroupB2.STEP), and [master sketch](SolidWorks/Master_Sketch.SLDPRT), alongside the individual parts.
- **[Simulation](07_Cup_Holder_Simulation/)** contains the Python scripts, dependencies, and STEP model used for the CAD checks. The [results folder](07_Cup_Holder_Simulation/results/) includes the [transfer animation](07_Cup_Holder_Simulation/results/07_Cup_Holder_Transfer.mp4), [verification report](07_Cup_Holder_Simulation/results/07_Verification.json), plots, and CSV data.

## Model and results

The three pitch joints have parallel axes. Setting the wrist angle to `q4 = -(q2 + q3)` keeps the holder level while the base turns. The upper arm and forearm are 250 mm and 200 mm long, respectively. The tool centre point (TCP) is 80 mm from the wrist axis, and the forearm midplane has a 12 mm lateral offset.

The reference trajectory moves the TCP from **A = (350, −150, 200) mm** to **B = (250, 250, 200) mm**, measured in the base frame. It lifts by 60 mm, transfers horizontally at a TCP height of 260 mm, and lowers to B. A piecewise quintic time law gives zero velocity and acceleration at each waypoint.

| Verification | Result |
| --- | --- |
| Reference transfer | 4.50 s with the cup axis vertical |
| CAD interference check | Zero overlap between the three solids at 241 sampled poses |
| Minimum clearance to the table plane | 100 mm across those samples |
| Peak shoulder torque, 0.500 kg design load | 3.617 N·m |

The animation shows the prescribed motion. In the separate forward-dynamics test without feedback, the wrist reached its nominal 90° limit before B in both load cases. The study assumes a restrained cup and rigid payload. Physical tracking, cup retention, and liquid slosh require separate validation.

## Reproduce the simulation

From the repository root, run the following with **Python 3.12** in your project environment.

```bash
cd 07_Cup_Holder_Simulation
python -m pip install -r requirements.txt
python -m pip install cadquery==2.7.0
python 03_Cup_Holder_CAD_Endpoint_Check.py
python 07_Simulation_Cup_Holder.py --check-cad --output-dir results_local
```

The endpoint script checks A and B. The Chapter 07 script writes `results_local/07_Verification.json`, the simulation data, and the plots. For Windows setup with Anaconda and VS Code, see the [simulation README](07_Cup_Holder_Simulation/README.md#windows-setup-with-anaconda).

python 07_Simulation_Cup_Holder.py --check-cad
```

The endpoint script checks A and B. The Chapter 07 script writes `results/07_Verification.json` and the simulation data and plots. The package README includes Windows setup instructions for Anaconda and VS Code.

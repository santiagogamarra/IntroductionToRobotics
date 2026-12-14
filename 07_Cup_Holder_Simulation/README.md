# 07 · Integrated simulation

Introduction to Robotics final project, Group B2, Taiwan Tech.

The reference moves from A (350, −150, 200 mm) to B (250, 250, 200 mm) in the base frame. It lifts 60 mm, transfers horizontally and then lowers. The 4.50 s piecewise quintic motion uses the positive arm-plane reach and negative elbow branch. All four physical actuator torques are evaluated for the 0.3755 kg nominal rigid cup and the 0.500 kg centred design load.

## Demonstrations

- [Cup transfer from A to B](results/07_Cup_Holder_Transfer_CAD.mp4) shows the prescribed motion, top view, and TCP height.
- [Wrist compensation](results/01_Wrist_Compensation_CAD.mp4) shows how the wrist keeps the cup axis vertical.
- [Joint torques](results/02_Joint_Torques_CAD.mp4) compares the nominal and design payloads.
- [Open-loop comparison](results/03_Open_Loop_Comparison_CAD.mp4) compares the reference with the nominal rigid-body replay without feedback.

The [project report](results/Cup_Holder_Arm_Project_Chapters_01_to_07.pdf) covers Chapters 01–07.

## Reproduce the numerical results

Use Python 3.12. From this directory, install the dependencies and run the Chapter 07 driver.

```sh
python -m pip install -r requirements.txt
python 07_Simulation_Cup_Holder.py --output-dir results_local
```

For the STEP interference check, install CadQuery and add the CAD option.

```sh
python -m pip install cadquery==2.7.0
python 07_Simulation_Cup_Holder.py --check-cad --output-dir results_local
```

With FFmpeg and an H.264 encoder on PATH, add `--video` to render the original `07_Cup_Holder_Transfer.mp4` animation. The examples write to `results_local/`.

## Windows setup with Anaconda

Open PowerShell in `07_Cup_Holder_Simulation/`. Use Conda to create a Python 3.12 environment for the project.

```powershell
$projectConda = "$env:USERPROFILE\anaconda3\Scripts\conda.exe"
& $projectConda create -n cup-holder-312 --override-channels -c conda-forge python=3.12 pip -y
& $projectConda run -n cup-holder-312 python -m pip install -r requirements.txt cadquery==2.7.0
```

Run the endpoint check for the bundled STEP with the same environment.

```powershell
& $projectConda run --no-capture-output -n cup-holder-312 python .\03_Cup_Holder_CAD_Endpoint_Check.py
```

For the full simulation and interference check, run the Chapter 07 script.

```powershell
& $projectConda run --no-capture-output -n cup-holder-312 python .\07_Simulation_Cup_Holder.py --check-cad --output-dir results_local
```

In VS Code, open **Python: Select Interpreter** from the Command Palette and select **cup-holder-312** to run a script from the editor.

## Results

The [results folder](results/) contains the reference data, numerical checks, plots and animations. At 241 sampled poses, the CAD check found zero common volume between the three STEP solids and a minimum height of 100 mm above the table plane. In uninterrupted open-loop replay, the wrist reached its +90° nominal limit at 2.760 s for the nominal cup and 3.674 s for the design load.

| File | Contents |
| --- | --- |
| `07_Verification.json` | Kinematic bounds, timing comparison, torque metrics, forward-dynamics checks and CAD results |
| `07_Reference.csv` | 1,201 unique TCP and joint samples with both reference torque histories |
| `07_Local_nominal.csv`, `07_Local_point.csv` | Run restarted from the planned state every 0.125 s, with local tracking deviations |
| `07_Open_Loop_nominal.csv`, `07_Open_Loop_point.csv` | Uninterrupted feedforward run up to the first nominal position limit |
| PNG files and `07_Cup_Holder_Transfer.mp4` | Path, motion, torques, forward-dynamics errors and visuals of the prescribed CAD motion |

The forward-dynamics solver carries four independent angles and rates. Its local checks evaluate numerical consistency within the rigid model. The uninterrupted runs use the same time-varying torques with no feedback. They end at a nominal joint limit, illustrating the distinction between the prescribed trajectory and its open-loop execution. Integrated CSVs use metres, seconds and radians for states, degrees for tilt and angle deviation. At each shared boundary, CSVs keep the sample from the preceding integration interval.

The rigid model assumes the vessel stays seated and secured. Fluid slosh, retention hardware, actuator ratings and the full workcell require additional models or measurements.

[Project overview](../README.md) · [Chapter index](../00_Project_Coordination/README.md) · [Previous chapter](../06_Trajectory_Generation/README.md)

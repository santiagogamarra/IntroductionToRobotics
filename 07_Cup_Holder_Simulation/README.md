# Cup Holder Arm Simulation

Introduction to Robotics final project, Group B2, Taiwan Tech.

The reference moves from A (350, −150, 200 mm) to B (250, 250, 200 mm) in the base frame. It lifts 60 mm, transfers horizontally and then lowers. The 4.50 s piecewise quintic motion uses the positive arm-plane reach and negative elbow branch. All four physical actuator torques are evaluated for the 0.3755 kg nominal rigid cup and the 0.500 kg centred design load.

## Reproduce the numerical results

Use Python 3.12. From this directory, install the dependencies and run the Chapter 07 driver.

```sh
python -m pip install -r requirements.txt
python 07_Simulation_Cup_Holder.py
```

For the STEP interference check, install CadQuery and add the CAD option.

```sh
python -m pip install cadquery==2.7.0
python 07_Simulation_Cup_Holder.py --check-cad
```

To render the MP4, place FFmpeg with H.264 encoding on PATH and add `--video`. The animation shows the prescribed motion of the CAD solids with a schematic cup outline. A different output directory can be set with `--output-dir`.

## Windows setup with Anaconda

Open PowerShell in the extracted folder that contains the Python files. Use Conda to create a Python 3.12 environment for the project.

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
& $projectConda run --no-capture-output -n cup-holder-312 python .\07_Simulation_Cup_Holder.py --check-cad
```

In VS Code, open **Python: Select Interpreter** from the Command Palette and select **cup-holder-312** to run a script from the editor.

## Results

The included `results/` directory contains the executed simulation, numerical checks, plots and the CAD animation.

| File | Contents |
| --- | --- |
| `07_Verification.json` | Kinematic bounds, timing comparison, torque metrics, forward-dynamics checks and CAD results |
| `07_Reference.csv` | 1,201 unique TCP and joint samples with both reference torque histories |
| `07_Local_nominal.csv`, `07_Local_point.csv` | Run restarted from the planned state every 0.125 s, with local tracking deviations |
| `07_Open_Loop_nominal.csv`, `07_Open_Loop_point.csv` | Uninterrupted feedforward run up to the first nominal position limit |
| PNG files and `07_Cup_Holder_Transfer.mp4` | Path, motion, torques, forward-dynamics errors and visuals of the prescribed CAD motion |

The forward-dynamics solver carries four independent angles and rates. Its local checks evaluate numerical consistency within the rigid model. The uninterrupted runs use the same time-varying torques with no feedback. They end at a nominal joint limit, illustrating the distinction between the prescribed trajectory and its open-loop execution. Integrated CSVs use metres, seconds and radians for states, degrees for tilt and angle deviation. At each shared boundary, CSVs keep the sample from the preceding integration interval.

The CAD check covers 241 sampled positions of the three STEP solids and the table plane. The rigid model assumes the vessel stays seated and secured. Fluid slosh, retention hardware, actuator ratings and the full workcell require additional models or measurements.

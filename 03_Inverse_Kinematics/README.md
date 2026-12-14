# 03 · Inverse kinematics

The solver takes a target TCP position and returns joint configurations that keep the cup vertical. It finds the geometric candidates first, then uses the project's nominal joint limits to select the operating configuration at A and B. Both selected postures have positive reach in the arm plane and a negative elbow angle.

| Endpoint | TCP position (mm) | Selected angles q1–q4 (°) |
| --- | --- | --- |
| A | (350, −150, 200) | (−21.39, 54.84, −93.29, 38.45) |
| B | (250, 250, 200) | (46.95, 59.62, −102.35, 42.72) |

In the CAD endpoint check, both selected poses passed. The script checks TCP position, cup axis, common solid volume, and table clearance at the two endpoints. Chapter 07 checks a denser set of poses along the route.

## Run the endpoint example

Target coordinates passed to Python are in metres.

From the repository root, use Python 3.12 with the [project dependencies](../07_Cup_Holder_Simulation/README.md#reproduce-the-numerical-results).

```sh
python 07_Cup_Holder_Simulation/03_Inverse_Kinematics_Cup_Holder.py --target 0.350 -0.150 0.200
```

[IK script](../07_Cup_Holder_Simulation/03_Inverse_Kinematics_Cup_Holder.py) · [CAD endpoint check](../07_Cup_Holder_Simulation/03_Cup_Holder_CAD_Endpoint_Check.py)

[Project overview](../README.md) · [Project report](../07_Cup_Holder_Simulation/results/Cup_Holder_Arm_Project_Chapters_01_to_07.pdf) · [Previous chapter](../02_Modified_DH_and_Forward_Kinematics/README.md) · [Next chapter](../04_Jacobian_and_Statics/README.md)

# 06 · Trajectory generation

The TCP follows three Cartesian line segments. The inverse kinematics adjusts the wrist angle at each sample to keep the cup level. The selected quintic time law gives zero velocity and acceleration at each waypoint.

| Waypoint | Time (s) | TCP position (mm) |
| --- | ---: | --- |
| A | 0.00 | (350, −150, 200) |
| Above A | 1.00 | (350, −150, 260) |
| Above B | 3.50 | (250, 250, 260) |
| B | 4.50 | (250, 250, 200) |

The route lifts 60 mm, transfers horizontally at 260 mm, and lowers 60 mm. Its total length is 532.3 mm. The cubic comparison follows the same path and schedule. It has zero waypoint velocity but can change acceleration abruptly at segment joins.

## Regenerate the trajectory

The script writes the quintic samples, timing comparison and plots to `chapter06_results`.

From the repository root, use Python 3.12 with the [project dependencies](../07_Cup_Holder_Simulation/README.md#reproduce-the-numerical-results).

```sh
python 07_Cup_Holder_Simulation/06_Trajectories_Cup_Holder.py --output-dir chapter06_results
```

[Trajectory script](../07_Cup_Holder_Simulation/06_Trajectories_Cup_Holder.py) · [Cartesian path](../07_Cup_Holder_Simulation/results/cartesian_path.png) · [Timing comparison](../07_Cup_Holder_Simulation/results/timing_comparison.png) · [Reference samples](../07_Cup_Holder_Simulation/results/07_Reference.csv)

[Project overview](../README.md) · [Project report](../07_Cup_Holder_Simulation/results/Cup_Holder_Arm_Project_Chapters_01_to_07.pdf) · [Previous chapter](../05_Dynamics/README.md) · [Next chapter](../07_Cup_Holder_Simulation/README.md)

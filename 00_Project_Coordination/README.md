# 00 · Project coordination

This is the chapter index for the Group B2 Introduction to Robotics project. We designed a fixed-base 4R arm to lift a cup from A, carry it upright, and lower it at B. The cup starts seated in the holder. The study covers the transfer with a secured cup.

The base frame has its origin at table level on the yaw axis. Its +z axis points up and its +x axis points forward at zero yaw. Calculations use SI units. Tables and CAD views often report millimetres and degrees. The final model uses a 120 mm shoulder height, 250 mm upper arm, 200 mm forearm, 80 mm wrist-to-TCP distance, and a +12 mm signed elbow offset.

## Chapters

| Chapter | Scope |
| --- | --- |
| [01 · Design and reference frames](../01_Design_and_Reference_Frames/README.md) | CAD geometry, joint axes and TCP definition |
| [02 · Modified DH and forward kinematics](../02_Modified_DH_and_Forward_Kinematics/README.md) | Link transforms, tool pose and the signed elbow offset |
| [03 · Inverse kinematics](../03_Inverse_Kinematics/README.md) | Candidate configurations, joint limits and endpoint CAD checks |
| [04 · Jacobian and statics](../04_Jacobian_and_Statics/README.md) | Velocity mapping, singularities and gravitational holding torques |
| [05 · Dynamics](../05_Dynamics/README.md) | Link inertia, rigid payload cases and inverse dynamics |
| [06 · Trajectory generation](../06_Trajectory_Generation/README.md) | Lift, horizontal transfer, descent and timing |
| [07 · Integrated simulation](../07_Cup_Holder_Simulation/README.md) | Python reproduction, CAD sweep and open-loop replay |

The [project report](../07_Cup_Holder_Simulation/results/Cup_Holder_Arm_Project_Chapters_01_to_07.pdf) records the derivations, model assumptions and verification results. The [transfer video](../07_Cup_Holder_Simulation/results/07_Cup_Holder_Transfer_CAD.mp4) shows the prescribed motion from A to B.

[Project overview](../README.md)

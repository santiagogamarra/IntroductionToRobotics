# 02 · Modified DH and forward kinematics

This chapter uses Craig's modified Denavit–Hartenberg convention to calculate the TCP position and orientation from the four joint angles. The chain starts at shoulder height. A fixed tool transform places the TCP at the support floor and aligns the tool z-axis with the cup axis.

| Joint | Alpha (rad) | Link length a (m) | Offset d (m) | Joint angle |
| --- | ---: | ---: | ---: | --- |
| Base | 0 | 0 | 0 | q1 |
| Shoulder | +π/2 | 0 | 0 | q2 |
| Elbow | 0 | 0.250 | +0.012 | q3 |
| Wrist | 0 | 0.200 | 0 | q4 |

At zero joint angles, the +12 mm elbow offset places the TCP at (530, −12, 120) mm in the base frame. The upright condition is `q4 = -(q2 + q3)`.

The report compares the modified DH chain with an independent geometric calculation at seven reference poses and 6,000 numerical poses. The maximum position-entry difference was 1.67 × 10⁻¹⁶ m between the two implementations.

[Forward kinematics implementation](../07_Cup_Holder_Simulation/04_Jacobian_Cup_Holder.py)

[Project overview](../README.md) · [Project report](../07_Cup_Holder_Simulation/results/Cup_Holder_Arm_Project_Chapters_01_to_07.pdf) · [Previous chapter](../01_Design_and_Reference_Frames/README.md) · [Next chapter](../03_Inverse_Kinematics/README.md)

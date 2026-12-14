# 01 · Design and reference frames

The arm has four revolute joints. Base yaw establishes the heading, the shoulder and elbow set the reach and height, and the wrist keeps the support floor level. The cup is already seated at the start of the transfer. The tool centre point (TCP) is the centre of the support floor.

| Dimension | Value |
| --- | ---: |
| Shoulder height above the table | 120 mm |
| Shoulder-to-elbow spacing | 250 mm |
| Elbow-to-wrist spacing | 200 mm |
| Wrist axis to TCP | 80 mm |
| Signed elbow offset along the positive pitch axis | +12 mm |

The base frame is at table level on the base yaw axis, with +z up and +x forward at zero yaw. The three pitch axes are parallel. The model treats the base as fixed. The STEP export contains the upper arm, forked forearm, and wrist with the cup holder.

[Group B2 assembly](../SolidWorks/Cup_Holder_Arm_GroupB2.SLDASM) · [Master sketch](../SolidWorks/Master_Sketch.SLDPRT) · [STEP export](../SolidWorks/Cup_Holder_Arm_GroupB2.STEP)

[Project overview](../README.md) · [Project report](../07_Cup_Holder_Simulation/results/Cup_Holder_Arm_Project_Chapters_01_to_07.pdf) · [Previous chapter](../00_Project_Coordination/README.md) · [Next chapter](../02_Modified_DH_and_Forward_Kinematics/README.md)

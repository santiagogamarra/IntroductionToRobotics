# SolidWorks models

This folder contains the CAD files for the Group B2 cup-holder arm. Open `Cup_Holder_Arm_GroupB2.SLDASM` with the part files in the same directory so SolidWorks can resolve its references.

| File | Role |
| --- | --- |
| [Group B2 assembly](Cup_Holder_Arm_GroupB2.SLDASM) | Assembly to open in SolidWorks |
| [Master sketch](Master_Sketch.SLDPRT) | Reference geometry and link dimensions |
| [Upper arm](Upper_Arm.SLDPRT) | Link from shoulder to elbow |
| [Forked forearm](Fore_Arm_Horquilla.SLDPRT) | Link from elbow to wrist |
| [Wrist](Wrist.SLDPRT) | Wrist and cup-holder geometry |
| [Group B2 STEP](Cup_Holder_Arm_GroupB2.STEP) | Three-solid geometry used for the CAD checks in Python |

The CAD interference check covers these three moving solids and their clearance to the table plane. The base location and the cup used in the animation are represented schematically.

[Project overview](../README.md) · [Design and reference frames](../01_Design_and_Reference_Frames/README.md) · [Python simulation](../07_Cup_Holder_Simulation/README.md)

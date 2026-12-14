# 05 · Dynamics

The model uses masses, centres of mass and inertia tensors from the SolidWorks link geometry. The wrist mass includes the cup holder. Inverse dynamics combines inertial, velocity-dependent and gravitational terms to calculate the torque at each of the four revolute joints. The calculation is checked against an independent formulation.

| Payload case | Mass | Model |
| --- | ---: | --- |
| Nominal cup and water | 0.3755 kg | Rigid cup with an assumed 80% useful fill |
| Design load | 0.500 kg | Point mass centred at the TCP |

The liquid mass is included in the rigid payload. Fluid motion and spilling are outside the model. During the planned transfer, the design load gives a shoulder peak of 3.617 N·m.

## Run the dynamics example

The script reports the verification checks, endpoint holding torques and a moving example.

From the repository root, use Python 3.12 with the [project dependencies](../07_Cup_Holder_Simulation/README.md#reproduce-the-numerical-results).

```sh
python 07_Cup_Holder_Simulation/05_Dynamics_Cup_Holder.py
```

[Dynamics script](../07_Cup_Holder_Simulation/05_Dynamics_Cup_Holder.py) · [Transfer torque plots](../07_Cup_Holder_Simulation/results/actuator_torques.png)

[Project overview](../README.md) · [Project report](../07_Cup_Holder_Simulation/results/Cup_Holder_Arm_Project_Chapters_01_to_07.pdf) · [Previous chapter](../04_Jacobian_and_Statics/README.md) · [Next chapter](../06_Trajectory_Generation/README.md)

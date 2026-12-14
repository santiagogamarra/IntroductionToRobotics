# 04 · Jacobian and statics

This chapter derives the 6 × 4 geometric Jacobian and the 3 × 3 position Jacobian for the upright task. The reduced Jacobian incorporates the wrist compensation and maps three independent joint rates to TCP velocity. The statics calculation gives the gravitational holding torques for the three CAD bodies and the design payload.

The upright position Jacobian loses rank when the signed reach in the arm plane is zero or when the elbow is straight or folded. It has rank three at both endpoints. Its smallest sampled singular value along the selected route is 0.1377 m/rad.

## Run the checks

The script writes the endpoint diagnostics and the singular-value plots to `chapter04_results`.

From the repository root, use Python 3.12 with the [project dependencies](../07_Cup_Holder_Simulation/README.md#reproduce-the-numerical-results).

```sh
python 07_Cup_Holder_Simulation/04_Jacobian_Cup_Holder.py --output-dir chapter04_results
```

[Jacobian and statics script](../07_Cup_Holder_Simulation/04_Jacobian_Cup_Holder.py) · [Integrated verification results](../07_Cup_Holder_Simulation/results/07_Verification.json)

[Project overview](../README.md) · [Project report](../07_Cup_Holder_Simulation/results/Cup_Holder_Arm_Project_Chapters_01_to_07.pdf) · [Previous chapter](../03_Inverse_Kinematics/README.md) · [Next chapter](../05_Dynamics/README.md)

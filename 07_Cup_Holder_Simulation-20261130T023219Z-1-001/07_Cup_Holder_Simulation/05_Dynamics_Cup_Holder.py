"""Chapter 05 dynamics for the fixed-base Group B2 cup-holder arm.

Run with NumPy: python 05_Dynamics_Cup_Holder.py
Include the optional CAD check with CadQuery installed:
    python 05_Dynamics_Cup_Holder.py --check-step Cup_Holder_Arm_GroupB2.STEP

Dynamics functions default to the 53 mm cup at 80% of its useful fill
depth. Pass POINT_LOAD explicitly for the 0.500 kg design case.
Chapter 06 can call inverse_dynamics(q, qd, qdd, payload) with four
physical joint angles, rates and accelerations in SI units.
"""

import argparse
import json
from dataclasses import dataclass

import numpy as np


H, LA, LB, LT, D3 = 0.120, 0.250, 0.200, 0.080, 0.012
GRAVITY = np.array([0.0, 0.0, -9.81])
N = np.array([[1, 0, 0], [0, 1, 0], [0, 0, 1], [0, -1, -1]])
CUP_OUTER_RADIUS = 0.0265
CUP_INNER_RADIUS = 0.0215
CUP_HEIGHT = 0.095
CUP_BOTTOM_THICKNESS = 0.005  # Model assumption
CUP_USEFUL_DEPTH = 0.065
CUP_EMPTY_MASS = 0.300
WATER_DENSITY = 1000.0
WATER_MASS_PER_METRE = WATER_DENSITY * np.pi * CUP_INNER_RADIUS**2
MAX_WATER_MASS = WATER_MASS_PER_METRE * CUP_USEFUL_DEPTH
PART_TO_SEGMENT = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]])
CAD_MASSES = (0.35963, 0.33092, 0.17543)
CAD_COM_MM = np.array([[0, 125, 0], [0, 107.28, 0], [0, 73.09, -0.93]])
CAD_DIAGONALS = np.array([
    [2381830.34, 51555.20, 2338906.15],
    [1481702.04, 52983.67, 1449331.52],
    [192216.63, 108574.02, 295278.03],
])
# Physical COM components in part axes, established by STEP integration.
CAD_TENSORS = np.array([np.diag(diagonal) for diagonal in CAD_DIAGONALS])
CAD_TENSORS[2, 1, 2] = CAD_TENSORS[2, 2, 1] = +389.02


@dataclass(frozen=True)
class Body:
    mass: float
    offset: np.ndarray
    inertia: np.ndarray


CAD_BODIES = tuple(
    Body(mass, PART_TO_SEGMENT @ com * 1e-3,
         1e-9 * (PART_TO_SEGMENT @ tensor @ PART_TO_SEGMENT.T))
    for mass, com, tensor in zip(CAD_MASSES, CAD_COM_MM, CAD_TENSORS)
)


def cup_payload(water_mass):
    """Model the 53 mm cup and water mass (kg) as one rigid body."""
    if not 0.0 <= water_mass <= MAX_WATER_MASS:
        raise ValueError(
            f"Water mass must be between 0 and the useful limit of {MAX_WATER_MASS:.6f} kg."
        )

    outer_radius, inner_radius = CUP_OUTER_RADIUS, CUP_INNER_RADIUS
    bottom = CUP_BOTTOM_THICKNESS
    wall_height = CUP_HEIGHT - bottom
    bottom_volume = np.pi * outer_radius**2 * bottom
    wall_volume = np.pi * (outer_radius**2 - inner_radius**2) * wall_height
    bottom_mass = CUP_EMPTY_MASS * bottom_volume / (bottom_volume + wall_volume)
    water_height = water_mass / WATER_MASS_PER_METRE
    parts = np.array([
        [bottom_mass, 0, outer_radius, bottom, bottom / 2],
        [CUP_EMPTY_MASS - bottom_mass, inner_radius, outer_radius,
         wall_height, bottom + wall_height / 2],
        [water_mass, 0, inner_radius, water_height, bottom + water_height / 2],
    ])
    mass, inner, outer, height, z = parts.T
    total = mass.sum()
    center = mass @ z / total
    polar = mass @ (inner**2 + outer**2) / 2
    transverse = mass @ (3 * (inner**2 + outer**2) + height**2) / 12
    transverse += mass @ ((z - center)**2)
    return Body(total, np.array([LT, 0, center]), np.diag([transverse, transverse, polar]))


POINT_LOAD = Body(0.500, np.array([LT, 0.0, 0.0]), np.zeros((3, 3)))
NOMINAL_CUP = cup_payload(0.80 * MAX_WATER_MASS)
FULL_CUP = cup_payload(MAX_WATER_MASS)
LOAD_CASES = {
    "empty": cup_payload(0.0),
    "partial": cup_payload(0.50 * MAX_WATER_MASS),
    "nominal": NOMINAL_CUP,
    "full": FULL_CUP,
    "point": POINT_LOAD,
}


def endpoint_ik(x, y, z):
    """Recover the project branch u > 0 and q3 < 0 for an upright endpoint."""
    u = np.sqrt(x*x + y*y - D3*D3)
    w, v = u - LT, z - H
    cosine = (w*w + v*v - LA*LA - LB*LB) / (2 * LA * LB)
    q3 = -np.arccos(cosine)
    q2 = np.arctan2(v, w) - np.arctan2(LB*np.sin(q3), LA + LB*np.cos(q3))
    return np.array([np.arctan2(y, x) + np.arctan2(D3, u), q2, q3, -q2-q3])


def geometry(q):
    """Return the four joint axes, joint origins and segment rotations in base axes."""
    q1, q2, q3, q4 = q
    radial = np.array([np.cos(q1), np.sin(q1), 0])
    vertical = np.array([0, 0, 1])
    pitch_axis = np.cross(radial, vertical)

    rotations = []
    for pitch in (q2, q2 + q3, q2 + q3 + q4):
        c, s = np.cos(pitch), np.sin(pitch)
        rotations.append(np.column_stack((c*radial + s*vertical,
                                          -pitch_axis, -s*radial + c*vertical)))

    base, shoulder = np.zeros(3), H * vertical
    elbow = shoulder + LA * rotations[0][:, 0] + D3 * pitch_axis
    wrist = elbow + LB * rotations[1][:, 0]
    return (np.stack((vertical, pitch_axis, pitch_axis, pitch_axis)),
            np.stack((base, shoulder, elbow, wrist)), rotations)


def body_jacobians(q, payload):
    axes, origins, rotations = geometry(q)
    for segment, body in zip((0, 1, 2, 2), (*CAD_BODIES, payload)):
        n = segment + 2
        rotation = rotations[segment]
        position = origins[segment + 1] + rotation @ body.offset
        jv = np.cross(axes[:n], position - origins[:n]).T
        jw = axes[:n].T
        inertia = rotation @ body.inertia @ rotation.T
        yield n, body.mass, position, inertia, jv, jw


def mass_matrix(q, payload=NOMINAL_CUP):
    matrix = np.zeros((4, 4), dtype=np.result_type(np.asarray(q), float))
    for n, mass, _, inertia, jv, jw in body_jacobians(q, payload):
        matrix[:n, :n] += mass * jv.T @ jv + jw.T @ inertia @ jw
    return matrix


def inverse_dynamics(q, qd, qdd, payload=NOMINAL_CUP):
    """Return physical actuator torques in N m via body Newton–Euler equations."""
    qd, qdd = np.asarray(qd), np.asarray(qdd)
    axes, origins, _ = geometry(q)
    axes_dot = np.cross(axes[0], axes) * qd[0]
    origins_dot = np.array([
        qd[:i] @ np.cross(axes[:i], origin - origins[:i])
        for i, origin in enumerate(origins)
    ])
    tau = np.zeros(4)
    for n, mass, position, inertia, jv, jw in body_jacobians(q, payload):
        rates, accels = qd[:n], qdd[:n]
        velocity, omega = jv @ rates, jw @ rates
        jv_dot = np.cross(axes_dot[:n], position - origins[:n])
        jv_dot += np.cross(axes[:n], velocity - origins_dot[:n])
        acceleration = jv @ accels + rates @ jv_dot
        alpha = jw @ accels + rates @ axes_dot[:n]

        force = mass * (acceleration - GRAVITY)
        moment = inertia @ alpha + np.cross(omega, inertia @ omega)
        tau[:n] += jv.T @ force + jw.T @ moment
    return tau


def forward_dynamics(q, qd, tau, payload=NOMINAL_CUP):
    bias = inverse_dynamics(q, qd, np.zeros(4), payload)
    return np.linalg.solve(mass_matrix(q, payload), np.asarray(tau) - bias)


def potential_energy(q, payload):
    """Compute gravity potential independently from the analytical COM heights."""
    _, q2, q3, q4 = q
    phi, beta = q2 + q3, q2 + q3 + q4
    m_a, m_b, m_w = CAD_MASSES
    shoulder_height = H
    elbow_height = shoulder_height + LA * np.sin(q2)
    wrist_height = elbow_height + LB * np.sin(phi)
    z_a = shoulder_height + 0.125 * np.sin(q2)
    z_b = elbow_height + 0.10728 * np.sin(phi)
    z_w = wrist_height + 0.07309 * np.sin(beta) - 0.00093 * np.cos(beta)
    x, _, z = payload.offset
    z_load = wrist_height + x * np.sin(beta) + z * np.cos(beta)
    return -GRAVITY[2] * (m_a*z_a + m_b*z_b + m_w*z_w + payload.mass*z_load)


def lagrange_check(q, qd, qdd, payload):
    """Evaluate Christoffel terms and the gravity gradient by complex step."""
    step = 1e-24
    shifts = q + 1j * step * np.eye(4)
    derivative = np.array([mass_matrix(state, payload).imag / step for state in shifts])
    restoring = np.array([potential_energy(state, payload).imag / step for state in shifts])
    symbols = 0.5 * (derivative.transpose(1, 2, 0)
                     + derivative.transpose(1, 0, 2) - derivative)
    return mass_matrix(q, payload) @ qdd + np.einsum("ijk,j,k->i", symbols, qd, qd) + restoring


def validate(endpoints):
    rng = np.random.default_rng(20261128)
    worst_error, worst_roundtrip, symmetry_error = 0.0, 0.0, 0.0
    smallest_eigenvalue = np.inf
    payloads = tuple(LOAD_CASES.values())
    for index in range(300):
        q = rng.uniform(-np.pi, np.pi, 4)
        qd, qdd = rng.uniform(-2, 2, size=(2, 4))
        payload = payloads[index % len(payloads)]
        matrix = mass_matrix(q, payload)
        tau = inverse_dynamics(q, qd, qdd, payload)
        worst_error = max(worst_error, np.max(np.abs(tau - lagrange_check(q, qd, qdd, payload))))
        worst_roundtrip = max(worst_roundtrip, np.max(np.abs(qdd - forward_dynamics(q, qd, tau, payload))))
        symmetry_error = max(symmetry_error, np.max(np.abs(matrix - matrix.T)))
        smallest_eigenvalue = min(smallest_eigenvalue, np.linalg.eigvalsh(matrix)[0])

    zero = np.zeros(4)
    static_matches, nominal_matches = {}, {}
    chapter_04 = {"A": [0, 3.5041, 1.8287, 0.5182], "B": [0, 3.2186, 1.7476, 0.5182]}
    chapter_05 = {"A": [0, 3.0393, 1.5397, 0.4205], "B": [0, 2.7871, 1.4705, 0.4205]}
    for name, q in endpoints.items():
        hold = inverse_dynamics(q, zero, zero)
        design_hold = inverse_dynamics(q, zero, zero, POINT_LOAD)
        nominal_matches[name] = np.max(np.abs(hold - chapter_05[name]))
        static_matches[name] = np.max(np.abs(design_hold - chapter_04[name]))
    assert max(static_matches.values()) < 5e-5
    assert max(nominal_matches.values()) < 5e-5
    assert worst_error < 1e-12 and worst_roundtrip < 1e-10
    assert symmetry_error < 1e-12 and smallest_eigenvalue > 0
    return {
        "cases": 300, "newton_euler_vs_lagrange_nm": worst_error,
        "forward_inverse_roundtrip_rad_s2": worst_roundtrip,
        "mass_matrix_symmetry_kg_m2": symmetry_error,
        "min_sampled_mass_matrix_eigenvalue_kg_m2": smallest_eigenvalue,
        "max_difference_from_rounded_chapter_04_nm": static_matches,
        "max_difference_from_rounded_nominal_chapter_05_nm": nominal_matches,
    }


def check_step(path):
    """Independently integrate the assembled CAD solids and undo export pitch."""
    import cadquery
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    solids = cadquery.importers.importStep(str(path)).solids().vals()
    if len(solids) != 3:
        raise ValueError("The Group B2 STEP is expected to contain three solids.")
    solids.sort(key=lambda solid: solid.Volume(), reverse=True)

    results = []
    for solid, angle, expected in zip(solids, (0, 0.102176421, 0.960108505), CAD_TENSORS):
        properties = GProp_GProps()
        BRepGProp.VolumeProperties_s(solid.wrapped, properties, 1e-10)
        moments = properties.MatrixOfInertia()
        tensor = 0.0027 * np.array([
            [moments.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)
        ])
        c, s = np.cos(np.deg2rad(angle)), np.sin(np.deg2rad(angle))
        neutral = np.array([[1, 0, 0], [0, c, s], [0, -s, c]])
        tensor = neutral @ tensor @ neutral.T
        error = np.max(np.abs(tensor - expected))
        assert error < 0.02  # g mm², with 0.01 g mm² report resolution
        results.append({"volume_mm3": properties.Mass(),
                        "neutral_physical_yz_g_mm2": tensor[1, 2],
                        "max_tensor_difference_g_mm2": error})
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-step", metavar="PATH")
    args = parser.parse_args()
    endpoints = {"A": endpoint_ik(0.350, -0.150, 0.200),
                 "B": endpoint_ik(0.250, 0.250, 0.200)}
    zero = np.zeros(4)
    qd = N @ np.array([0.8, 0.3, -0.2])
    qdd = N @ np.array([1.0, 0.5, -0.25])
    results = {
        "verification": validate(endpoints),
        "endpoints_deg": {name: np.rad2deg(q).tolist() for name, q in endpoints.items()},
        "joint_velocity_rad_s": qd.tolist(),
        "joint_acceleration_rad_s2": qdd.tolist(),
        "cases": {},
    }
    for label, payload in LOAD_CASES.items():
        q = endpoints["A"]
        matrix = mass_matrix(q, payload)
        g = inverse_dynamics(q, zero, zero, payload)
        results["cases"][label] = {
            "payload_mass_kg": payload.mass,
            "payload_COM_above_TCP_m": payload.offset[2],
            "payload_inertia_diagonal_kg_m2": np.diag(payload.inertia).tolist(),
            "holding_A_nm": g.tolist(),
            "holding_B_nm": inverse_dynamics(endpoints["B"], zero, zero, payload).tolist(),
            "mass_matrix_A_kg_m2": matrix.tolist(),
            "accelerative_A_nm": (matrix @ qdd).tolist(),
            "velocity_dependent_A_nm": (inverse_dynamics(q, qd, zero, payload) - g).tolist(),
            "example_torque_A_nm": inverse_dynamics(q, qd, qdd, payload).tolist(),
        }
    if args.check_step:
        results["step_check"] = check_step(args.check_step)
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()

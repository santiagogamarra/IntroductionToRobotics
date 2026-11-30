#!/usr/bin/env python3
"""Plan and verify the Chapter 06 lift, transfer and lower trajectory.

Place the Chapter 04 Jacobian and Chapter 05 dynamics scripts alongside
this file, or give their directory with --model-dir. Requires NumPy and
Matplotlib. For the optional solid checks, also provide the Group B2 STEP
with --step and place both Chapter 03 scripts in the model directory.
The solid checks additionally require CadQuery and OCP.

Run: python 06_Trajectories_Cup_Holder.py --output-dir chapter06_results
"""

import argparse
import csv
from importlib import import_module
import json
from pathlib import Path
import sys

import numpy as np


TRAVEL_HEIGHT = 0.260
DURATIONS = np.array([1.0, 2.5, 1.0])
WAYPOINT_NAMES = ("A", "A up", "B up", "B")
PHASE_NAMES = ("Lift", "Transfer", "Lower")
CASE_NAMES = ("nominal", "point")
CASE_LABELS = ("53 mm cup at 80% fill", "0.500 kg point load")
JOINT_COLORS = ("#164d79", "#af492c", "#356f60", "#72508a")
RATE_LIMITS = np.array([75., 60., 60., 60.])
ACCELERATION_LIMITS = np.array([160., 140., 140., 140.])


def get_waypoints(kinematics):
    start, goal = kinematics.A, kinematics.B
    return np.array([start, [*start[:2], TRAVEL_HEIGHT],
                     [*goal[:2], TRAVEL_HEIGHT], goal])


def law(r, order):
    """Return the progression and its first two derivatives in normalized time."""
    if order == 3:
        return r**2 * (3 - 2*r), 6*r*(1-r), 6*(1-2*r)
    # Symmetric evaluation avoids endpoint cancellation near r=1.
    small = np.minimum(r, 1-r)
    value = small**3 * (10 - 15*small + 6*small**2)
    position = np.where(r <= 0.5, value, 1-value)
    return position, 30*r**2*(1-r)**2, 60*r*(1-r)*(1-2*r)


def jacobian_rate(q, rate, position, velocity, kinematics):
    """Analytic total time derivative of the 3x3 upright position Jacobian."""
    q1, q2, q3 = q[:3]
    q1d, q2d, q3d = rate[:3]
    phi = q2 + q3
    phid = q2d + q3d
    radial = np.array([np.cos(q1), np.sin(q1), 0.])
    tangent = np.array([-np.sin(q1), np.cos(q1), 0.])
    vertical = np.array([0., 0., 1.])
    v = position[2] - kinematics.H
    ud = -kinematics.LA*np.sin(q2)*q2d - kinematics.LB*np.sin(phi)*phid
    return np.column_stack((
        [-velocity[1], velocity[0], 0.],
        -velocity[2]*radial - v*q1d*tangent + ud*vertical,
        -kinematics.LB*(np.cos(phi)*phid*radial + np.sin(phi)*q1d*tangent
                        + np.sin(phi)*phid*vertical),
    ))


def sample_path(waypoints, order, intervals, kinematics, dynamics):
    progress = np.linspace(0., 1., intervals + 1)
    s, ds, dds = law(progress, order)
    phases = []
    time = 0.
    for start, end, duration in zip(waypoints, waypoints[1:], DURATIONS):
        delta = end - start
        position = start + s[:, None]*delta
        velocity = ds[:, None]*delta/duration
        acceleration = dds[:, None]*delta/duration**2
        q = np.array([kinematics.ik_adopted(p) for p in position])
        matrices = np.array([kinematics.reduced_jacobian(joints[:3]) for joints in q])
        independent_rate = np.linalg.solve(matrices, velocity[..., None])[..., 0]
        rate = independent_rate @ kinematics.N.T
        matrix_rate = np.array([jacobian_rate(*state, kinematics)
                                for state in zip(q, rate, position, velocity)])
        rhs = acceleration - np.einsum("nij,nj->ni", matrix_rate, independent_rate)
        independent_acceleration = np.linalg.solve(matrices, rhs[..., None])[..., 0]
        joint_acceleration = independent_acceleration @ kinematics.N.T
        torque = {}
        for case in CASE_NAMES:
            payload = dynamics.LOAD_CASES[case]
            torque[case] = np.array([
                dynamics.inverse_dynamics(*state, payload)
                for state in zip(q, rate, joint_acceleration)
            ])
        phases.append(dict(time=time+duration*progress, position=position, velocity=velocity,
                           acceleration=acceleration, q=q, rate=rate,
                           joint_acceleration=joint_acceleration, jacobian=matrices,
                           jacobian_rate=matrix_rate, torque=torque))
        time += duration
    return phases


def stack(phases, key):
    return np.concatenate([phase[key] for phase in phases])


def join_values(phases, extract):
    values = [extract(phase) for phase in phases]
    return np.array([right[0] - left[-1] for left, right in zip(values, values[1:])])


def integrate_uniform(values, duration):
    """Composite trapezoidal integral on a uniform phase grid."""
    return duration/(len(values)-1) * (0.5*(values[0]+values[-1]) + values[1:-1].sum(axis=0))


def analytic_bounds(waypoints, kinematics):
    """Bound every point of all three segments, independent of time sampling."""
    # The horizontal radius extrema occur at the segment endpoints or projection.
    a, b = waypoints[1:3, :2]
    d = b - a
    at_minimum = np.clip(-(a @ d)/(d @ d), 0., 1.)
    radii = np.linalg.norm([a, b, a + at_minimum*d], axis=1)
    u = np.sqrt([radii.min()**2 - kinematics.D3**2, radii.max()**2 - kinematics.D3**2])
    w = u - kinematics.LT
    v = np.array([waypoints[:, 2].min(), waypoints[:, 2].max()]) - kinematics.H
    assert w[0] > 0 and v[0] > 0

    # On the vertical legs w is fixed. On the horizontal leg v is fixed.
    radial_pairs = np.sqrt(np.sum(np.array([
        [w[1], v[0]], [w[1], v[1]], [w[0], v[1]],
        [np.sqrt(b @ b - kinematics.D3**2) - kinematics.LT, v[0]],
    ])**2, axis=1))
    wrist_radius = np.array([radial_pairs.min(), radial_pairs.max()])
    la, lb = kinematics.LA, kinematics.LB
    elbow_cos = (wrist_radius**2 - la**2 - lb**2)/(2*la*lb)
    elbow_flexion = np.arccos(elbow_cos[::-1])
    assert elbow_flexion[0] > 0 and la*np.cos(elbow_flexion[1]) + lb > 0

    raw_yaw = np.arctan2(waypoints[:, 1], waypoints[:, 0])
    yaw = (np.array([raw_yaw.min(), raw_yaw.max()])
           + np.arctan2(kinematics.D3, u[::-1]))
    shoulder = (np.arctan2(v, w[::-1])
                + np.arctan2(lb*np.sin(elbow_flexion), la+lb*np.cos(elbow_flexion)))
    bounds = np.rad2deg([yaw, shoulder, -elbow_flexion[::-1], elbow_flexion - shoulder[::-1]])
    limits = kinematics.LIMITS_DEG
    assert np.all(bounds[:, 0] > limits[:, 0]) and np.all(bounds[:, 1] < limits[:, 1])
    return {
        "u_range_m": u.tolist(),
        "wrist_radius_range_m": wrist_radius.tolist(),
        "continuous_joint_bounds_deg": bounds.tolist(),
        "determinant_lower_bound_m3_per_rad3": float(u[0]*la*lb*np.sin(elbow_flexion).min()),
    }


def summarize(phases, dynamics):
    q = np.rad2deg(stack(phases, "q"))
    jacobian = stack(phases, "jacobian")
    singular_values = np.linalg.svd(jacobian, compute_uv=False)
    torque = {}
    for name in CASE_NAMES:
        segments = [phase["torque"][name] for phase in phases]
        values = np.concatenate(segments)
        gravity = [dynamics.inverse_dynamics(phase["q"][edge], np.zeros(4), np.zeros(4),
                                            dynamics.LOAD_CASES[name])
                   for phase, edge in ((phases[0], 0), (phases[-1], -1))]
        joins = join_values(phases, lambda phase: phase["torque"][name])
        torque[name] = {
            "absolute_peak_nm": np.abs(values).max(axis=0).tolist(),
            "rms_nm": np.sqrt(sum(integrate_uniform(segment**2, duration)
                                  for segment, duration in zip(segments, DURATIONS))
                              / DURATIONS.sum()).tolist(),
            "endpoints_nm": [values[0].tolist(), values[-1].tolist()],
            "start_and_stop_torque_steps_nm": [float(np.max(np.abs(values[0] - gravity[0]))),
                                               float(np.max(np.abs(gravity[1] - values[-1])))],
            "join_torque_steps_nm": np.max(np.abs(joins), axis=1).tolist(),
        }
    endpoint_acceleration = np.array([[phase["acceleration"][0], phase["acceleration"][-1]]
                                      for phase in phases])
    return {
        "time_s": float(DURATIONS.sum()),
        "waypoint_joints_deg": np.rad2deg(np.array([phases[0]["q"][0]]
                                                    + [phase["q"][-1] for phase in phases])).tolist(),
        "joint_ranges_deg": np.column_stack((q.min(axis=0), q.max(axis=0))).tolist(),
        "min_singular_value_m_per_rad": float(singular_values[:, -1].min()),
        "max_jacobian_condition_number": float(np.max(singular_values[:, 0]/singular_values[:, -1])),
        "min_jacobian_determinant": float(np.linalg.det(jacobian).min()),
        "peak_tcp_speed_m_s": float(np.linalg.norm(stack(phases, "velocity"), axis=1).max()),
        "peak_tcp_acceleration_m_s2": float(np.linalg.norm(stack(phases, "acceleration"), axis=1).max()),
        "peak_joint_speed_deg_s": np.rad2deg(np.abs(stack(phases, "rate")).max(axis=0)).tolist(),
        "peak_joint_acceleration_deg_s2": np.rad2deg(
            np.abs(stack(phases, "joint_acceleration")).max(axis=0)).tolist(),
        "tcp_acceleration_jump_at_joins_m_s2": np.linalg.norm(
            join_values(phases, lambda phase: phase["acceleration"]), axis=1).tolist(),
        "tcp_endpoint_accelerations_m_s2": np.linalg.norm(
            endpoint_acceleration[[0, -1], [0, -1]], axis=1).tolist(),
        "torque": torque,
    }


def verify(phases, kinematics, dynamics):
    zero = np.zeros(4)
    dq_step = 1e-5
    maxima = dict(tcp_position_m=0., cup_axis=0., jacobian_rate_m_per_rad_s=0.,
                  torque_nm=0., endpoint_holding_nm=0.)
    for phase in phases:
        for q, p in zip(phase["q"], phase["position"]):
            transform, *_ = kinematics.mdh(q)
            maxima["tcp_position_m"] = max(maxima["tcp_position_m"],
                                          np.linalg.norm(transform[:3, 3] - p))
            maxima["cup_axis"] = max(maxima["cup_axis"],
                                     np.linalg.norm(transform[:3, 2]-[0, 0, 1]))
        for i in np.linspace(0, len(phase["q"])-1, 9, dtype=int):
            q, qd, qdd = (phase[key][i] for key in ("q", "rate", "joint_acceleration"))
            s = q[:3]
            shift = dq_step*qd[:3]
            matrix_rate_fd = (kinematics.reduced_jacobian(s+shift)
                              - kinematics.reduced_jacobian(s-shift))/(2*dq_step)
            err = np.max(np.abs(matrix_rate_fd-phase["jacobian_rate"][i]))
            maxima["jacobian_rate_m_per_rad_s"] = max(maxima["jacobian_rate_m_per_rad_s"], err)
            for name in CASE_NAMES:
                torque = dynamics.lagrange_check(q, qd, qdd, dynamics.LOAD_CASES[name])
                err = np.max(np.abs(torque - phase["torque"][name][i]))
                maxima["torque_nm"] = max(maxima["torque_nm"], err)
        for key in ("rate", "joint_acceleration"):
            assert np.allclose(phase[key][[0, -1]], 0., atol=1e-12, rtol=0.)
        for i in (0, -1):
            for name in CASE_NAMES:
                hold = dynamics.inverse_dynamics(phase["q"][i], zero, zero, dynamics.LOAD_CASES[name])
                err = np.max(np.abs(hold - phase["torque"][name][i]))
                maxima["endpoint_holding_nm"] = max(maxima["endpoint_holding_nm"], err)
    for key in ("position", "velocity", "acceleration", "q", "rate", "joint_acceleration"):
        assert np.allclose(join_values(phases, lambda phase: phase[key]), 0., atol=1e-12, rtol=0.)
    tolerance = [1e-10, 1e-10, 1e-8, 1e-10, 1e-10]
    assert np.all(np.array(list(maxima.values())) < tolerance), maxima
    return maxima


def check_solids(step, waypoints, kinematics, intervals):
    """Check each pair over a uniform spatial grid and compare CAD and DH TCPs."""
    cad = import_module("03_Cup_Holder_CAD_Endpoint_Check")
    model = cad.load_cad(step)
    pairs = ((0, 1, "upper_forearm"), (0, 2, "upper_holder"), (1, 2, "forearm_holder"))
    common = {name: 0. for _, _, name in pairs}
    distance = {name: np.inf for _, _, name in pairs}
    min_z, max_error, max_axis_error = np.inf, 0., 0.
    for index, (start, end) in enumerate(zip(waypoints, waypoints[1:])):
        targets = np.linspace(start, end, intervals+1)
        for target in targets[int(index > 0):]:
            q = kinematics.ik_adopted(target)
            solids = cad.articulate(model, np.rad2deg(q))
            floor = cad.support_floor(solids[-1])
            tcp = cad.vector(floor.Center())
            normal = cad.vector(floor.normalAt())
            max_error = max(max_error, np.linalg.norm(tcp-target*1000))
            max_axis_error = max(max_axis_error, np.linalg.norm(normal-[0, 0, 1]))
            min_z = min(min_z, *(solid.BoundingBox().zmin for solid in solids))
            for i, j, name in pairs:
                common[name] = max(common[name], cad.overlap_volume(solids[i], solids[j]))
                distance[name] = min(distance[name], solids[i].distance(solids[j]))
    assert max(common.values()) < 1e-6 and min_z > 0.
    assert max_error < 1e-6 and max_axis_error < 1e-10
    return {
        "step": step.name,
        "samples": 3*intervals+1,
        "minimum_link_height_mm": min_z,
        "maximum_cad_tcp_error_mm": max_error,
        "maximum_cad_axis_error": max_axis_error,
        "maximum_pair_overlap_mm3": common,
        "minimum_pair_distance_mm": distance,
    }


def write_csv(phases, path):
    keys = ("position", "velocity", "acceleration", "q", "rate", "joint_acceleration")
    headings = ["time_s", "phase"]
    for name, labels, unit in (("tcp", "xyz", "m"), ("tcp_v", "xyz", "m_s"),
                               ("tcp_a", "xyz", "m_s2"), ("q", "1234", "rad"),
                               ("qd", "1234", "rad_s"), ("qdd", "1234", "rad_s2"),
                               ("tau_nominal", "1234", "nm"), ("tau_point", "1234", "nm")):
        headings.extend(f"{name}{label}_{unit}" for label in labels)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(headings)
        for index, phase in enumerate(phases):
            data = np.column_stack([*(phase[key] for key in keys),
                                    *(phase["torque"][key] for key in CASE_NAMES)])
            for time, row in zip(phase["time"][int(index > 0):], data[int(index > 0):]):
                writer.writerow([f"{time:.9g}", PHASE_NAMES[index], *map("{:.12g}".format, row)])


def make_figures(waypoints, quintic, cubic, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9,
                         "axes.spines.top": False, "axes.spines.right": False,
                         "axes.labelcolor": "#222222", "axes.edgecolor": "#a0a0a0",
                         "savefig.dpi": 230})
    figure = plt.figure(figsize=(8, 3.05), layout="constrained")
    grid = figure.add_gridspec(1, 2, wspace=0.17)
    ax = figure.add_subplot(grid[0], projection="3d")
    points = 1000*waypoints
    ax.plot(*points.T, color=JOINT_COLORS[0], lw=2.6, marker="o", markersize=4)
    for point, label in zip(points, WAYPOINT_NAMES):
        ax.text(*(point + [5, 4, 3]), label, fontsize=8)
    ax.set(xlabel="x (mm)", ylabel="y (mm)", zlabel="z (mm)", zlim=(190, 280),
           xticks=[250, 300, 350], yticks=[-150, 0, 150, 250],
           zticks=[200, 220, 240, 260, 280])
    ax.set_box_aspect((1, 1.4, 0.68), zoom=1.06)
    ax.view_init(elev=24, azim=-18)
    ax = figure.add_subplot(grid[1])
    labels = ("x", "y", "z")
    for component, label in enumerate(labels):
        ax.plot(stack(quintic, "time"), stack(quintic, "position")[:, component]*1000,
                lw=1.8, label=label, color=JOINT_COLORS[component])
    ax.set(xlabel="Time (s)", ylabel="TCP position (mm)", xticks=np.arange(0, 4.51, 0.5))
    ax.legend(ncol=3, frameon=False, loc="lower right")
    mark_phases(ax)
    figure.savefig(output/"cartesian_path.png")
    plt.close(figure)

    figure, axes = plt.subplots(3, 1, figsize=(8, 4.55), sharex=True, layout="constrained")
    for ax, key, label in zip(axes, ("q", "rate", "joint_acceleration"),
                              ("Angle (°)", "Rate (°/s)", "Acceleration (°/s²)")):
        values = np.rad2deg(stack(quintic, key))
        for j, color in enumerate(JOINT_COLORS):
            ax.plot(stack(quintic, "time"), values[:, j], color=color, lw=1.55, label=f"q{j+1}")
        ax.set_ylabel(label)
        mark_phases(ax)
    handles, labels = axes[0].get_legend_handles_labels()
    figure.legend(handles, labels, ncol=4, frameon=False, loc="outside upper center")
    axes[-1].set_xlabel("Time (s)")
    figure.savefig(output/"joint_motion.png")
    plt.close(figure)

    figure, axes = plt.subplots(1, 2, figsize=(8, 2.65), sharey=True, layout="constrained")
    for ax, case, title in zip(axes, CASE_NAMES, CASE_LABELS):
        torque = np.concatenate([phase["torque"][case] for phase in quintic])
        for j, color in enumerate(JOINT_COLORS):
            ax.plot(stack(quintic, "time"), torque[:, j], color=color, lw=1.55, label=f"Joint {j+1}")
        ax.set(xlabel="Time (s)", title=title)
        mark_phases(ax)
    axes[0].set_ylabel("Actuator torque (N·m)")
    handles, labels = axes[1].get_legend_handles_labels()
    figure.legend(handles, labels, ncol=4, frameon=False, loc="outside lower center")
    figure.savefig(output/"actuator_torques.png")
    plt.close(figure)

    figure, ax = plt.subplots(figsize=(8, 2.45), layout="constrained")
    for phases, label, color in ((cubic, "Cubic", JOINT_COLORS[1]),
                                  (quintic, "Quintic", JOINT_COLORS[0])):
        time = stack(phases, "time")
        magnitude = np.linalg.norm(stack(phases, "acceleration"), axis=1)
        ax.plot(np.r_[0., time, time[-1]], np.r_[0., magnitude, 0.],
                color=color, lw=1.65, label=label)
    ax.set(xlabel="Time (s)", ylabel="TCP acceleration norm (m/s²)")
    mark_phases(ax)
    ax.legend(frameon=False)
    figure.savefig(output/"timing_comparison.png")
    plt.close(figure)


def mark_phases(ax):
    for boundary in np.cumsum(DURATIONS)[:-1]:
        ax.axvline(boundary, lw=0.75, color="#9a9a9a", ls="--", zorder=0)
    ax.set_xlim(0., DURATIONS.sum())
    ax.grid(axis="y", lw=0.45, color="#e2e3e5", zorder=0)


def positive_int(text):
    value = int(text)
    if value < 1:
        raise argparse.ArgumentTypeError("sample count must be positive")
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model-dir", type=Path, default=Path(__file__).resolve().parent)
    parser.add_argument("--output-dir", type=Path, default=Path("chapter06_results"))
    parser.add_argument("--intervals", type=positive_int, default=400, help="time intervals per phase")
    parser.add_argument("--step", type=Path, help="optional three-solid Group B2 STEP")
    parser.add_argument("--cad-intervals", type=positive_int, default=80,
                        help="CAD spatial intervals per phase (default: 80)")
    args = parser.parse_args()

    sys.path.insert(0, str(args.model_dir.resolve()))
    kinematics = import_module("04_Jacobian_Cup_Holder")
    dynamics = import_module("05_Dynamics_Cup_Holder")
    waypoints = get_waypoints(kinematics)
    bounds = analytic_bounds(waypoints, kinematics)
    quintic = sample_path(waypoints, 5, args.intervals, kinematics, dynamics)
    cubic = sample_path(waypoints, 3, args.intervals, kinematics, dynamics)
    report = {
        "waypoints_m": dict(zip(WAYPOINT_NAMES, waypoints.tolist())),
        "phase_times_s": DURATIONS.tolist(),
        "path_length_m": float(np.linalg.norm(np.diff(waypoints, axis=0), axis=1).sum()),
        "unique_time_samples": 3*args.intervals+1,
        "nominal_mass_kg": dynamics.NOMINAL_CUP.mass,
        "design_mass_kg": dynamics.POINT_LOAD.mass,
        "analytic_path_bounds": bounds,
        "verification": verify(quintic, kinematics, dynamics),
        "quintic": summarize(quintic, dynamics),
        "cubic": summarize(cubic, dynamics),
        "theoretical_rate_limits_deg_s": RATE_LIMITS.tolist(),
        "theoretical_acceleration_limits_deg_s2": ACCELERATION_LIMITS.tolist(),
    }
    assert np.all(np.array(report["quintic"]["peak_joint_speed_deg_s"]) <= RATE_LIMITS)
    assert np.all(np.array(report["quintic"]["peak_joint_acceleration_deg_s2"]) <= ACCELERATION_LIMITS)
    if args.step:
        report["cad"] = check_solids(args.step, waypoints, kinematics, args.cad_intervals)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    (args.output_dir/"summary.json").write_text(json.dumps(report, indent=2)+"\n", encoding="utf-8")
    write_csv(quintic, args.output_dir/"quintic_trajectory.csv")
    make_figures(waypoints, quintic, cubic, args.output_dir)
    print(f"Chapter 06 results saved to {args.output_dir.resolve()}")


if __name__ == "__main__":
    main()

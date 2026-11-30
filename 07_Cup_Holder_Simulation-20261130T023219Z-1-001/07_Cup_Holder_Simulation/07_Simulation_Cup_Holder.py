#!/usr/bin/env python3
"""Reproduce the Group B2 upright-cup transfer and verify the rigid model.

Run from the package directory. NumPy, SciPy and Matplotlib are required.
CadQuery enables the three-solid check and CAD visualizations. FFmpeg
is also required to render the optional MP4.

    python 07_Simulation_Cup_Holder.py --check-cad --video
"""

import argparse
import csv
from importlib import import_module
import json
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp
from scipy.interpolate import CubicSpline

kinematics = import_module("04_Jacobian_Cup_Holder")
dynamics = import_module("05_Dynamics_Cup_Holder")
trajectory = import_module("06_Trajectories_Cup_Holder")
DEFAULT_STEP = Path(__file__).with_name("Cup_Holder_Arm_GroupB2.STEP")


def replay(phases, case, *, local):
    """Integrate four joints with interpolated torque and no feedback.

    The local check restarts from the reference state every 0.125 s.
    The uninterrupted run carries its state forward until a nominal
    joint position limit is reached. Neither run constrains the wrist.
    """
    first = phases[0]
    state = np.r_[first["q"][0], first["rate"][0]]
    results = []
    payload = dynamics.LOAD_CASES[case]
    lower, upper = np.deg2rad(kinematics.LIMITS_DEG).T
    waypoints = trajectory.get_waypoints(kinematics)

    def joint_margin(t, state):
        return min(np.min(state[:4]-lower), np.min(upper-state[:4]))

    joint_margin.terminal = True
    joint_margin.direction = -1
    stop = None

    for phase, duration in zip(phases, trajectory.DURATIONS):
        time = phase["time"]
        feedforward = CubicSpline(time, phase["torque"][case])

        def rhs(t, state):
            q, qd = state[:4], state[4:]
            return np.r_[qd, dynamics.forward_dynamics(q, qd, feedforward(t), payload)]

        windows = round(duration/0.125) if local else 1
        edges = np.linspace(0, len(time)-1, windows+1, dtype=int)
        for begin, end in zip(edges, edges[1:]):
            if local:
                state = np.r_[phase["q"][begin], phase["rate"][begin]]
            ts = time[begin:end+1]
            solution = solve_ivp(
                rhs, (ts[0], ts[-1]), state, method="DOP853", t_eval=ts,
                rtol=1e-12, atol=1e-13, max_step=duration/80,
                events=None if local else joint_margin,
            )
            if not solution.success:
                raise RuntimeError(solution.message)
            sampled = solution.t
            states = solution.y.T
            targets = phase["position"][begin:begin+len(sampled)]
            if solution.status == 1:
                stop_time = float(solution.t_events[0][0])
                stop_state = solution.y_events[0][0]
                gaps = np.column_stack((stop_state[:4]-lower, upper-stop_state[:4]))
                joint, side = np.unravel_index(np.argmin(gaps), gaps.shape)
                stop = {"time_s": stop_time, "joint": int(joint+1),
                        "bound": ("lower", "upper")[side],
                        "angle_deg": float(np.rad2deg(stop_state[joint]))}
                if stop_time > sampled[-1]:
                    sampled = np.r_[sampled, stop_time]
                    states = np.vstack((states, stop_state))
                    targets = np.vstack((targets, reference_pose(stop_time, waypoints)[1]/1000))
            state = states[-1]
            position, rotation = map(np.asarray, zip(*(kinematics.fk(q) for q in states[:, :4])))
            z_axis = rotation[:, :, 2]
            tilt = np.rad2deg(np.arctan2(np.linalg.norm(z_axis[:, :2], axis=1), z_axis[:, 2]))
            reference_joints = np.array([kinematics.ik_adopted(p) for p in targets])
            results.append({
                "time": sampled, "q": states[:, :4], "rate": states[:, 4:],
                "position": position, "tilt_deg": tilt,
                "tcp_error_m": np.linalg.norm(position - targets, axis=1),
                "joint_error_deg": np.max(np.abs(np.rad2deg(states[:, :4] - reference_joints)), axis=1),
            })
            if stop is not None:
                return results, stop
    return results, stop


def replay_metrics(results):
    return {
        "max_tcp_error_mm": float(1000*max(p["tcp_error_m"].max() for p in results)),
        "final_sample_tcp_error_mm": float(1000*results[-1]["tcp_error_m"][-1]),
        "max_tilt_deg": float(max(p["tilt_deg"].max() for p in results)),
        "max_joint_error_deg": float(max(p["joint_error_deg"].max() for p in results)),
        "end_max_joint_speed_deg_s": float(np.abs(np.rad2deg(results[-1]["rate"][-1])).max()),
    }


def write_replay(results, path):
    components = [f"q{i}_rad" for i in range(1, 5)]
    components += [f"qd{i}_rad_s" for i in range(1, 5)]
    components += [f"tcp_{axis}_m" for axis in "xyz"]
    components += ["tcp_error_m", "joint_max_error_deg", "cup_tilt_deg"]
    keys = ("time", "q", "rate", "position", "tcp_error_m", "joint_error_deg", "tilt_deg")
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["t_s", *components])
        for i, phase in enumerate(results):
            rows = np.column_stack([phase[key] for key in keys])
            writer.writerows(rows[int(i > 0):])


def reference_pose(t, waypoints):
    joins = np.r_[0., np.cumsum(trajectory.DURATIONS)]
    phase = min(int(np.searchsorted(joins[1:], t, side="right")), len(joins)-2)
    r = (t - joins[phase]) / trajectory.DURATIONS[phase]
    fraction = trajectory.law(r, 5)[0]
    target = waypoints[phase] + fraction*(waypoints[phase+1] - waypoints[phase])
    return kinematics.ik_adopted(target), target*1000, phase


def plot_replay(results, output):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 2, figsize=(8.1, 2.45), layout="constrained")
    for (case, phases), color, label in zip(results.items(), ("#196393", "#c35027"),
                                           ("Nominal cup", "Design load")):
        t = trajectory.stack(phases, "time")
        axes[0].plot(t, 1000*trajectory.stack(phases, "tcp_error_m"), color=color, label=label)
        axes[1].plot(t, trajectory.stack(phases, "tilt_deg"), color=color, label=label)
    for ax, ylabel in zip(axes, ("TCP position error (mm)", "Cup tilt (°)")):
        ax.set(xlabel="Time (s)", ylabel=ylabel, xlim=(0, 4.5))
        ax.set_yscale("symlog", linthresh=1e-5)
        ax.set_ylim(bottom=0)
        ax.grid(alpha=0.18)
        trajectory.mark_phases(ax)
    axes[0].legend(frameon=False, loc="upper left")
    fig.savefig(output/"07_forward_replay.png", dpi=230)
    plt.close(fig)


def cad_graphics(step, waypoints, output, make_video):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    from matplotlib.colors import to_rgb

    cad = import_module("03_Cup_Holder_CAD_Endpoint_Check")
    model = cad.load_cad(step)
    colors = ("#15577d", "#467d9b", "#bc6036")
    route = 1000*waypoints

    def mesh(ax, q):
        collections = []
        for solid, color in zip(cad.articulate(model, np.rad2deg(q)), colors):
            points, indices = solid.tessellate(1.3, 0.22)
            triangles = np.array([p.toTuple() for p in points])[np.asarray(indices)]
            cross = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
            length = np.linalg.norm(cross, axis=1)
            dot = np.divide(cross @ np.array([-0.36, -0.43, 0.827]), length,
                            where=length > 0, out=np.zeros_like(length))
            rgb = (0.72 + 0.28*np.clip(dot, 0., 1.))[:, None]*to_rgb(color)
            body = Poly3DCollection(triangles, facecolors=rgb, linewidth=0, antialiased=False)
            ax.add_collection3d(body)
            collections.append(body)
        return collections

    def set_scene(ax, labels=True):
        ax.set(xlim=(0, 450), ylim=(-220, 300), zlim=(0, 420))
        ax.set_box_aspect((450, 520, 420))
        ax.view_init(elev=29, azim=-64)
        ax.grid(False)
        ax.set_proj_type("ortho")
        ax.plot(*route.T, color="#349575", linestyle="--", lw=1.25, alpha=0.85)
        ax.plot([0, 0], [0, 0], [0, 120], color="#7d8790", linestyle=":", lw=1.2)
        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
            axis.pane.set_facecolor("#eef3f5")
            axis.pane.set_edgecolor("#e5ecef")
        if labels:
            ax.set(xlabel="x (mm)", ylabel="y (mm)", zlabel="z (mm)",
                   xticks=[0, 200, 400], yticks=[-200, 0, 200], zticks=[0, 200, 400])
        else:
            ax.set_axis_off()

    def cup(ax, target):
        # Outline of the equivalent cylindrical cup used in the dynamics.
        radius = dynamics.CUP_OUTER_RADIUS*1000
        height = dynamics.CUP_HEIGHT*1000
        theta = np.linspace(0, 2*np.pi, 48)
        x, y, z = target
        xx, yy = x+radius*np.cos(theta), y+radius*np.sin(theta)
        artists = []
        for level in (z, z+height):
            artists.extend(ax.plot(xx, yy, np.full_like(xx, level), color="#217551", lw=1.1))
        for angle in (0, np.pi/2, np.pi, 3*np.pi/2):
            x_side, y_side = x+radius*np.cos(angle), y+radius*np.sin(angle)
            artists.extend(ax.plot([x_side]*2, [y_side]*2, [z, z+height], color="#217551", lw=0.8))
        artists.extend(ax.plot([x, x], [y, y], [z+height, z+height+20], color="#217551", lw=1.3))
        return artists

    record = ((0., "A  /  0.00 s"), (2.25, "Mid-transfer  /  2.25 s"), (4.5, "B  /  4.50 s"))
    fig = plt.figure(figsize=(8.25, 2.9), layout="constrained")
    for index, (t, title) in enumerate(record, 1):
        ax = fig.add_subplot(1, 3, index, projection="3d")
        set_scene(ax, labels=False)
        q, target, _ = reference_pose(t, waypoints)
        mesh(ax, q)
        cup(ax, target)
        ax.set_title(title, loc="left", color="#244c63", fontsize=10)
    fig.savefig(output/"07_cad_poses.png", dpi=230)
    plt.close(fig)
    if not make_video:
        return

    fig = plt.figure(figsize=(10.4, 5.6), facecolor="white")
    ax = fig.add_axes([0.02, 0.12, 0.67, 0.76], projection="3d")
    set_scene(ax)
    plan = fig.add_axes([0.72, 0.24, 0.235, 0.55])
    plan.plot(route[:, 0], route[:, 1], color="#349575", lw=2)
    plan.scatter(route[[0, -1], 0], route[[0, -1], 1], color="#244c63", s=24)
    for label, point in (("A", route[0]), ("B", route[-1])):
        plan.annotate(label, point[:2], xytext=(5, 4), textcoords="offset points")
    plan.set(aspect="equal", xlim=(155, 440), ylim=(-200, 300),
             xlabel="x (mm)", ylabel="y (mm)", title="Top view")
    plan.grid(alpha=0.19)
    cursor, = plan.plot([], [], "o", color="#bc6036", ms=7)
    fig.text(0.045, 0.942, "Upright cup transfer", fontsize=24, weight="bold", color="#183b52")
    fig.text(0.047, 0.894, "Group B2  /  Introduction to Robotics", fontsize=10, color="#37566a")
    status = fig.text(0.047, 0.064, "", fontsize=13, weight="bold", color="#183b52")
    fig.text(0.047, 0.026, "STEP solids with a cylindrical cup outline. The dotted stem marks the base axis.",
             fontsize=9, color="#46545d")
    fps = 24
    duration = trajectory.DURATIONS.sum()
    frame_times = np.r_[np.linspace(0, duration, round(duration*fps)+1), np.full(11, duration)]
    writer = FFMpegWriter(fps=fps, codec="h264", bitrate=2200,
                          extra_args=["-pix_fmt", "yuv420p", "-movflags", "+faststart"])
    artists = []
    with writer.saving(fig, str(output/"07_Cup_Holder_Transfer.mp4"), dpi=120):
        for time in frame_times:
            for artist in artists:
                artist.remove()
            q, target, phase = reference_pose(time, waypoints)
            artists = mesh(ax, q) + cup(ax, target)
            cursor.set_data([target[0]], [target[1]])
            label = "At B" if time == duration else trajectory.PHASE_NAMES[phase]
            status.set_text(f"{label}   /   {time:.2f} s   /   TCP z = {target[2]:.1f} mm")
            writer.grab_frame()
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path("results"))
    parser.add_argument("--step", type=Path, default=DEFAULT_STEP)
    parser.add_argument("--check-cad", action="store_true", help="check 241 poses of the three STEP solids")
    parser.add_argument("--video", action="store_true", help="render the STEP-based MP4 using FFmpeg")
    args = parser.parse_args()
    output = args.output_dir
    output.mkdir(parents=True, exist_ok=True)

    waypoints = trajectory.get_waypoints(kinematics)
    intervals = 400
    quintic = trajectory.sample_path(waypoints, 5, intervals, kinematics, dynamics)
    cubic = trajectory.sample_path(waypoints, 3, intervals, kinematics, dynamics)
    local_replays = {case: replay(quintic, case, local=True)[0] for case in trajectory.CASE_NAMES}
    open_loop = {case: replay(quintic, case, local=False) for case in trajectory.CASE_NAMES}
    metrics = {case: replay_metrics(results) for case, results in local_replays.items()}
    for case, data in metrics.items():
        if data["max_tcp_error_mm"] >= 0.01 or data["max_tilt_deg"] >= 0.01:
            raise RuntimeError(f"Local rigid-model replay exceeded numerical tolerances ({case}): {data}")
    summary = {
        "waypoints_mm": (1000*waypoints).tolist(),
        "waypoint_times_s": np.r_[0., np.cumsum(trajectory.DURATIONS)].tolist(),
        "reference_unique_samples": 3*intervals+1,
        "continuous_path_bounds": trajectory.analytic_bounds(waypoints, kinematics),
        "reference_verification": trajectory.verify(quintic, kinematics, dynamics),
        "quintic": trajectory.summarize(quintic, dynamics),
        "cubic": trajectory.summarize(cubic, dynamics),
        "local_replay": {"window_s": 0.125, "cases": metrics,
                         "acceptance": {"max_tcp_error_mm": 0.01, "max_tilt_deg": 0.01}},
        "uninterrupted_open_loop": {case: {"stop_at_joint_limit": stop, **replay_metrics(results)}
                                    for case, (results, stop) in open_loop.items()},
    }
    if args.check_cad:
        summary["cad"] = trajectory.check_solids(args.step, waypoints, kinematics, 80)
    summary_path = output/"07_Verification.json"
    summary_path.write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    trajectory.write_csv(quintic, output/"07_Reference.csv")
    for case, results in local_replays.items():
        write_replay(results, output/f"07_Local_{case}.csv")
    for case, (results, _) in open_loop.items():
        write_replay(results, output/f"07_Open_Loop_{case}.csv")
    trajectory.make_figures(waypoints, quintic, cubic, output)
    plot_replay({case: results for case, (results, _) in open_loop.items()}, output)
    if args.video or args.check_cad:
        cad_graphics(args.step, waypoints, output, args.video)
    print(f"Verification complete. See {summary_path}")


if __name__ == "__main__":
    main()

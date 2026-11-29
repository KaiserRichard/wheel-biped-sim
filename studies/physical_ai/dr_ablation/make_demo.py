"""Summarize measured episodes and render the matched nominal/worst replay on CPU."""

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter
from matplotlib.patches import Circle, Polygon
import numpy as np

from check_gates import is_primary, read_rows
from dr_harness import HERE, PUSH_DURATION_S, PUSH_LEVELS_N, PUSH_START_S, TASKS, AblationEnv, Params, fil
from run_ablation import OUT, STAGES, dump, run_episode


LABELS = ("Nominal", "Mass /\ninertia", "Joint\nlosses", "Actuation", "Delay", "IMU\nsensor", "Wheel /\nfloor")
COLORS = ("#00746e", "#9a4b17", "#3558a8")


def scores(rows):
    pitch = [row["pitch_rms_deg"] for row in rows]
    tracking = [row["tracking_rmse_m_s"] for row in rows if row["tracking_rmse_m_s"] is not None]
    return {"n": len(rows), "pass": sum(row["success"] for row in rows),
            "falls_or_disarms": sum(row["fell_or_disarmed"] for row in rows),
            "survived": sum(row["push_survived"] is True for row in rows),
            "median_pitch_rms_deg": float(np.median(pitch)), "mean_pitch_rms_deg": float(np.mean(pitch)),
            "p90_pitch_rms_deg": float(np.percentile(pitch, 90)),
            "median_tracking_rmse_m_s": float(np.median(tracking)) if tracking else None,
            "tracking_n": len(tracking)}


def summary_for(rows):
    primary = [row for row in rows if is_primary(row)]
    counts = {task: scores([row for row in primary if row["params"]["task"] == task]) for task in TASKS}
    ladder = [scores([row for row in rows if row["params"]["task"] == "push" and row["params"]["push_n"] == force])
              for force in PUSH_LEVELS_N if any(row["params"]["push_n"] == force for row in rows)]
    forces = PUSH_LEVELS_N[:len(ladder)]
    return {
        "primary": scores(primary), "tasks": counts,
        "push_ladder": {str(force): row for force, row in zip(forces, ladder)},
        "largest_push_any_n": max((force for force, row in zip(forces, ladder) if row["survived"]), default=None),
        "largest_push_75pct_n": max((force for force, row in zip(forces, ladder) if row["survived"] / row["n"] >= .75), default=None),
    }


def plot(summaries):
    fig, axes = plt.subplots(2, 2, figsize=(12, 7.4), layout="constrained")
    fig.suptitle("WBR robustness under cumulative uncertainty", x=.05, ha="left", weight="bold", size=18)
    task_labels = ("Balance hold", "Matrix push (+/-30 N)", "Velocity step")
    for index, task in enumerate(TASKS):
        vals = [row["tasks"][task] for row in summaries]
        axes[0, 0].plot([100 * val["pass"] / val["n"] for val in vals], ".-", lw=2, ms=9,
                        color=COLORS[index], label=task_labels[index])
        axes[0, 1].plot([val["median_pitch_rms_deg"] for val in vals], ".-", lw=2, ms=9,
                        color=COLORS[index], label=task_labels[index])
    for index, force in enumerate(PUSH_LEVELS_N):
        vals = [row["push_ladder"][str(force)] for row in summaries]
        axes[1, 0].plot([100 * val["survived"] / val["n"] for val in vals], ".-", lw=2, ms=9,
                        color=COLORS[index], label=f"{force} N")
    axes[1, 0].axhline(75, color="#8c9399", ls=":", lw=1)
    axes[1, 1].plot([row["tasks"]["step"]["median_tracking_rmse_m_s"] for row in summaries],
                    ".-", lw=2, ms=9, color=COLORS[2])
    for axis, (title, units) in zip(axes.flat, (
        ("Primary-task success", "Pass rate (%)"), ("Pitch deviation", "Median episode RMS (deg)"),
        ("Sagittal push ladder", "Survival rate (%)"), ("Step tracking", "Median speed RMSE (m/s)"),
    )):
        axis.set_title(title, loc="left", weight="bold")
        axis.set_ylabel(units)
        axis.set_xticks(range(len(STAGES)), LABELS, fontsize=8)
        axis.grid(axis="y", alpha=.22)
        axis.spines[["top", "right"]].set_visible(False)
    for axis in axes[:, 0]:
        axis.set_ylim(-4, 105)
        axis.legend(loc="best", frameon=False, fontsize=8)
    fig.savefig(HERE / "robustness_vs_stage.png", dpi=150)
    plt.close(fig)


def choose_pair(rows, summaries):
    worst_index = min(range(1, len(STAGES)), key=lambda index: (
        summaries[index]["primary"]["pass"],
        sum(row["pass"] for row in summaries[index]["push_ladder"].values()),
        -summaries[index]["primary"]["mean_pitch_rms_deg"], index))
    stage = STAGES[worst_index]
    initial = {(row["params"]["seed"], row["params"]["task"], row["params"]["push_n"]): row
               for row in rows if row["stage"] == STAGES[0]}
    pairs = [(initial[(row["params"]["seed"], row["params"]["task"], row["params"]["push_n"])], row)
             for row in rows if row["stage"] == stage]
    primary = [pair for pair in pairs if is_primary(pair[0])]
    target = max(TASKS, key=lambda task: summaries[0]["tasks"][task]["pass"] - summaries[worst_index]["tasks"][task]["pass"])
    divergent = [pair for pair in primary if pair[0]["params"]["task"] == target and pair[0]["success"] and not pair[1]["success"]]
    if divergent:
        ordered = sorted(divergent, key=lambda pair: (pair[1]["pitch_rms_deg"], pair[1]["params"]["seed"]))
        return stage, ordered[len(ordered) // 2]
    return stage, max(pairs, key=lambda pair: (pair[0]["success"] and not pair[1]["success"],
                                               pair[1]["pitch_rms_deg"] - pair[0]["pitch_rms_deg"]))


def replay(row):
    env = AblationEnv()
    rig = env.rig
    poses = []
    names = [(f"left_{branch}_upper", f"left_{branch}_lower", "left_wheel") for branch in ("front", "rear")]
    chains = [[rig.m.body(name).id for name in chain] for chain in names]
    geom = rig.m.geom("chassis_collision").id
    half_x, _, half_z = rig.m.geom_size[geom]
    corners = np.array([[-half_x, 0, -half_z], [half_x, 0, -half_z], [half_x, 0, half_z], [-half_x, 0, half_z]])

    def observe(sim):
        if sim.tick % 40 and not sim.done:
            return
        data = sim.rig.d
        body = corners @ data.geom_xmat[geom].reshape(3, 3).T + data.geom_xpos[geom]
        wheel = rig.wheel["L"]
        poses.append({"time": sim.tick * fil.DT, "chassis": body[:, [0, 2]],
                      "wheel": data.xpos[wheel, [0, 2]].copy(), "tread": data.xmat[wheel].reshape(3, 3)[[0, 2], 0].copy(),
                      "legs": data.xpos[chains][:, :, [0, 2]].copy()})

    trace, _, _ = run_episode(env, Params(**row["params"]), observer=observe)
    return trace, poses


def video(stage, pair):
    fig, axes = plt.subplots(2, 2, figsize=(10.8, 6.4), height_ratios=(1.4, 1), layout="constrained")
    params = pair[0]["params"]
    title = {"hold": "Balance hold", "push": f"Sagittal push ({params['direction'] * params['push_n']:+g} N)",
             "step": f"Velocity step ({params['direction'] * .20:+.2f} m/s)"}[params["task"]]
    fig.suptitle(f"Nominal vs worst stage | {title}", x=.05, ha="left", weight="bold", size=16)
    records = [replay(row) for row in pair]
    end = max(poses[-1]["time"] for _, poses in records)
    wheel_positions = [pose["wheel"][0] for _, poses in records for pose in poses]
    bounds = (min(wheel_positions) - .25, max(wheel_positions) + .25)
    setup = []
    for index, ((trace, poses), row) in enumerate(zip(records, pair)):
        model_ax, signal_ax = axes[:, index]
        color = COLORS[index]
        model_ax.set(xlim=bounds, ylim=(-.07, .36), xlabel="World x (m)", ylabel="Height (m)")
        model_ax.set_aspect("equal", adjustable="box")
        model_ax.set_title("Nominal" if index == 0 else LABELS[STAGES.index(stage)].replace("\n", " "), loc="left", weight="bold")
        model_ax.axhspan(-.07, 0, color="#e6ecef")
        model_ax.axhline(0, color="#5a6469", lw=1)
        model_ax.grid(axis="x", alpha=.18)
        wheel = Circle((0, 0), fil.WHEEL_RADIUS, fc="#303c43", ec="#172025", zorder=3)
        body = Polygon(np.zeros((4, 2)), fc=color, ec="#172025", lw=.9, zorder=4)
        model_ax.add_patch(wheel)
        model_ax.add_patch(body)
        legs = [model_ax.plot([], [], "o-", color="#4d6571", lw=3, ms=3, zorder=2)[0] for _ in range(2)]
        tread, = model_ax.plot([], [], color="#f8f9fb", lw=2.2, zorder=5)
        text = model_ax.text(.02, .90, "", transform=model_ax.transAxes, fontsize=9, color=color, weight="bold")
        signal_col = 3 if params["task"] == "step" else 1
        ydata = np.concatenate([record[0][:, signal_col] for record in records])
        span = max(np.ptp(ydata), .12 if signal_col == 3 else 1)
        lo, hi = min(ydata.min(), 0), max(ydata.max(), .2 if signal_col == 3 else 0)
        signal_ax.set(xlim=(0, end), ylim=(lo - .12 * span, hi + .12 * span), xlabel="Simulation time (s)",
                      ylabel="Speed (m/s)" if signal_col == 3 else "Pitch (deg)")
        signal_ax.grid(alpha=.2)
        signal_ax.plot(trace[:, 0], trace[:, signal_col], color=color, lw=1.8, label="Truth")
        if signal_col == 3:
            signal_ax.plot(trace[:, 0], trace[:, 4], color="#303c43", ls="--", lw=1, label="Target")
            signal_ax.legend(loc="upper right", frameon=False, fontsize=8)
        elif params["task"] == "push":
            signal_ax.axvspan(PUSH_START_S, PUSH_START_S + PUSH_DURATION_S, color="#ecbc48", alpha=.35)
        cursor = signal_ax.axvline(0, color="#303c43", alpha=.55)
        setup.append((poses, wheel, body, legs, tread, text, cursor, row))

    writer = FFMpegWriter(fps=25, codec="libx264", extra_args=["-pix_fmt", "yuv420p", "-movflags", "+faststart", "-threads", "2"])
    with writer.saving(fig, HERE / "nominal_vs_worst.mp4", dpi=110):
        for time in np.arange(0.0, end + 1.0, 0.04):
            for poses, wheel, body, legs, tread, text, cursor, row in setup:
                pose = poses[min(round(time / .04), len(poses) - 1)]
                wheel.center = pose["wheel"]
                body.set_xy(pose["chassis"])
                for line, points in zip(legs, pose["legs"]):
                    line.set_data(*points.T)
                point = pose["wheel"] + .85 * fil.WHEEL_RADIUS * pose["tread"]
                tread.set_data(*np.vstack([pose["wheel"], point]).T)
                cursor.set_xdata([pose["time"], pose["time"]])
                status = "Running" if time < poses[-1]["time"] else ("Pass" if row["success"] else "Fail")
                text.set_text(f"{pose['time']:.2f} s  |  {status}")
            writer.grab_frame()
    plt.close(fig)


def main():
    rows = read_rows()
    sweep = [row for row in rows if row["panel"] == "sweep"]
    stages = [summary_for([row for row in sweep if row["stage"] == stage]) for stage in STAGES]
    worst, pair = choose_pair(sweep, stages)
    evaluation = {panel: summary_for([row for row in rows if row["panel"] == panel])
                  for panel in ("nominal_set", "mismatch_set")}
    dump(OUT / "summary.json", {"stages": dict(zip(STAGES, stages)), "evaluation": evaluation,
                                "demo_worst_stage": worst, "demo_pair": list(pair)})
    plot(stages)
    video(worst, pair)
    print(f"Wrote plot and MP4; worst={worst}, matched seed={pair[0]['params']['seed']}, task={pair[0]['params']['task']}")


if __name__ == "__main__":
    main()

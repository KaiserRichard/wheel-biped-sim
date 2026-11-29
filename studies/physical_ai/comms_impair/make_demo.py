import csv
from pathlib import Path
import subprocess

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from campaign import POSE_PERIOD_MS, load_fil, make_rig
from metrics import records, series
from study import PROFILES, SEEDS


ROOT = Path("results")
OUTPUT = Path("demo")
CLIP_MS = 12000
COLORS = {"ideal": "#677e8c", "iid1": "#55a3b7", "iid5": "#166785",
          "burst1": "#d88a48", "burst5": "#ae4428", "jitter5": "#3d995f",
          "jitter10": "#557b3c", "jitter20": "#465129"}


def csv_rows(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def episode_dir(cell, seed):
    return ROOT / cell / str(seed)


def choose_clip():
    episodes = [row for row in csv_rows(ROOT / "per_episode.csv") if row["cell"] == "burst5__best_effort"]
    chosen = max(episodes, key=lambda row: float(row["cmd_max_ms"]))
    seed = int(chosen["seed"])
    rows = list(records(episode_dir(chosen["cell"], seed) / "trace.csv.gz"))
    peak = int(rows[int(np.nanargmax(series(rows, "cmd_age_ms")))]["time_ms"])
    start = max(0, min(32000 - CLIP_MS, peak - CLIP_MS // 2)) // POSE_PERIOD_MS * POSE_PERIOD_MS
    return seed, start, rows


def plot_raster(seed, start):
    fig, axes = plt.subplots(2, 1, figsize=(10.5, 4.2), sharex=True, layout="constrained")
    for axis, name in zip(axes, ("iid5", "burst5")):
        for offset, stream in enumerate(("pilot", "telem_fast", "telem_health")):
            times = [int(row["timestamp_tx"]) / 1000 for row in records(episode_dir(f"{name}__best_effort", seed) / "messages.csv.gz")
                     if row["stream"] == stream and row["dropped"] == "1" and start <= int(row["timestamp_tx"]) < start + CLIP_MS]
            axis.eventplot(times, lineoffsets=offset, linelengths=.72, linewidths=.85, colors=COLORS[name])
        axis.set_yticks([0, 1, 2], ["Pilot", "USB fast", "USB health"])
        axis.set_title("IID loss" if name == "iid5" else "Gilbert–Elliott burst loss", loc="left", fontweight="bold")
        axis.set_ylim(-.6, 2.6)
        axis.grid(axis="x", alpha=.2)
    axes[-1].set(xlabel="Time (s)", xlim=(start / 1000, (start + CLIP_MS) / 1000))
    fig.suptitle(f"First-attempt drops · 5% target · seed {seed} [COMPUTED]")
    fig.savefig(OUTPUT / "loss_raster.png", dpi=150)
    plt.close(fig)


def plot_cdf():
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.9), layout="constrained", sharey=True)
    for axis, mode in zip(axes, ("best_effort", "reliable")):
        for name in PROFILES:
            bins = np.zeros(32001, dtype=int)
            for seed in SEEDS:
                vals = [int(row["cmd_age_ms"]) for row in records(episode_dir(f"{name}__{mode}", seed) / "trace.csv.gz") if row["cmd_age_ms"]]
                bins += np.bincount(vals, minlength=len(bins))
            age = np.flatnonzero(bins)
            axis.step(age + 1, np.cumsum(bins)[age] / bins.sum(), where="post", color=COLORS[name], label=name)
        axis.set(xscale="log", xlabel="Command age + 1 (ms)", title=mode.replace("_", " ").title(), ylim=(.5, 1.006))
        axis.grid(alpha=.23)
    axes[0].set_ylabel("Fraction of available command samples (CDF)")
    axes[1].legend(loc="lower right", ncol=2, fontsize=8)
    fig.suptitle("Pilot command freshness · pooled samples, upper half of CDF [COMPUTED]")
    fig.savefig(OUTPUT / "age_cdf.png", dpi=150)
    plt.close(fig)


def plot_metrics():
    rows = {row["cell"]: row for row in csv_rows(ROOT / "summary.csv")}
    fig, axes = plt.subplots(2, 2, figsize=(12, 6.5), sharex=True, layout="constrained")
    labels = (*PROFILES, "USB only", "Outage")
    keys = (*PROFILES, "telemetry_only_burst5", "scripted_outage")
    for axis, (field, ylabel) in zip(axes.flat, (("cmd_p99_ms", "Command age p99 (ms)"),
                                                ("false_trigger_rate_pct", "False stop episodes (%)"),
                                                ("speed_tracking_rmse_m_s", "Speed tracking RMSE (m/s)"),
                                                ("pitch_rms_deg", "True pitch RMS (deg)"))):
        for offset, mode, color in ((-.19, "best_effort", "#166785"), (.19, "reliable", "#db8537")):
            available = [(index + offset, float(rows[f"{name}__{mode}"][field]))
                         for index, name in enumerate(keys) if f"{name}__{mode}" in rows]
            x, y = zip(*available)
            axis.bar(x, y, width=.34, label=mode.replace("_", " "), color=color, zorder=3)
        axis.set_ylabel(ylabel)
        axis.grid(axis="y", alpha=.24, zorder=0)
        axis.set_xticks(range(len(keys)), labels, rotation=24)
    axes[0, 0].legend(frameon=False)
    fig.suptitle("Freshness, failsafe and balance by condition [COMPUTED]")
    fig.savefig(OUTPUT / "metrics_by_condition.png", dpi=150)
    plt.close(fig)


def show_linkage(scene, data):
    for side in ("left", "right"):
        for arm in ("front", "rear"):
            prefix = f"{side}_{arm}"
            hip = data.body(f"{prefix}_upper").xpos
            knee = data.body(f"{prefix}_lower").xpos
            axle = data.site(f"{prefix}_closure").xpos
            for start, end, radius, color in ((hip, knee, .012, [.89, .38, .14, 1]),
                                               (knee, axle, .010, [.15, .60, .73, 1])):
                geometry = scene.geoms[scene.ngeom]
                mujoco.mjv_initGeom(geometry, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3),
                                    np.zeros(3), np.eye(3).ravel(), np.array(color, dtype=np.float32))
                mujoco.mjv_connector(geometry, mujoco.mjtGeom.mjGEOM_CAPSULE, radius, start, end)
                scene.ngeom += 1


def render(seed, start, rows):
    path = episode_dir("burst5__best_effort", seed)
    with np.load(path / "poses.npz") as saved:
        poses = saved["qpos"]
    packets = {int(row["timestamp_tx"]): row["channel_state"] for row in records(path / "messages.csv.gz") if row["stream"] == "pilot"}
    rig = make_rig(load_fil())
    model, data = rig.m, rig.d
    for name, rgba in (("chassis_collision", (.25, .38, .47, 1)),
                       ("left_wheel_collision", (.09, .10, .12, 1)),
                       ("right_wheel_collision", (.09, .10, .12, 1))):
        model.geom_rgba[model.geom(name).id] = rgba
    width, height, view_height = 768, 480, 328
    font_path = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
    title, label, small = (ImageFont.truetype(font_path, size) for size in (23, 16, 13))
    fps = 1000 // POSE_PERIOD_MS
    encoder = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
               "-s", f"{width}x{height}", "-r", str(fps), "-i", "-", "-c:v", "libx264",
               "-preset", "fast", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
               str(OUTPUT / "burst_run.mp4")]
    dark, blue, green, red, white = "#172129", "#b8cbd4", "#6fc495", "#ff8b67", "#eff6f8"
    with subprocess.Popen(encoder, stdin=subprocess.PIPE) as process, mujoco.Renderer(model, height=view_height, width=width) as renderer:
        options = mujoco.MjvOption()
        options.geomgroup[3] = 1
        camera = mujoco.MjvCamera()
        camera.distance, camera.azimuth, camera.elevation = .68, 135, -18
        for time_ms in range(start, start + CLIP_MS, POSE_PERIOD_MS):
            data.qpos[:] = poses[time_ms // POSE_PERIOD_MS]
            mujoco.mj_forward(model, data)
            camera.lookat[:] = data.xpos[1, 0], data.xpos[1, 1], .14
            renderer.update_scene(data, camera=camera, scene_option=options)
            show_linkage(renderer.scene, data)
            frame = Image.new("RGB", (width, height), dark)
            frame.paste(Image.fromarray(renderer.render()), (0, 46))
            draw = ImageDraw.Draw(frame)
            state = packets[time_ms]
            sample = rows[time_ms // 2]
            draw.text((18, 10), "WBR  /  Burst-loss replay", font=title, fill=white)
            draw.text((width - 18, 15), f"{time_ms / 1000:05.2f} s  |  SEED {seed} [COMPUTED]", font=small, fill=blue, anchor="ra")
            draw.text((18, 385), f"PILOT CHANNEL: {'BAD / DROP' if state == 'B' else 'GOOD / DELIVER'}", font=label, fill=red if state == "B" else green)
            draw.text((width - 18, 387), f"AGE {sample['cmd_age_ms'] or 'N/A'} ms   |   PITCH {float(sample['pitch_deg']):+.2f} deg", font=label, fill=white, anchor="ra")
            for position in range(18, width - 18, 2):
                slot = (time_ms - (width - 18 - position) * 4) // 4 * 4
                value = packets.get(slot)
                draw.line((position, 412, position, 430), fill=dark if value is None else red if value == "B" else "#36564d", width=2)
            status = {3: "BALANCING", 4: "CONTROLLED STOP", 5: "REST"}.get(int(sample["safety_state"]), sample["safety_state"])
            draw.text((18, 445), f"RECENT PILOT SLOTS  |  LOCAL STATE: {status}", font=small, fill=blue)
            draw.text((width - 18, 445), "BEST EFFORT  /  SIMULATION ONLY", font=small, fill=blue, anchor="ra")
            process.stdin.write(frame.tobytes())
        process.stdin.close()
        if process.wait() != 0:
            raise RuntimeError("ffmpeg failed")


if __name__ == "__main__":
    OUTPUT.mkdir(exist_ok=True)
    seed, start, rows = choose_clip()
    plot_raster(seed, start)
    plot_metrics()
    render(seed, start, rows)
    plot_cdf()
    print(f"Demo complete: four artifacts; burst seed {seed}, clip starts at {start / 1000:g} s")

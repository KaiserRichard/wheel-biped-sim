"""Run the complete simulation-only telecom study and emit evidence media."""

from __future__ import annotations

import csv
import json
import os
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.animation as animation
import matplotlib.pyplot as plt
import numpy as np

from .aoi import aoi_ge_analytic, aoi_iid_analytic, aoi_trace, simulate_aoi
from .balance import boundary_grid, delay_margin, phase_margin_loss_rad, replay
from .protocol import (
    Message, classic_frame_bits, fd_airtime_seconds, fd_frame_parts,
    response_time_analysis,
)
from .radio import link_margin, stop_delay_probability_ge, stop_delay_probability_iid


ROOT = Path(__file__).resolve().parent
MEDIA = ROOT / "media"
RESULTS = ROOT / "results.json"
OPENARM_ROOT = Path(os.environ.get("OPENARM_ROOT", Path.home() / "openarm-handbook-clean"))


def _save(fig: plt.Figure, stem: str) -> None:
    fig.savefig(MEDIA / f"{stem}.png", dpi=150, bbox_inches="tight")
    fig.savefig(MEDIA / f"{stem}.svg", bbox_inches="tight")
    plt.close(fig)


def can_study() -> dict:
    classic = {}
    fd = {}
    for mode in ("floor", "typical", "worst"):
        bits = classic_frame_bits(mode=mode, identifier=1)
        classic[mode] = {"bits": bits, "time_us": bits}
        nominal, data, total = fd_frame_parts(mode=mode, identifier=1)
        fd[mode] = {
            "nominal_bits": nominal,
            "data_bits": data,
            "total_bits": total,
            "airtime_us": 1e6 * fd_airtime_seconds(nominal, data),
        }
    schedules = {
        "wbr_left": (range(1, 4), range(17, 20), 0.002, 0),
        "wbr_right": (range(4, 7), range(20, 23), 0.002, 0),
        "openarm_7_joint": (range(1, 8), range(17, 24), 0.001, 0),
        "openarm_reference_8_motor_split": (range(1, 9), range(17, 25), 0.001, 0),
        "openarm_7_joint_with_polls": (range(1, 8), range(17, 24), 0.001, 7),
    }
    loads = {}
    rta = {}
    for schedule, (commands, replies, period, polls) in schedules.items():
        loads[schedule] = {}
        rta[schedule] = {}
        for mode in ("floor", "typical", "worst"):
            loads[schedule][mode] = {}
            rta[schedule][mode] = {}
            for protocol in ("classic_1mbit", "fd_1_5mbit"):
                messages = []
                for direction, ids in (("command", commands), ("reply", replies), ("poll", [0x7FF] * polls)):
                    for index, identifier in enumerate(ids):
                        if protocol == "classic_1mbit":
                            airtime = classic_frame_bits(mode=mode, identifier=identifier) / 1e6
                        else:
                            nominal, fast, _ = fd_frame_parts(mode=mode, identifier=identifier)
                            airtime = fd_airtime_seconds(nominal, fast)
                        name = f"{direction}_{identifier:#05x}"
                        if direction == "poll":
                            name += f"_{index + 1}"
                        messages.append(Message(name, identifier, period, airtime))
                loads[schedule][mode][protocol] = sum(item.frame_time_s for item in messages) / period
                rta[schedule][mode][protocol] = {
                    name: None if response is None else 1000.0 * response
                    for name, response in response_time_analysis(messages).items()
                }
    with (OPENARM_ROOT / "experiments/OA06/raw.csv").open(newline="") as handle:
        archive = {row["mode"]: row for row in csv.DictReader(handle)
                   if row["rate"] == "1M_5M_FD" and row["layout"] == "split"}
    cross_check = {}
    for mode, archived_mode in (("floor", "floor"), ("worst", "bound")):
        reference = archive[archived_mode]
        archived_us = 1e6 * fd_airtime_seconds(int(reference["frame_nominal_bits"]),
                                              int(reference["frame_data_bits"]))
        archive_count = int(reference["frames_per_cycle"])
        corrected_us = fd[mode]["airtime_us"]
        cross_check[mode] = {"oa06_us": archived_us, "oa06_split_occupancy": archive_count * archived_us / 1000,
                             "oa06_saved_us": 1e6 * float(reference["frame_airtime_s"]),
                             "oa06_saved_split_occupancy": float(reference["occupancy"]),
                             "corrected_us": corrected_us, "corrected_split_occupancy": archive_count * corrected_us / 1000}
    fig, ax = plt.subplots(figsize=(9, 4.5))
    labels = ["WBR left", "WBR right", "OpenArm\n7 joints", "OA06\narm + gripper", "OpenArm\n7 joints + polls"]
    keys = list(schedules)
    x = np.arange(len(labels))
    width = 0.18
    for offset, (protocol, name, color) in enumerate((
        ("classic_1mbit", "Classical", "#bb3e03"), ("fd_1_5mbit", "CAN-FD", "#006d77")
    )):
        for index, mode in enumerate(("typical", "worst")):
            values = [100.0 * loads[key][mode][protocol] for key in keys]
            ax.bar(x + (2 * offset + index - 1.5) * width, values, width,
                   color=color, alpha=0.55 if mode == "typical" else 1.0, label=f"{name} {mode}")
    ax.axhline(100.0, color="black", linewidth=1, linestyle="--")
    ax.set_ylabel("Occupancy (%)")
    ax.set_xticks(x, labels)
    ax.set_title("Wire occupancy: Classical 1 Mbit/s vs ISO CAN-FD 1/5 Mbit/s")
    ax.legend(fontsize=8)
    ax.grid(axis="y", alpha=0.25)
    _save(fig, "can_load")
    return {"frames": {"classic": classic, "fd": fd}, "loads": loads, "rta": rta, "cross_check": cross_check}


def aoi_study() -> dict:
    period = 0.002
    service_delay = 0.004
    jitter = 0.001
    phase = delay_margin()
    critical = phase["critical"]
    losses = [0.0, 0.01, 0.05, 0.10, 0.20]
    rows = []
    for link, link_period, delay in (("CAN-like", period, service_delay), ("radio-like", 0.004, 0.003)):
        for loss in losses:
            for model, formula in (("iid", aoi_iid_analytic), ("ge", aoi_ge_analytic)):
                mean, peak = formula(link_period, delay + jitter / 2.0, loss)
                observed = simulate_aoi(link_period, delay, loss, slots=1_000_000,
                                        model=model, jitter_s=jitter, seed=101 + int(loss * 1000))
                phase_loss = np.rad2deg(phase_margin_loss_rad(critical["omega_rad_s"], mean))
                rows.append({"link": link, "model": model, "loss": loss, "period_ms": 1000 * link_period,
                             "base_delay_ms": 1000 * delay, "analytic_mean_ms": 1000 * mean,
                             "analytic_mean_peak_ms": 1000 * peak, "mc_mean_ms": 1000 * observed.mean_s,
                             "mc_mean_peak_ms": 1000 * observed.mean_peak_s,
                             "mc_p99_peak_ms": 1000 * observed.p99_s, "mc_max_peak_ms": 1000 * observed.max_s,
                             "mean_age_phase_loss_deg": float(phase_loss),
                             "estimated_phase_left_deg": float(critical["phase_deg"] - phase_loss)})
    grid = boundary_grid([0.0, 0.01, 0.03, 0.05, 0.10, 0.20],
                         [0.0, 0.002, 0.004, 0.006, 0.007, 0.008, 0.010], tuple(range(11, 27)))
    selected = replay(duration_s=6.0, loss=0.05, delay_s=service_delay, jitter_s=jitter,
                      model="ge", seed=20261129, kick_deg_s=20.0)
    time_aoi = np.arange(0.0, 6.0, period / 10)
    trace_aoi = aoi_trace(time_aoi, period, selected.generation, selected.arrivals)
    fig, axes = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    axes[0].plot(time_aoi, 1000 * trace_aoi, color="#006d77", linewidth=1)
    axes[0].axhline(critical["delay_ms"], color="#bb3e03", linestyle="--", linewidth=1,
                    label="Constant-delay margin (not an age gate)")
    axes[0].set_ylabel("AoI (ms)")
    axes[0].set_title("Gilbert-Elliott age and delayed WBR balance response")
    axes[0].legend(fontsize=8)
    axes[0].grid(alpha=0.25)
    axes[1].plot(selected.time_s, np.rad2deg(selected.pitch_rad), color="#9b2226", linewidth=1)
    axes[1].axhline(12.0, color="black", linestyle="--", linewidth=1)
    axes[1].axhline(-12.0, color="black", linestyle="--", linewidth=1)
    axes[1].set_ylabel("Pitch (deg)")
    axes[1].set_xlabel("Time (s)")
    axes[1].grid(alpha=0.25)
    _save(fig, "aoi_balance")
    fig, axes = plt.subplots(1, 2, figsize=(10, 4), layout="constrained")
    for model, axis in zip(("iid", "ge"), axes):
        model_rows = [row for row in grid["rows"] if row["model"] == model]
        delays = sorted({row["delay_ms"] for row in model_rows})
        loss_values = sorted({row["loss"] for row in model_rows})
        grid_values = np.array([row["pass_count"] / row["trials"] for row in model_rows]).reshape(len(loss_values), len(delays))
        image = axis.imshow(grid_values, vmin=0, vmax=1, cmap="cividis", aspect="auto")
        axis.set_xticks(range(len(delays)), [f"{value:g}" for value in delays])
        axis.set_yticks(range(len(loss_values)), [f"{value:.0%}" for value in loss_values])
        axis.set(xlabel="Base delay (ms)", ylabel="Packet loss", title=model.upper())
        for index, row in enumerate(model_rows):
            axis.text(index % len(delays), index // len(delays), row["pass_count"], ha="center", va="center",
                      color="black" if grid_values.flat[index] > 0.5 else "white", fontsize=8)
    fig.colorbar(image, ax=list(axes), label="Fraction meeting pitch gate")
    fig.suptitle("Finite-horizon balance boundary under independent and burst loss")
    _save(fig, "balance_boundary")
    return {"jitter_ms": 1000 * jitter,
            "rows": rows, "boundary": grid, "phase": phase,
            "selected_balance": {"max_pitch_deg": np.rad2deg(selected.max_abs_pitch_rad),
                                  "stable": selected.stable}}


def radio_study() -> dict:
    link_rows = [link_margin(distance) for distance in (1.0, 10.0, 25.0, 100.0, 200.0)]
    losses = [0.01, 0.05, 0.10, 0.20]
    stop_rows = [{
        "loss": loss,
        "iid_probability": stop_delay_probability_iid(loss),
        "ge_probability": stop_delay_probability_ge(loss),
        "iid_500hz_probability": stop_delay_probability_iid(loss, packet_rate_hz=500),
        "ge_500hz_probability": stop_delay_probability_ge(loss, packet_rate_hz=500, mean_bad_slots=20),
    } for loss in losses]
    fig, axes = plt.subplots(1, 2, figsize=(9, 4), layout="constrained")
    axes[0].plot([row.distance_m for row in link_rows], [row.margin_db for row in link_rows], marker="o")
    axes[0].axhline(0.0, color="black", linestyle="--", linewidth=1)
    axes[0].set_xscale("log")
    axes[0].set_xlabel("Distance (m)")
    axes[0].set_ylabel("Margin (dB)")
    axes[0].set_title("Scenario RF link margin")
    axes[0].grid(alpha=0.25)
    axes[1].semilogy([100 * row["loss"] for row in stop_rows], [row["iid_probability"] for row in stop_rows], marker="o", label="iid")
    axes[1].semilogy([100 * row["loss"] for row in stop_rows], [row["ge_probability"] for row in stop_rows], marker="s", label="Gilbert-Elliott")
    axes[1].set_xlabel("Per-frame loss (%)")
    axes[1].set_ylabel("Probability of missing 150 ms deadline")
    axes[1].set_title("Repeated stop command at 250 Hz")
    axes[1].legend(fontsize=8)
    axes[1].grid(alpha=0.25, which="both")
    _save(fig, "radio_estop")
    return {"link_rows": [row.__dict__ for row in link_rows], "stop_rows": stop_rows,
            "packet_rate_hz": 250.0, "watchdog_ms": 150.0}


def make_video() -> None:
    duration = 20.0
    period = 0.002
    balance = replay(duration_s=duration, loss=0.05, delay_s=0.004, jitter_s=0.001,
                     model="ge", seed=20261129, kick_deg_s=20.0)
    time_aoi = np.arange(0.0, duration, period / 5)
    trace_aoi = aoi_trace(time_aoi, period, balance.generation, balance.arrivals)
    frame_count = 240
    frame_index = np.linspace(0, len(time_aoi) - 1, frame_count).astype(int)
    fig, axes = plt.subplots(1, 2, figsize=(10, 4))
    axes[0].set_xlim(0, duration)
    axes[0].set_ylim(0, 1.05 * np.nanmax(1000 * trace_aoi))
    axes[1].set_xlim(0, duration)
    axes[1].set_ylim(-13, 13)
    axes[0].set_title("AoI sawtooth, 5% GE loss")
    axes[0].set_xlabel("Time (s)")
    axes[0].set_ylabel("AoI (ms)")
    axes[1].set_title("Linearized balance pitch")
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Pitch (deg)")
    for axis in axes:
        axis.grid(alpha=0.25)
    line_aoi, = axes[0].plot([], [], color="#006d77")
    line_pitch, = axes[1].plot([], [], color="#9b2226")
    axes[1].axhline(12, color="black", linestyle="--", linewidth=1)
    axes[1].axhline(-12, color="black", linestyle="--", linewidth=1)
    time_balance = balance.time_s
    pitch = np.rad2deg(balance.pitch_rad)

    def update(index: int):
        end = frame_index[index]
        start_time = max(0.0, time_aoi[end] - 0.8)
        stop_time = max(0.8, time_aoi[end])
        start = np.searchsorted(time_aoi, start_time)
        for axis in axes:
            axis.set_xlim(start_time, stop_time)
        line_aoi.set_data(time_aoi[start:end + 1], 1000 * trace_aoi[start:end + 1])
        b_start = np.searchsorted(time_balance, start_time)
        b_end = np.searchsorted(time_balance, time_aoi[end])
        line_pitch.set_data(time_balance[b_start:b_end + 1], pitch[b_start:b_end + 1])
        return line_aoi, line_pitch

    writer = animation.FFMpegWriter(fps=12, metadata={"title": "Telecommunications link simulation"})
    fig.tight_layout()
    update(frame_count // 2)
    fig.savefig(MEDIA / "video_preview.png", dpi=100)
    with writer.saving(fig, str(MEDIA / "aoi_balance.mp4"), dpi=100):
        for index in range(frame_count):
            update(index)
            writer.grab_frame()
    plt.close(fig)


def main() -> None:
    MEDIA.mkdir(exist_ok=True)
    result = {"can": can_study(), "aoi": aoi_study(), "radio": radio_study()}
    make_video()
    RESULTS.write_text(json.dumps(result, indent=2))
    print("Telecom link study generated: 4 figure pairs, 20 s MP4, results.json")


if __name__ == "__main__":
    main()


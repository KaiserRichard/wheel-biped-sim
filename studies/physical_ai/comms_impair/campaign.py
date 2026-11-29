import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
import ctypes
import gzip
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import subprocess

import mujoco
import numpy as np

from channel import MAX_ATTEMPTS, SLOT_MS, TIMEOUT_MS, Receiver, gilbert_elliott, step, transmit
from study import (ATTEMPT_FIELDS, CELLS, CONTROL_PERIOD_MS, DURATION_MS, FALL_TILT_DEG, FAST_PERIOD_MS,
                   MESSAGE_FIELDS, SEEDS, STREAMS, TRACE_FIELDS, WATCHDOG_MS, reference,
                   send_times, source_outage)


WBR = Path(__file__).resolve().parents[3]
ASSEMBLY = WBR / "models/assembly.xml"
HARNESS = WBR / "firmware/tests/fil/run_fil.py"
LIBRARY = Path("build/firmware/libwbr_balance_ctrl.so").resolve()
POSE_PERIOD_MS = 40


def load_fil():
    spec = importlib.util.spec_from_file_location("upstream_fil", HARNESS)
    fil = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fil)
    return fil


def make_rig(fil):
    rig = fil.RobotRig(ASSEMBLY)
    rig.reset_standing(fil.LEG_REF_M)
    return rig


def network(cell, seed, duration):
    slots = (duration + MAX_ATTEMPTS * TIMEOUT_MS) // SLOT_MS + 1
    blocks = np.random.SeedSequence(seed).spawn(5)
    states = [gilbert_elliott(condition.loss, slots, np.random.default_rng(block))
              if condition.kind == "burst" else None
              for condition, block in zip((cell.pilot, cell.telemetry), blocks[:2])]
    messages, arrivals = {}, {}
    for index, stream in enumerate(STREAMS):
        leg = int(index != 0)
        condition = (cell.pilot, cell.telemetry)[leg]
        messages[stream] = transmit(stream, send_times(stream, duration, cell), condition,
                                    cell.reliable, np.random.default_rng(blocks[index + 2]),
                                    states[leg])
        buckets = {}
        for message in messages[stream]:
            arrival = message.timestamp_rx
            if arrival is not None:
                tick = ((arrival + CONTROL_PERIOD_MS - 1) // CONTROL_PERIOD_MS) * CONTROL_PERIOD_MS
                buckets.setdefault(tick, []).append(message)
        arrivals[stream] = buckets
    return messages, arrivals


def write_packets(path, messages):
    with (gzip.open(path / "messages.csv.gz", "wt", newline="", compresslevel=1) as message_file,
          gzip.open(path / "attempts.csv.gz", "wt", newline="", compresslevel=1) as attempt_file):
        message_writer, attempt_writer = csv.writer(message_file), csv.writer(attempt_file)
        message_writer.writerow(MESSAGE_FIELDS)
        attempt_writer.writerow(ATTEMPT_FIELDS)
        for stream_messages in messages.values():
            for message in stream_messages:
                message_writer.writerow(message.row())
                for index, attempt in enumerate(message.attempts):
                    arrival = attempt.timestamp_rx
                    delay = None if arrival is None else arrival - attempt.timestamp_tx
                    attempt_writer.writerow((message.stream, message.sequence_id, index,
                                             attempt.timestamp_tx, arrival, int(arrival is None),
                                             attempt.channel_state, delay))


def episode(task):
    cell, seed, duration, root = task
    path = root / cell.key / str(seed)
    path.mkdir(parents=True, exist_ok=True)
    messages, arrivals = network(cell, seed, duration)
    fil = load_fil()
    lib = fil.load_library(LIBRARY)
    rig = make_rig(fil)
    model, data = rig.m, rig.d
    state = ctypes.create_string_buffer(lib.balance_ctrl_state_size())
    lib.balance_ctrl_fil_init(state, rig.total_mass, fil.LEG_REF_M, fil.RADIO_LOSS_BRAKE_BALANCE)
    gyro = (ctypes.c_double * 3)()
    accel = (ctypes.c_double * 3)(*(data.xmat[1].reshape(3, 3).T @ [0, 0, fil.GRAVITY]))
    for time_ms in range(-120, 0):
        lib.balance_ctrl_fil_imu_1khz(state, time_ms, gyro, accel)
    angles, rates = rig.read_encoders()
    angle = (ctypes.c_double * 6)(*angles)
    rate = (ctypes.c_double * 6)(*rates)
    assert lib.balance_ctrl_fil_arm_and_handoff(state, 10000, -10, angle, rate) == fil.SAFETY_STATE_BALANCING
    torque, diag, drive = (ctypes.c_float * 6)(), (ctypes.c_float * 10)(), (ctypes.c_float * 4)()
    gyro_data = data.sensor("model_base_angular_velocity").data
    accel_data = data.sensor("model_base_specific_force").data
    receivers = {stream: Receiver() for stream in STREAMS}
    fast_payload = {}
    poses, trace = [], []
    save_poses = cell.name == "burst5" and not cell.reliable
    fall = False
    for time_ms in range(duration):
        mujoco.mj_forward(model, data)
        gyro[:], accel[:] = gyro_data, accel_data
        lib.balance_ctrl_fil_imu_1khz(state, time_ms, gyro, accel)
        pitch, roll, _, contact = rig.chassis_metrics()
        fall = fall or contact or max(abs(pitch), abs(roll)) > FALL_TILT_DEG
        if time_ms % CONTROL_PERIOD_MS == 0:
            pilot = receivers["pilot"] = step(receivers["pilot"], arrivals["pilot"].get(time_ms, ()))
            silence = time_ms - max(0, pilot.timestamp_rx)
            command = reference(pilot.timestamp_tx) if pilot.sequence_id >= 0 else 0.0
            angles, rates = rig.read_encoders()
            angle[:], rate[:] = angles, rates
            safety = lib.balance_ctrl_fil_step_500hz_ex(
                state, 20000 + 1000 * time_ms, time_ms, angle, rate, command, 0, 0, 0,
                0, silence > WATCHDOG_MS, 0, torque, diag, drive)
            data.ctrl[rig.axis] = rig.sign6 * torque[:]
            speed, _, _ = rig.motion_metrics()
            estimate = math.degrees(diag[0])
            if time_ms % FAST_PERIOD_MS == 0:
                fast_payload[time_ms] = estimate
            for stream in STREAMS[1:]:
                receivers[stream] = step(receivers[stream], arrivals[stream].get(time_ms, ()))
            fast, health = receivers["telem_fast"], receivers["telem_health"]
            trace.append((time_ms, int(source_outage(time_ms, cell)), pilot.sequence_id,
                          time_ms - pilot.timestamp_tx if pilot.sequence_id >= 0 else None,
                          silence, reference(time_ms), command, drive[0], speed, pitch, estimate,
                          safety, int(drive[3]), int(fall), fast.sequence_id,
                          time_ms - fast.timestamp_tx if fast.sequence_id >= 0 else None,
                          fast_payload.get(fast.timestamp_tx), health.sequence_id,
                          time_ms - health.timestamp_tx if health.sequence_id >= 0 else None))
            if save_poses and time_ms % POSE_PERIOD_MS == 0:
                poses.append(data.qpos.copy())
        mujoco.mj_step(model, data)
    mujoco.mj_forward(model, data)
    pitch, roll, _, contact = rig.chassis_metrics()
    trailing_fall = fall or contact or max(abs(pitch), abs(roll)) > FALL_TILT_DEG
    if trailing_fall and not trace[-1][13]:
        last = list(trace[-1])
        last[13] = 1
        trace[-1] = tuple(last)
    write_packets(path, messages)
    with gzip.open(path / "trace.csv.gz", "wt", newline="", compresslevel=1) as output:
        writer = csv.writer(output)
        writer.writerow(TRACE_FIELDS)
        writer.writerows(trace)
    if save_poses:
        np.savez_compressed(path / "poses.npz", qpos=np.asarray(poses))
    (path / "complete").touch()
    return cell.key, seed, int(trailing_fall)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, default=Path("results"))
    parser.add_argument("--jobs", type=int, default=6)
    parser.add_argument("--smoke", action="store_true")
    args = parser.parse_args()
    cells = tuple(cell for cell in CELLS if cell.name in {"ideal", "scripted_outage"}) if args.smoke else CELLS
    seeds = SEEDS[:1] if args.smoke else SEEDS
    duration = 12000 if args.smoke else DURATION_MS
    args.out.mkdir(parents=True, exist_ok=True)
    manifest = {"duration_ms": duration, "seeds": seeds, "cells": [cell.key for cell in cells],
                "wbr_commit": subprocess.check_output(["git", "-C", WBR, "rev-parse", "HEAD"], text=True).strip(),
                "assembly_sha256": digest(ASSEMBLY), "harness_sha256": digest(HARNESS),
                "library_sha256": digest(LIBRARY), "mujoco": mujoco.__version__}
    (args.out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    tasks = [(cell, seed, duration, args.out) for cell in cells for seed in seeds]
    falls = 0
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        for index, (cell, seed, fall) in enumerate(pool.map(episode, tasks), 1):
            falls += fall
            if args.smoke or index % len(seeds) == 0:
                print(f"{index}/{len(tasks)} episodes: {cell}, last seed {seed}, cumulative falls {falls}", flush=True)
    print(f"Campaign complete: {len(tasks)} episodes, {falls} falls", flush=True)


if __name__ == "__main__":
    main()

"""Create fixed panels, run the cumulative zero-residual sweep, and replay references."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
import hashlib
import json

import numpy as np

from dr_harness import HERE, LIBRARY, MODEL, PUSH_LEVELS_N, PUSH_START_S, TASKS, AblationEnv, Params, fil, prepare_model


STAGES = ("nominal", "mass_inertia", "joint_losses", "actuation", "delay", "imu", "wheel_floor")
N_DRAWS = 24
SWEEP_SEED = 260001
EVAL_SEED = 1010001
PRIMARY_PUSH_N = 30
TRACKING_LIMIT = 0.06
PITCH_TAIL_LIMIT = 5.0
HOLD_DRIFT_LIMIT = 0.10
PUSH_PEAK_DELTA_LIMIT = 2.0
MASS_CHECKS = (None, 6.2, 7.5, 8.5)
OUT = HERE / "evidence"
_env = None


def dump(path, payload):
    path.write_text(json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n")


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def settings(seed_base, index):
    seed = seed_base + index
    block_rng = np.random.default_rng(seed_base + 1000 + index // len(MASS_CHECKS))
    mass = MASS_CHECKS[int(block_rng.permutation(len(MASS_CHECKS))[index % len(MASS_CHECKS)])]
    rng = np.random.default_rng(seed)
    initial = {"seed": seed, "pitch0_deg": rng.uniform(-0.35, 0.35),
               "direction": int(rng.choice((-1, 1)))}
    families = (
        {"mass_kg": mass, "chassis_inertia_scale": rng.uniform(0.90, 1.10)},
        {"wheel_damping": rng.uniform(0.001, 0.050), "leg_damping_scale": rng.uniform(0.5, 2.0),
         "leg_coulomb_nm": rng.uniform(0.0, 0.06), "wheel_coulomb_nm": rng.uniform(0.0, 0.03)},
        {"hip_strength": rng.uniform(0.65, 1.0), "wheel_strength": rng.uniform(0.65, 1.0),
         "hip_sat_scale": rng.uniform(0.55, 1.0), "wheel_sat_scale": rng.uniform(0.45, 1.0)},
        {"control_delay_ms": int(rng.integers(0, 10)), "obs_delay_ms": int(rng.integers(0, 4))},
        {"gyro_noise_rad_s": rng.uniform(0.000524, 0.005), "accel_noise_m_s2": rng.uniform(0.035, 0.05),
         "gyro_bias_rad_s": tuple(rng.normal(0.0, np.deg2rad(0.10), 3)),
         "accel_bias_m_s2": tuple(rng.normal(0.0, 0.020, 3))},
        {"floor_mu": rng.uniform(0.10, 0.80)},
    )
    return initial, families


def panel(seed_base, stage, ladder=False):
    for index in range(N_DRAWS):
        values, families = settings(seed_base, index)
        for family in families[:stage]:
            values.update(family)
        for task in TASKS:
            forces = PUSH_LEVELS_N if task == "push" and ladder else (PRIMARY_PUSH_N,)
            for force in forces:
                yield Params(task=task, push_n=force if task == "push" else 0.0, **values)


def freeze():
    for name, stage in (("nominal_set", 0), ("mismatch_set", len(STAGES) - 1)):
        path = HERE / f"{name}.json"
        contents = {"schema_version": 1, "split": "evaluation_only", "training_allowed": False,
                    "stage": STAGES[stage], "episodes": [asdict(p) for p in panel(EVAL_SEED, stage)]}
        text = json.dumps(contents, indent=2, sort_keys=True, allow_nan=False) + "\n"
        if path.exists() and path.read_text() != text:
            raise ValueError(f"Refusing to replace frozen set {path.name}")
        if not path.exists():
            path.write_text(text)
        print(f"Frozen {path.name}: {len(contents['episodes'])} episodes sha256={sha(path)}", flush=True)


def run_episode(env, params, observer=None):
    env.reset(params)
    trace = []
    if observer is not None:
        observer(env)
    while not env.done:
        _, failed, _, info = env.step((0.0, 0.0))
        trace.extend(info["samples"])
        if observer is not None:
            observer(env)
    return np.asarray(trace), failed, info


def metrics(params, trace, failed, info):
    time, pitch, _, speed, target, drift = trace.T
    tail = time >= (4.0 if params.task == "push" else 5.0)
    track = time >= 3.0
    balanced = not failed and info["firmware_state"] == fil.SAFETY_STATE_BALANCING
    tail_ok = tail.any() and np.max(np.abs(pitch[tail])) <= PITCH_TAIL_LIMIT
    tracking = float(np.sqrt(np.mean((speed[track] - target[track]) ** 2))) if track.any() else None
    push_delta = None
    if params.task == "hold":
        success = balanced and tail_ok and float(np.max(abs(drift))) <= HOLD_DRIFT_LIMIT
    elif params.task == "push":
        matrix_time, matrix_pitch = trace[::2, :2].T
        pre = matrix_pitch[(matrix_time >= PUSH_START_S - 1.0) & (matrix_time < PUSH_START_S)]
        post = matrix_pitch[matrix_time >= PUSH_START_S]
        if pre.size and post.size:
            push_delta = float(np.max(np.abs(post - pre.mean())))
        success = balanced and push_delta is not None and push_delta <= PUSH_PEAK_DELTA_LIMIT
    else:
        success = balanced and tail_ok and tracking is not None and tracking <= TRACKING_LIMIT
    return {"success": bool(success), "fell_or_disarmed": bool(failed), "pitch_rms_deg": float(np.sqrt(np.mean(pitch ** 2))),
            "pitch_peak_deg": float(np.max(abs(pitch))), "tracking_rmse_m_s": tracking,
            "push_delta_peak_deg": push_delta, "push_survived": bool(balanced) if params.task == "push" else None,
            "peak_drift_m": float(np.max(abs(drift))), "end_time_s": info["time_s"],
            "final_firmware_state": info["firmware_state"]}


def simulate(job):
    global _env
    panel_name, stage, params = job
    if _env is None:
        _env = AblationEnv()
    return {"panel": panel_name, "stage": stage, "params": asdict(params),
            **metrics(params, *run_episode(_env, params))}


def sweep(parallel_jobs):
    freeze()
    jobs = [("sweep", stage, params) for index, stage in enumerate(STAGES)
            for params in panel(SWEEP_SEED, index, ladder=True)]
    for name in ("nominal_set", "mismatch_set"):
        package = json.loads((HERE / f"{name}.json").read_text())
        jobs.extend((name, package["stage"], Params(**params)) for params in package["episodes"])
    path = OUT / "episodes.jsonl"
    with ProcessPoolExecutor(max_workers=parallel_jobs) as pool, path.open("w") as output:
        for index, row in enumerate(pool.map(simulate, jobs, chunksize=5), 1):
            output.write(json.dumps(row, sort_keys=True, allow_nan=False) + "\n")
            if index % (N_DRAWS * 5) == 0 or index == len(jobs):
                output.flush()
                print(f"Episodes complete: {index}/{len(jobs)} ({row['panel']}, {row['stage']})", flush=True)


def replay():
    fil.MODEL_XML = MODEL
    fil.LIB_PATH = LIBRARY
    if fil.main():
        raise RuntimeError("upstream FIL suite returned failure")
    env = AblationEnv()
    rows = []
    for case, direction in (("push+", 1), ("push-", -1)):
        params = Params(seed=31, task="push", direction=direction,
                        gyro_noise_rad_s=0.005, accel_noise_m_s2=0.05)
        trace, failed, info = run_episode(env, params)
        times, pitch = trace[::2, :2].T
        base = float(pitch[(times >= 1.0) & (times < 2.0)].mean())
        rows.append({"case": case, "peak_deg": float(max(abs(pitch[times >= 2.0] - base))),
                     "max_abs_deg": float(max(abs(pitch))), "fell": failed, "duration_s": info["time_s"]})
    dump(OUT / "push_replay.json", rows)
    print(f"Archived nominal push rows replayed: {len(rows)}", flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("run", choices=("prepare", "replay", "sweep", "freeze"))
    parser.add_argument("--jobs", type=int, default=8)
    args = parser.parse_args()
    OUT.mkdir(exist_ok=True)
    if args.run == "prepare":
        prepare_model()
    elif args.run == "replay":
        replay()
    elif args.run == "sweep":
        sweep(args.jobs)
    else:
        freeze()


if __name__ == "__main__":
    main()

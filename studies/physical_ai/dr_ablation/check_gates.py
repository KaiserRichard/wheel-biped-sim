"""Verify exact references, paired sweep coverage and independently seeded frozen sets."""

from collections import Counter
from dataclasses import asdict
import hashlib
import json

from dr_harness import HERE, PUSH_LEVELS_N, TASKS
from run_ablation import (EVAL_SEED, N_DRAWS, OUT, PRIMARY_PUSH_N, STAGES, SWEEP_SEED, panel, sha)


SET_HASHES = {
    "nominal_set": "243845394b2a03ef1fb71103d846c0f566361f722be0f7fdd0e7668d4a22195a",
    "mismatch_set": "38974d931d2a1a5d14be29d2a2f79b77b334e8f11b269216a1b4c63ce5705c8a",
}
PUSH_TOL_DEG = 1e-6
FIL_REFERENCE_SHA256 = "467f02dbe6512b481b15d9ea4f4f49d7bafc8307ac38bc18e354824b81a5579f"
PUSH_REFERENCE_DEG = {
    "push+": (0.5816659973343627, 0.5616429195546347),
    "push-": (0.6183621862197565, 0.6383852639994845),
}


def read_rows():
    return [json.loads(line) for line in (OUT / "episodes.jsonl").read_text().splitlines()]


def require(condition, message):
    if not condition:
        raise SystemExit(f"FAIL: {message}")


def log_cases(path):
    return [line for line in path.read_text().splitlines() if line.startswith(("[FIL Case", "FIL PASSED"))]


def check_reference():
    replay = log_cases(OUT / "fil_replay.log")
    digest = hashlib.sha256(("\n".join(replay) + "\n").encode()).hexdigest()
    require(len(replay) == 7 and digest == FIL_REFERENCE_SHA256, "FIL suite differs at printed resolution")
    rows = json.loads((OUT / "push_replay.json").read_text())
    require({row["case"] for row in rows} == {"push+", "push-"} and len(rows) == 2,
            "missing nominal push references")
    max_err = max(abs(row[key] - goal) for row in rows
                  for key, goal in zip(("peak_deg", "max_abs_deg"), PUSH_REFERENCE_DEG[row["case"]]))
    require(max_err <= PUSH_TOL_DEG and not any(row["fell"] for row in rows),
            f"wrapper nominal push replay differs (max error {max_err:.9g} deg)")
    print(f"PASS nominal replay: 6/6 FIL cases at printed precision; 2/2 matrix pushes, max error {max_err:.9g} deg")


def signature(params):
    return json.dumps(params, sort_keys=True, allow_nan=False)


def is_primary(row):
    params = row["params"]
    return params["task"] != "push" or params["push_n"] == PRIMARY_PUSH_N


def check_sets(rows):
    eval_counts = {}
    for name, index in (("nominal_set", 0), ("mismatch_set", len(STAGES) - 1)):
        path = HERE / f"{name}.json"
        require(sha(path) == SET_HASHES[name], f"{name} SHA-256 differs")
        package = json.loads(path.read_text())
        require(package["training_allowed"] is False and package["split"] == "evaluation_only",
                f"{name} not marked evaluation-only")
        measured = [row for row in rows if row["panel"] == name]
        recorded = Counter(signature(params) for params in package["episodes"])
        expected = Counter(signature(asdict(params)) for params in panel(EVAL_SEED, index))
        require(recorded == expected == Counter(signature(row["params"]) for row in measured),
                f"{name} rows, seed recipe or scores differ")
        require(all(row["stage"] == STAGES[index] for row in measured), f"{name} stage differs")
        if name == "nominal_set":
            require(all(any(row["success"] and row["params"]["task"] == task for row in measured) for task in TASKS),
                    "at least one nominal task has no successful episodes")
        eval_counts[name] = sum(row["success"] for row in measured)
        print(f"PASS {name}: {eval_counts[name]}/{len(measured)} successes sha256={SET_HASHES[name]}")
    require(eval_counts == {"nominal_set": 72, "mismatch_set": 58},
            f"frozen outcomes differ from reference: {eval_counts}")
    print("PASS mismatch: lower primary-task success than nominal, with successful episodes remaining")


def check_sweep(rows):
    require({row["panel"] for row in rows} == {"sweep", *SET_HASHES}, "unexpected panel")
    require(all(row["stage"] in STAGES for row in rows), "unexpected stage")
    for index, stage in enumerate(STAGES):
        measured = [row for row in rows if row["panel"] == "sweep" and row["stage"] == stage]
        expected = Counter(signature(asdict(params)) for params in panel(SWEEP_SEED, index, ladder=True))
        require(expected == Counter(signature(row["params"]) for row in measured), f"paired coverage: {stage}")
        primary_tasks = Counter(row["params"]["task"] for row in measured if is_primary(row))
        require(primary_tasks == dict.fromkeys(TASKS, N_DRAWS) and min(primary_tasks.values()) >= 20,
                f"task coverage: {stage}")
        require({row["params"]["push_n"] for row in measured if row["params"]["task"] == "push"} == set(PUSH_LEVELS_N),
                f"push ladder: {stage}")
    print(f"PASS sweep: {len(STAGES)} ordered stages, {N_DRAWS} paired draws per task and push level")


def main():
    check_reference()
    rows = read_rows()
    check_sweep(rows)
    check_sets(rows)
    for artifact in ("robustness_vs_stage.png", "nominal_vs_worst.mp4"):
        require((HERE / artifact).is_file() and (HERE / artifact).stat().st_size > 1024, f"missing demo: {artifact}")
    print("PASS all ablation gates and demo presence")


if __name__ == "__main__":
    main()

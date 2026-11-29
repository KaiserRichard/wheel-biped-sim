import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np

from channel import MAX_ATTEMPTS, SLOT_MS, TIMEOUT_MS, gilbert_elliott
from metrics import aggregate, episode_metrics, records, result_tables
from study import (ATTEMPT_FIELDS, CELLS, CONTROL_PERIOD_MS, DURATION_MS, MESSAGE_FIELDS,
                   SEEDS, STREAMS, TRACE_FIELDS, WATCHDOG_MS, reference, send_times, source_outage)


ROOT = Path("results")
EXPECTED = Path("expected_metrics.md")
CALIBRATION_SLOTS = 2_000_000


def require(test, message):
    if not test:
        raise ValueError(message)


def arrival_fields(row):
    require(None not in row and None not in row.values(), "ragged packet row")
    sent = int(row["timestamp_tx"])
    received = int(row["timestamp_rx"]) if row["timestamp_rx"] else None
    require(row["dropped"] == str(int(received is None)), "drop flag disagrees with receive timestamp")
    require(row["delay_ms"] == ("" if received is None else str(received - sent)), "bad delay field")
    require(received is None or received >= sent, "receive before send")
    return sent, received


def audit_episode(path, cell):
    require((path / "complete").is_file(), f"incomplete {path}")
    messages = iter(records(path / "messages.csv.gz"))
    attempts = iter(records(path / "attempts.csv.gz"))
    delivery = {}
    first_signature = hashlib.sha256()
    markov_epochs = {}
    for stream in STREAMS:
        profile = cell.pilot if stream == "pilot" else cell.telemetry
        delivery[stream] = []
        for sequence, expected_tx in enumerate(send_times(stream, DURATION_MS, cell)):
            message = next(messages)
            require(tuple(message) == MESSAGE_FIELDS, "message schema")
            sent, received = arrival_fields(message)
            require((message["stream"], int(message["sequence_id"]), sent) == (stream, sequence, expected_tx), "message schedule")
            count = int(message["attempt_count"])
            limit = MAX_ATTEMPTS if cell.reliable else 1
            require(1 <= count <= limit and (received is not None or count == limit), "missing retry")
            for retry in range(count):
                attempt = next(attempts)
                require(tuple(attempt) == ATTEMPT_FIELDS, "attempt schema")
                at_tx, at_rx = arrival_fields(attempt)
                require((attempt["stream"], int(attempt["sequence_id"]), int(attempt["attempt"])) == (stream, sequence, retry), "attempt key")
                require(at_tx == sent + retry * TIMEOUT_MS, "retry timeout")
                require(at_rx == (received if retry == count - 1 else None), "retry termination")
                require(at_rx is None or at_rx - at_tx <= profile.jitter_ms, "jitter bounds")
                state = attempt["channel_state"]
                if profile.kind == "burst":
                    require(state == ("B" if at_rx is None else "G"), "burst emission")
                    epoch = (stream == "pilot", at_tx // SLOT_MS)
                    require(markov_epochs.setdefault(epoch, state) == state, "inconsistent shared Markov state")
                else:
                    require(state == profile.kind and (profile.kind == "iid" or at_rx is not None), "bad channel state")
                if retry == 0:
                    require(state == message["channel_state"], "wrong initial state")
                    first_signature.update(f"{stream},{sequence},{sent},{at_rx},{state}\n".encode())
            if received is not None:
                delivery[stream].append((received, sequence, sent))
        delivery[stream].sort()
    require(next(messages, None) is None and next(attempts, None) is None, "unexpected packets")

    trace = iter(records(path / "trace.csv.gz"))
    latest = {stream: (-1, -1, -1) for stream in STREAMS}
    cursors = dict.fromkeys(STREAMS, 0)
    estimates = {}
    local_signature = hashlib.sha256()
    last_fall = 0
    for time_ms in range(0, DURATION_MS, CONTROL_PERIOD_MS):
        sample = next(trace)
        require(tuple(sample) == TRACE_FIELDS and None not in sample.values(), "trace schema")
        require(int(sample["time_ms"]) == time_ms, "trace clock gap")
        require(int(sample["outage"]) == source_outage(time_ms, cell), "outage truth mismatch")
        require(float(sample["requested_m_s"]) == reference(time_ms), "unimpaired reference mismatch")
        estimates[time_ms] = sample["est_pitch_deg"]
        for stream, prefix in zip(STREAMS, ("cmd", "fast", "health")):
            queue = delivery[stream]
            cursor = cursors[stream]
            while cursor < len(queue) and queue[cursor][0] <= time_ms:
                if queue[cursor][1] > latest[stream][1]:
                    latest[stream] = queue[cursor]
                cursor += 1
            cursors[stream] = cursor
            received, sequence, sent = latest[stream]
            require(int(sample[f"{prefix}_seq"]) == sequence, "receiver rewind or skipped accepted packet")
            require(sample[f"{prefix}_age_ms"] == (str(time_ms - sent) if sequence >= 0 else ""), "age not reproduced")
            if stream == "pilot":
                require(int(sample["cmd_silence_ms"]) == time_ms - max(0, received), "watchdog clock mismatch")
                require(float(sample["received_m_s"]) == (reference(sent) if sequence >= 0 else 0), "wrong held command")
            if stream == "telem_fast":
                require(sample["remote_pitch_deg"] == (estimates[sent] if sequence >= 0 else ""), "wrong telemetry payload")
        require(np.isfinite([float(sample[field]) for field in ("local_ref_m_s", "pitch_deg", "est_pitch_deg", "speed_m_s")]).all(), "non-finite trace")
        fall = int(sample["fall"])
        require(last_fall <= fall <= 1, "fall latch not monotone")
        last_fall = fall
        local_signature.update(",".join(sample[field] for field in TRACE_FIELDS[:14]).encode())
    require(next(trace, None) is None, "unexpected trace rows")
    return first_signature.digest(), local_signature.digest()


def calibration():
    rates = []
    for target in (.01, .05):
        for seed in (91107, 91109):
            path = gilbert_elliott(target, CALIBRATION_SLOTS, np.random.default_rng(seed))
            fraction = float(path.mean())
            require(abs(fraction - target) <= .1 * target, "long-run Gilbert–Elliott loss outside ±10%")
            rates.append((target, seed, fraction))
    return rates


def write_csv(path, rows):
    with path.open("w", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def audit_demo():
    demo = Path("demo")
    for name in ("age_cdf.png", "metrics_by_condition.png"):
        require((demo / name).read_bytes().startswith(b"\x89PNG\r\n\x1a\n"), f"not a PNG: {name}")
    video = json.loads(subprocess.check_output([
        "ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=duration,nb_frames",
        "-of", "json", str(demo / "burst_run.mp4")], text=True))["streams"][0]
    require(10 <= float(video["duration"]) <= 20 and int(video["nb_frames"]) > 1, "video duration or frames")
    return float(video["duration"])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--summarize", action="store_true")
    args = parser.parse_args()
    manifest = json.loads((ROOT / "manifest.json").read_text())
    require(manifest["seeds"] == list(SEEDS) and manifest["duration_ms"] == DURATION_MS
            and manifest["cells"] == [cell.key for cell in CELLS], "wrong campaign manifest")
    per_episode, signatures = [], {}
    for cell in CELLS:
        for seed in SEEDS:
            path = ROOT / cell.key / str(seed)
            if not args.summarize:
                try:
                    signatures[cell.key, seed] = audit_episode(path, cell)
                except (ValueError, StopIteration) as error:
                    raise ValueError(f"{path}: {error or 'incomplete CSV'}") from error
            per_episode.append(episode_metrics(path))
        if not args.summarize:
            print(f"Reconstructed {cell.key}", flush=True)
    summary = aggregate(per_episode)
    tables = result_tables(per_episode, summary)
    if args.summarize:
        write_csv(ROOT / "per_episode.csv", per_episode)
        write_csv(ROOT / "summary.csv", summary)
        (ROOT / "metric_tables.md").write_text(tables + "\n")
        print(f"Summarized {len(per_episode)} episodes across {len(summary)} cells")
        return
    for name, rows in (("per_episode", per_episode), ("summary", summary)):
        with (ROOT / f"{name}.csv").open(newline="") as input_file:
            require(list(csv.DictReader(input_file)) == [{key: str(value) for key, value in row.items()} for row in rows], f"{name} CSV changed")
    require(EXPECTED.read_text().strip() == tables, "reference metric tables do not match the logs")
    require(all(row["falls"] == 0 for row in summary if row["cell"].startswith("ideal__")), "ideal fall")
    print("Calibration (target, seed, observed): " + "; ".join(f"{t:.0%}, {seed}, {rate:.4%}" for t, seed, rate in calibration()))
    for row in summary:
        if row["cell"].startswith(("burst1__", "burst5__")):
            target = 1 if row["cell"].startswith("burst1__") else 5
            loss = 100 * (row["pilot_first_lost"] + row["telemetry_first_lost"]) / (row["pilot_offered"] + row["telemetry_offered"])
            require(abs(loss - target) <= .1 * target, f"{row['cell']} pooled GE loss = {loss:.4f}%")
            print(f"{row['cell']} pooled first loss: {loss:.4f}%")
    for seed in SEEDS:
        for cell in (cell for cell in CELLS if cell.reliable):
            require(signatures[cell.key, seed][0] == signatures[f"{cell.name}__best_effort", seed][0], "unpaired mode draws")
        require(signatures["ideal__best_effort", seed][1] == signatures["telemetry_only_burst5__best_effort", seed][1], "telemetry changed the local loop")
    require(all(row["true_stops"] == 1 and row["false_stops"] == 0 for row in per_episode
                if row["cell"].startswith("scripted_outage")), "scripted outage did not produce exactly one true stop")
    duration = audit_demo()
    print(f"PASS: {len(per_episode)} episodes, {len(summary)} cells; GE loss, complete logs, ideal falls, report replay, telemetry isolation, outage control, {duration:g} s demo")


if __name__ == "__main__":
    main()

import csv
import gzip
from pathlib import Path

import numpy as np


RADIO_STOP_STATE = 4
RADIO_STOP_REASON = 7


def records(path):
    with gzip.open(path, "rt", newline="") as input_file:
        yield from csv.DictReader(input_file)


def series(rows, field):
    return np.array([float(row[field]) if row[field] else np.nan for row in rows])


def edges(mask):
    return mask & ~np.r_[False, mask[:-1]]


def rmse(error):
    return float(np.sqrt(np.nanmean(np.square(error))))


def age_stats(data, prefix):
    return {f"{prefix}_{label}_ms": float(np.nanpercentile(data, value))
            for label, value in (("p50", 50), ("p95", 95), ("p99", 99), ("max", 100))}


def episode_metrics(path):
    trace = list(records(path / "trace.csv.gz"))
    packets = list(records(path / "messages.csv.gz"))
    first = [(row["stream"], int(row["dropped"])) for row in records(path / "attempts.csv.gz")
             if row["attempt"] == "0"]
    age = series(trace, "cmd_age_ms")
    pitch = series(trace, "pitch_deg")
    stops = edges((series(trace, "safety_state") == RADIO_STOP_STATE)
                  & (series(trace, "safety_reason") == RADIO_STOP_REASON))
    outage = series(trace, "outage").astype(bool)
    result = {"cell": path.parent.name, "seed": int(path.name),
              **age_stats(age, "cmd"), "cmd_unavailable_fraction": float(np.isnan(age).mean()),
              **age_stats(series(trace, "fast_age_ms"), "telem_fast"),
              **age_stats(series(trace, "health_age_ms"), "telem_health"),
              "cmd_source_stale_fraction": float((age > 150).mean()),
              "rx_watchdog_fraction": float((series(trace, "cmd_silence_ms") > 150).mean()),
              "radio_stops": int(stops.sum()), "false_stops": int((stops & ~outage).sum()),
              "true_stops": int((stops & outage).sum()),
              "speed_tracking_rmse_m_s": rmse(series(trace, "speed_m_s") - series(trace, "requested_m_s")),
              "pitch_rms_deg": rmse(pitch),
              "onboard_pitch_rmse_deg": rmse(series(trace, "est_pitch_deg") - pitch),
              "remote_pitch_rmse_deg": rmse(series(trace, "remote_pitch_deg") - pitch),
              "falls": int(series(trace, "fall").max())}
    for name, streams in (("pilot", {"pilot"}), ("telemetry", {"telem_fast", "telem_health"})):
        result[f"{name}_offered"] = sum(stream in streams for stream, loss in first)
        result[f"{name}_first_lost"] = sum(loss for stream, loss in first if stream in streams)
        result[f"{name}_final_lost"] = sum(int(row["dropped"]) for row in packets if row["stream"] in streams)
    return result


def aggregate(by_episode):
    groups = {}
    for episode in by_episode:
        groups.setdefault(episode["cell"], []).append(episode)
    result = []
    for cell, rows in groups.items():
        summary = {"cell": cell, "episodes": len(rows)}
        for key in rows[0]:
            if key in {"cell", "seed"}:
                continue
            population = [row[key] for row in rows]
            if key in {"radio_stops", "false_stops", "true_stops", "falls"} or key.endswith(("_lost", "_offered")):
                summary[key] = sum(population)
            elif key.endswith("_max_ms"):
                summary[key] = max(population)
            else:
                summary[key] = float(np.mean(population))
        for key in ("pilot", "telemetry"):
            for stage in ("first", "final"):
                summary[f"{key}_{stage}_loss_pct"] = 100 * summary[f"{key}_{stage}_lost"] / summary[f"{key}_offered"]
        summary["trigger_rate_pct"] = 100 * sum(row["radio_stops"] > 0 for row in rows) / len(rows)
        summary["false_trigger_rate_pct"] = 100 * sum(row["false_stops"] > 0 for row in rows) / len(rows)
        result.append(summary)
    return result


def report_table(summary):
    lines = ["| Cell | First pilot loss % | Final pilot loss % | Age p50 / p95 / p99 / max (ms) | Stop / false rate % | Tracking RMSE (m/s) | Pitch RMS (deg) | Onboard / remote pitch RMSE (deg) | Falls |",
             "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for row in summary:
        age = " / ".join(f"{row[f'cmd_{key}_ms']:.2f}" for key in ("p50", "p95", "p99", "max"))
        lines.append(f"| `{row['cell']}` | {row['pilot_first_loss_pct']:.3f} | {row['pilot_final_loss_pct']:.3f} | {age} | "
                     f"{row['trigger_rate_pct']:.1f} / {row['false_trigger_rate_pct']:.1f} | "
                     f"{row['speed_tracking_rmse_m_s']:.4f} | {row['pitch_rms_deg']:.4f} | "
                     f"{row['onboard_pitch_rmse_deg']:.4f} / {row['remote_pitch_rmse_deg']:.4f} | {row['falls']} |")
    return "\n".join(lines)


def paired_table(by_episode):
    data = {(row["cell"], row["seed"]): row for row in by_episode}
    seeds = sorted({row["seed"] for row in by_episode})
    lines = ["| Target | Mode | Delta mean p99 (ms) | Delta mean max age (ms) | Delta false episodes | Delta mean tracking RMSE (m/s) | Delta mean pitch RMS (deg) |",
             "|---|---|---:|---:|---:|---:|---:|"]
    for loss in (1, 5):
        for mode in ("best_effort", "reliable"):
            pairs = [(data[f"burst{loss}__{mode}", seed], data[f"iid{loss}__{mode}", seed]) for seed in seeds]
            def delta(field):
                return np.mean([burst[field] - iid[field] for burst, iid in pairs])
            false = sum(int(burst["false_stops"] > 0) - int(iid["false_stops"] > 0) for burst, iid in pairs)
            lines.append(f"| {loss}% | {mode} | {delta('cmd_p99_ms'):+.2f} | {delta('cmd_max_ms'):+.2f} | "
                         f"{false:+d} | {delta('speed_tracking_rmse_m_s'):+.4f} | {delta('pitch_rms_deg'):+.4f} |")
    return "\n".join(lines)


def result_tables(per_episode, summary):
    return report_table(summary) + "\n\n" + paired_table(per_episode)

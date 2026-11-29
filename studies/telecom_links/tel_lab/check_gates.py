"""Numeric and artifact gates for the telecom link study; exits non-zero on failure."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parent


def require(condition: bool, message: str) -> None:
    if not condition:
        raise SystemExit(f"FAIL: {message}")


def main() -> None:
    data = json.loads((ROOT / "results.json").read_text())
    require(data["can"]["frames"]["classic"]["worst"]["bits"] == 135, "classic worst frame length")
    require(data["can"]["frames"]["fd"]["floor"]["total_bits"] == 126, "ISO CAN-FD floor total")
    require(data["can"]["frames"]["fd"]["worst"]["total_bits"] == 148, "ISO CAN-FD bound total")
    for leg in ("wbr_left", "wbr_right"):
        wbr = data["can"]["loads"][leg]["worst"]
        require(abs(wbr["classic_1mbit"] - 0.405) < 1e-9, "WBR classical occupancy")
        require(abs(wbr["fd_1_5mbit"] - 0.168) < 1e-9, "WBR CAN-FD occupancy")
        bounds = data["can"]["rta"][leg]["worst"]
        require(all(len(values) == 6 for values in bounds.values()), "WBR per-ID RTA coverage")
        require(abs(max(bounds["classic_1mbit"].values()) - 0.81) < 1e-9, "WBR classical RTA")
        require(abs(max(bounds["fd_1_5mbit"].values()) - 0.336) < 1e-9, "WBR FD RTA")
    arm = data["can"]["rta"]["openarm_7_joint"]["worst"]
    require(len(arm["fd_1_5mbit"]) == 14 and max(arm["fd_1_5mbit"].values()) < 1.0, "arm FD RTA")
    require(len(arm["classic_1mbit"]) == 14 and all(value is None for value in arm["classic_1mbit"].values()),
            "classical arm overload not represented")
    poll = "openarm_7_joint_with_polls"
    require(abs(data["can"]["loads"][poll]["floor"]["fd_1_5mbit"] - 1.0164) < 1e-9,
            "FD poll traffic must exceed capacity even at the floor")
    for values in data["can"]["rta"][poll]["worst"].values():
        require(len(values) == 21 and all(value is None for value in values.values()), "polling overload RTA")
    cross = data["can"]["cross_check"]
    for row in cross.values():
        require(abs(row["oa06_us"] - row["oa06_saved_us"]) < 1e-9 and
                abs(row["oa06_split_occupancy"] - row["oa06_saved_split_occupancy"]) < 1e-9,
                "OA06 reproduced and saved values disagree")
    require(abs(cross["floor"]["oa06_split_occupancy"] - 0.7616) < 1e-9, "archived OpenArm floor cross-check")
    require(abs(cross["worst"]["oa06_split_occupancy"] - 0.8416) < 1e-9, "archived OpenArm bound cross-check")
    require(abs(cross["floor"]["corrected_us"] - 48.4) < 1e-9, "ISO floor airtime")
    require(abs(cross["worst"]["corrected_us"] - 56.0) < 1e-9, "ISO bound airtime")
    require(len(data["aoi"]["rows"]) == 20, "AoI case coverage")
    mean_error = peak_error = 0.0
    for row in data["aoi"]["rows"]:
        mean_error = max(mean_error, abs(row["analytic_mean_ms"] - row["mc_mean_ms"]))
        peak_error = max(peak_error, abs(row["analytic_mean_peak_ms"] - row["mc_mean_peak_ms"]))
    require(mean_error < 0.35 and peak_error < 0.12, "jittered AoI Monte Carlo agreement")
    boundary = data["aoi"]["boundary"]["rows"]
    for model in ("iid", "ge"):
        cases = {row["delay_ms"]: row for row in boundary if row["model"] == model and row["loss"] == 0}
        require(cases[7.0]["pass_count"] == cases[7.0]["trials"] and cases[8.0]["pass_count"] == 0,
                f"{model} clean balance bracket at 7 and 8 ms")
    require(any(row["loss"] and row["pass_count"] < row["trials"] and row["delay_ms"] <= 6
                for row in boundary if row["model"] == "ge"), "burst loss did not shift boundary")
    require(10.0 < data["aoi"]["phase"]["critical"]["delay_ms"] < 11.0, "linear delay margin")
    for row in data["radio"]["stop_rows"]:
        require(0 < row["iid_probability"] < row["ge_probability"] < 1, "GE burst penalty")
    require(abs(data["radio"]["link_rows"][-1]["margin_db"] - 42.8) < 1.0, "RF reference scenario")
    for name in ("can_load", "aoi_balance", "balance_boundary", "radio_estop"):
        require((ROOT / "media" / f"{name}.png").read_bytes().startswith(b"\x89PNG"), f"PNG artifact {name}")
        require((ROOT / "media" / f"{name}.svg").read_text().lstrip().startswith("<?xml"), f"SVG artifact {name}")
    video = subprocess.check_output([
        "ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "default=nw=1:nk=1",
        str(ROOT / "media" / "aoi_balance.mp4")
    ], text=True).strip()
    duration = float(video)
    require(20.0 <= duration <= 40.0, f"MP4 duration {duration}")
    print(f"PASS: CAN/RTA, AoI max mean/mean-peak error {mean_error:.3f}/{peak_error:.3f} ms, balance bracket, radio, 4 PNG/SVG pairs, {duration:.2f} s MP4")


if __name__ == "__main__":
    main()


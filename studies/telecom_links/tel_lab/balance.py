"""Delayed/lossy linear WBR balance replay using the reference LQR design."""

from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
import json
import os
from pathlib import Path
import sys

import numpy as np
from scipy.linalg import expm
from scipy.optimize import brentq

from .aoi import packet_events


WBR_ROOT = Path(os.environ.get("WBR_ROOT", Path.home() / "wheel-biped-sim"))
BODY_PITCH = 4
PITCH_LIMIT_DEG = 12.0


@dataclass(frozen=True)
class BalanceReplay:
    time_s: np.ndarray
    pitch_rad: np.ndarray
    state: np.ndarray
    generation: np.ndarray
    arrivals: np.ndarray
    max_abs_pitch_rad: float
    stable: bool


@lru_cache(maxsize=1)
def source_lqr() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    sys.path.insert(0, str(WBR_ROOT))
    from wbr.control.lqr import design_gains, gain
    from wbr.dynamics import model
    params = json.loads((WBR_ROOT / "models/design.json").read_text())
    A, B, _, _ = model.linearize(params, 0.18)
    coefficients = design_gains(params, n=15, deg=3)[0]
    K = gain(coefficients, 0.18)
    return A, B, K


@lru_cache(maxsize=8)
def _discretize(dt_s: float) -> tuple[np.ndarray, np.ndarray]:
    A, B, _ = source_lqr()
    augmented = np.zeros((A.shape[0] + B.shape[1], A.shape[0] + B.shape[1]))
    augmented[:A.shape[0], :A.shape[0]] = A
    augmented[:A.shape[0], A.shape[0]:] = B
    discrete = expm(augmented * dt_s)
    return discrete[:A.shape[0], :A.shape[0]], discrete[:A.shape[0], A.shape[0]:]


def replay(duration_s: float = 4.0, dt_s: float = 0.002, loss: float = 0.0,
           delay_s: float = 0.004, jitter_s: float = 0.0, model: str = "iid",
           seed: int = 20261129, initial_pitch_deg: float = 2.0,
           kick_deg_s: float = 0.0) -> BalanceReplay:
    A, _, K = source_lqr()
    Ad, Bd = _discretize(dt_s)
    count = int(round(duration_s / dt_s))
    generation, arrivals = packet_events(dt_s, delay_s, loss, count, model, seed, jitter_s)
    arrival_ticks = np.ceil(arrivals / dt_s - 1e-10).astype(int)
    schedule = np.full(count, -1, dtype=int)
    in_window = arrival_ticks < count
    np.maximum.at(schedule, arrival_ticks[in_window], generation[in_window])
    latest = np.maximum.accumulate(schedule)
    state = np.zeros(A.shape[0])
    state[BODY_PITCH] = np.deg2rad(initial_pitch_deg)
    trace = np.zeros((count, A.shape[0]))
    kick_period = round(0.4 / dt_s)
    for tick in range(count):
        if kick_deg_s and tick and tick % kick_period == 0:
            state[BODY_PITCH + 1] += np.deg2rad(kick_deg_s)
        trace[tick] = state
        state = step(Ad, Bd, K, state, trace[max(0, latest[tick])])
    pitch = trace[:, BODY_PITCH]
    max_abs = float(np.max(np.abs(pitch)))
    stable = bool(np.isfinite(trace).all() and max_abs < np.deg2rad(PITCH_LIMIT_DEG))
    return BalanceReplay(np.arange(count) * dt_s, pitch, trace, generation, arrivals, max_abs, stable)


def step(plant: np.ndarray, input_map: np.ndarray, gain: np.ndarray,
         state: np.ndarray, held_state: np.ndarray) -> np.ndarray:
    return plant @ state - input_map @ (gain @ held_state)


def delay_margin() -> dict:
    """Find unity eigenlocus crossings of the continuous two-input return ratio."""
    plant, input_map, gain = source_lqr()
    identity = np.eye(len(plant))

    def loci(omega):
        values = np.linalg.eigvals(gain @ np.linalg.solve(1j * omega * identity - plant, input_map))
        return values[np.argsort(np.abs(values))]

    frequencies = np.geomspace(0.001, 100_000.0, 1000)
    magnitudes = np.array([np.abs(loci(omega)) - 1 for omega in frequencies])
    crossings = []
    for index, values in enumerate(magnitudes.T):
        for lower in np.flatnonzero(values[:-1] * values[1:] < 0):
            omega = brentq(lambda value: abs(loci(value)[index]) - 1,
                           frequencies[lower], frequencies[lower + 1])
            phase = (np.angle(loci(omega)[index]) + np.pi) % (2 * np.pi)
            crossings.append({"omega_rad_s": omega, "phase_deg": float(np.rad2deg(phase)),
                              "delay_ms": 1000 * phase / omega})
    return {"critical": min(crossings, key=lambda row: row["delay_ms"]), "crossings": crossings,
            "max_closed_pole_real_per_s": float(np.linalg.eigvals(plant - input_map @ gain).real.max())}


def phase_margin_loss_rad(omega_c_rad_s: float, delay_s: float) -> float:
    if omega_c_rad_s < 0 or delay_s < 0:
        raise ValueError("frequency and delay must be non-negative")
    return omega_c_rad_s * delay_s


def boundary_grid(losses: list[float], delays_s: list[float], seeds: tuple[int, ...] = (11, 29, 47)) -> dict:
    rows = []
    for model in ("iid", "ge"):
        for loss in losses:
            for delay in delays_s:
                runs = [replay(loss=loss, delay_s=delay, jitter_s=0.001, model=model,
                               seed=seed, kick_deg_s=20.0) for seed in seeds]
                rows.append({
                    "model": model, "loss": loss, "delay_ms": delay * 1000.0,
                    "pass_count": sum(run.stable for run in runs), "trials": len(runs),
                    "max_pitch_deg": max(float(np.rad2deg(run.max_abs_pitch_rad)) for run in runs),
                })
    return {"rows": rows, "seeds": seeds, "jitter_ms": 1.0, "kick_deg_s": 20.0}


"""Age-of-information formulas and reproducible Bernoulli/GE simulations."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class AoIStats:
    mean_s: float
    mean_peak_s: float
    p99_s: float
    max_s: float
    success_rate: float


def gilbert_elliott_parameters(loss: float, mean_bad_slots: float = 10.0) -> tuple[float, float]:
    if not 0.0 <= loss < 1.0:
        raise ValueError("loss must be in [0, 1)")
    if mean_bad_slots < 1.0 or loss > mean_bad_slots / (1.0 + mean_bad_slots):
        raise ValueError("invalid transition probabilities")
    bad_to_good = 1.0 / mean_bad_slots
    good_to_bad = loss * bad_to_good / (1.0 - loss) if loss else 0.0
    return good_to_bad, bad_to_good


def aoi_iid_analytic(period_s: float, service_delay_s: float, loss: float) -> tuple[float, float]:
    """Return time-average AoI and expected renewal peak for iid loss."""
    if period_s <= 0 or service_delay_s < 0 or not 0 <= loss < 1:
        raise ValueError("invalid AoI inputs")
    mean = service_delay_s + period_s * (1.0 + loss) / (2.0 * (1.0 - loss))
    peak = service_delay_s + period_s / (1.0 - loss)
    return mean, peak


def aoi_ge_analytic(period_s: float, service_delay_s: float, loss: float,
                    mean_bad_slots: float = 10.0) -> tuple[float, float]:
    """Return Markov-loss time-average AoI and expected renewal peak.

    The renewal gap K is one slot with probability 1-p_gb; otherwise it is
    one plus a geometric bad-state run.  This gives E[K] and E[K^2] exactly.
    """
    if period_s <= 0 or service_delay_s < 0 or not 0 <= loss < 1:
        raise ValueError("invalid AoI inputs")
    good_to_bad, bad_to_good = gilbert_elliott_parameters(loss, mean_bad_slots)
    mean_gap = 1.0 + good_to_bad / bad_to_good
    second_gap = 1.0 + good_to_bad * (2.0 / bad_to_good + (2.0 - bad_to_good) / bad_to_good**2)
    mean = service_delay_s + period_s * second_gap / (2.0 * mean_gap)
    peak = service_delay_s + period_s * mean_gap
    return mean, peak


def _ge_states(count: int, loss: float, mean_bad_slots: float, rng: np.random.Generator) -> np.ndarray:
    good_to_bad, bad_to_good = gilbert_elliott_parameters(loss, mean_bad_slots)
    if good_to_bad == 0:
        return np.zeros(count, dtype=bool)
    state_bad = bool(rng.random() < loss)
    states = np.empty(count, dtype=bool)
    start = 0
    while start < count:
        exit_probability = bad_to_good if state_bad else good_to_bad
        stop = start + int(rng.geometric(exit_probability))
        states[start:stop] = state_bad
        start, state_bad = stop, not state_bad
    return states


def packet_events(period_s: float, service_delay_s: float, loss: float, slots: int,
                  model: str, seed: int, jitter_s: float = 0.0,
                  mean_bad_slots: float = 10.0) -> tuple[np.ndarray, np.ndarray]:
    """Return offered sequence numbers and arrival times for delivered packets."""
    if period_s <= 0 or service_delay_s < 0 or jitter_s < 0 or not 0 <= loss < 1 or slots < 1:
        raise ValueError("invalid packet event inputs")
    rng = np.random.default_rng(seed)
    if model == "iid":
        lost = rng.random(slots) < loss
    elif model == "ge":
        lost = _ge_states(slots, loss, mean_bad_slots, rng)
    else:
        raise ValueError("model must be iid or ge")
    generation = np.flatnonzero(~lost)
    delay = service_delay_s + rng.uniform(0.0, jitter_s, size=len(generation))
    return generation, generation * period_s + delay


def fresh_events(generation: np.ndarray, arrivals: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    if not len(generation):
        return generation, arrivals
    order = np.lexsort((-generation, arrivals))
    sequence, times = generation[order], arrivals[order]
    fresh = sequence > np.r_[-1, np.maximum.accumulate(sequence[:-1])]
    return sequence[fresh], times[fresh]


def simulate_aoi(period_s: float, service_delay_s: float, loss: float, slots: int = 100_000,
                 model: str = "iid", seed: int = 20261129, mean_bad_slots: float = 10.0,
                 jitter_s: float = 0.0) -> AoIStats:
    sequence, arrivals = packet_events(period_s, service_delay_s, loss, slots, model, seed,
                                      jitter_s, mean_bad_slots)
    success_rate = len(sequence) / slots
    sequence, arrivals = fresh_events(sequence, arrivals)
    if len(sequence) < 3:
        return AoIStats(math.inf, math.inf, math.inf, math.inf, 0.0)
    intervals = np.diff(arrivals)
    reset = arrivals[:-1] - sequence[:-1] * period_s
    peaks = reset + intervals
    average = np.dot((reset + peaks) / 2.0, intervals) / intervals.sum()
    return AoIStats(float(average), float(peaks.mean()), float(np.quantile(peaks, 0.99)),
                    float(peaks.max()), success_rate)


def aoi_trace(time: np.ndarray, period_s: float, sequence: np.ndarray,
              arrivals: np.ndarray) -> np.ndarray:
    sequence, arrivals = fresh_events(sequence, arrivals)
    index = np.searchsorted(arrivals, time, side="right") - 1
    age = np.full(time.shape, np.nan)
    valid = index >= 0
    age[valid] = time[valid] - period_s * sequence[index[valid]]
    return age


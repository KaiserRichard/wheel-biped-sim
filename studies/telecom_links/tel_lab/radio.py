"""Radio e-stop watchdog probabilities and transparent link-budget scenarios."""

from __future__ import annotations

from dataclasses import dataclass
import math

from .aoi import gilbert_elliott_parameters


@dataclass(frozen=True)
class LinkRow:
    label: str
    distance_m: float
    path_loss_db: float
    received_dbm: float
    margin_db: float


def link_margin(distance_m: float, tx_dbm: float = 20.0, net_gain_db: float = 0.0,
                sensitivity_dbm: float = -108.0, frequency_hz: float = 2.4e9) -> LinkRow:
    if distance_m <= 0:
        raise ValueError("distance must be positive")
    path_loss = 20.0 * math.log10(4.0 * math.pi * distance_m * frequency_hz / 299_792_458)
    received = tx_dbm + net_gain_db - path_loss
    return LinkRow(f"{distance_m:g} m", distance_m, path_loss, received, received - sensitivity_dbm)


def _attempt_mix(packet_rate_hz: float, watchdog_s: float) -> tuple[int, float]:
    if packet_rate_hz <= 0 or watchdog_s <= 0:
        raise ValueError("invalid deadline or radio rate")
    opportunity_count = packet_rate_hz * watchdog_s
    whole = math.floor(opportunity_count)
    return whole, opportunity_count - whole


def stop_delay_probability_iid(loss: float, packet_rate_hz: float = 250.0,
                               watchdog_s: float = 0.150) -> float:
    if not 0 <= loss <= 1:
        raise ValueError("invalid loss probability")
    attempts, fraction = _attempt_mix(packet_rate_hz, watchdog_s)
    return (1.0 - fraction) * loss ** attempts + fraction * loss ** (attempts + 1)


def stop_delay_probability_ge(loss: float, packet_rate_hz: float = 250.0,
                              watchdog_s: float = 0.150, mean_bad_slots: float = 10.0) -> float:
    if not 0 <= loss < 1 or packet_rate_hz <= 0 or watchdog_s <= 0:
        raise ValueError("invalid radio parameters")
    attempts, fraction = _attempt_mix(packet_rate_hz, watchdog_s)
    _, bad_to_good = gilbert_elliott_parameters(loss, mean_bad_slots)
    first = loss * (1.0 - bad_to_good) ** (attempts - 1) if attempts else 1.0
    second = loss * (1.0 - bad_to_good) ** attempts
    return (1.0 - fraction) * first + fraction * second


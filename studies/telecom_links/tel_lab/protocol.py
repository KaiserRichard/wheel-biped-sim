"""Pure CAN/CAN-FD airtime and fixed-priority response-time calculations."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable


CLASSIC_RAW_BITS_8B = 111
CLASSIC_WORST_BITS_8B = 135
FD_TAIL_BITS = 13


def exact_dynamic_stuffing(bits: Iterable[int]) -> int:
    values = list(bits)
    if any(bit not in (0, 1) for bit in values):
        raise ValueError("bits must contain only zero and one")
    return len(_stuff_positions(values, trailing=True))


def _bits(value: int, width: int) -> list[int]:
    return [(value >> shift) & 1 for shift in range(width - 1, -1, -1)]


def _stuff_positions(values: list[int], trailing: bool) -> list[int]:
    positions = []
    previous, run = -1, 0
    for index, bit in enumerate(values):
        if run == 5:
            positions.append(index)
            previous, run = 1 - previous, 1
        run = run + 1 if bit == previous else 1
        previous = bit
    if trailing and run == 5:
        positions.append(len(values))
    return positions


def representative_dynamic_stuffing(identifier: int, payload: bytes, fd: bool) -> tuple[int, int]:
    """Count insertions for an illustrative payload, with classical CRC-15."""
    if not 0 <= identifier <= 0x7FF:
        raise ValueError("standard identifier must be 0..0x7ff")
    if len(payload) != 8:
        raise ValueError("this study's fixture is eight data bytes")
    data = [bit for byte in payload for bit in _bits(byte, 8)]
    if fd:
        prefix = [0] + _bits(identifier, 11) + [0, 0, 1, 0, 1, 0] + _bits(8, 4)
        positions = _stuff_positions(prefix + data, trailing=False)
        nominal = sum(position < 17 for position in positions)
        return nominal, len(positions) - nominal
    values = [0] + _bits(identifier, 11) + [0, 0, 0] + _bits(8, 4) + data
    crc = 0
    for bit in values:
        feedback = (crc >> 14) ^ bit
        crc = ((crc << 1) & 0x7FFF) ^ (0x4599 if feedback else 0)
    return len(_stuff_positions(values + _bits(crc, 15), trailing=True)), 0


def classic_frame_bits(payload_bytes: int = 8, mode: str = "floor", identifier: int = 1) -> int:
    if payload_bytes != 8:
        raise ValueError("the WBR mapping uses eight-byte motor frames")
    if mode == "floor":
        return CLASSIC_RAW_BITS_8B
    if mode == "worst":
        return CLASSIC_WORST_BITS_8B
    if mode == "typical":
        return CLASSIC_RAW_BITS_8B + representative_dynamic_stuffing(identifier, bytes(range(8)), fd=False)[0]
    raise ValueError("mode must be floor, typical, or worst")


def fd_frame_parts(payload_bytes: int = 8, mode: str = "floor", identifier: int = 1) -> tuple[int, int, int]:
    """Return nominal equivalents, data equivalents, and total wire bits."""
    if payload_bytes != 8:
        raise ValueError("the OpenArm and WBR fixtures use eight-byte frames")
    if mode == "typical":
        nominal_stuff, data_stuff = representative_dynamic_stuffing(identifier, bytes(range(8)), fd=True)
    elif mode == "floor":
        nominal_stuff, data_stuff = 0, 0
    elif mode == "worst":
        nominal_stuff, data_stuff = (17 - 1) // 4, math.ceil((5 + 64) / 4)
    else:
        raise ValueError("mode must be floor, typical, or worst")
    nominal = 17 + FD_TAIL_BITS - 1 + nominal_stuff
    data = 5 + 1 + 64 + 4 + 17 + 6 + data_stuff
    return nominal, data, nominal + data


def fd_airtime_seconds(nominal_bits: int, data_bits: int, nominal_bps: int = 1_000_000,
                       data_bps: int = 5_000_000) -> float:
    if nominal_bps <= 0 or data_bps <= 0:
        raise ValueError("bitrates must be positive")
    return nominal_bits / nominal_bps + data_bits / data_bps


@dataclass(frozen=True)
class Message:
    name: str
    identifier: int
    period_s: float
    frame_time_s: float


def response_time_analysis(messages: Iterable[Message]) -> dict[str, float | None]:
    """Standard fixed-priority CAN response-time analysis.

    Lower numerical CAN identifiers have higher priority. Blocking is one
    lower-priority non-preemptive frame, and interference is from all higher
    priority periodic frames. This study analyzes equal-period streams with
    deadlines equal to their period. No full-set bound is issued in overload.
    """
    ordered = sorted(messages, key=lambda item: item.identifier)
    if not ordered:
        return {}
    period = ordered[0].period_s
    if any(item.period_s != period for item in ordered) or period <= 0:
        raise ValueError("expected a common positive period")
    if sum(item.frame_time_s for item in ordered) > period:
        return dict.fromkeys(item.name for item in ordered)
    result = {}
    for index, message in enumerate(ordered):
        higher = ordered[:index]
        lower = ordered[index + 1:]
        blocking = max((item.frame_time_s for item in lower), default=0.0)
        waiting = blocking + sum(item.frame_time_s for item in higher)
        result[message.name] = waiting + message.frame_time_s
    return result




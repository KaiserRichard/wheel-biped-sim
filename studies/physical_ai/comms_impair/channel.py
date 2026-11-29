"""Desktop-only synthetic communication impairment model (all times in ms)."""

from dataclasses import dataclass
import math

import numpy as np


SLOT_MS = 4
TIMEOUT_MS = 40
MAX_ATTEMPTS = 7
MEAN_BAD_SLOTS = 10


def independent_bit_per(ber: float, packet_bits: int) -> float:
    if not 0 <= ber <= 1 or not isinstance(packet_bits, int) or packet_bits <= 0:
        raise ValueError("expected BER in [0, 1] and a positive integer bit count")
    return 1.0 if ber == 1 else -math.expm1(packet_bits * math.log1p(-ber))


@dataclass(frozen=True)
class Condition:
    kind: str = "ideal"
    loss: float = 0.0
    jitter_ms: int = 0


@dataclass(frozen=True)
class Attempt:
    timestamp_tx: int
    timestamp_rx: int | None
    channel_state: str


@dataclass(frozen=True)
class Message:
    stream: str
    sequence_id: int
    timestamp_tx: int
    attempts: tuple[Attempt, ...]

    @property
    def timestamp_rx(self):
        return self.attempts[-1].timestamp_rx

    def row(self):
        arrival = self.timestamp_rx
        return (self.stream, self.timestamp_tx, arrival, self.sequence_id,
                int(arrival is None), self.attempts[0].channel_state,
                None if arrival is None else arrival - self.timestamp_tx, len(self.attempts))


def gilbert_elliott(loss, slots, rng):
    bad = rng.random() < loss
    exit_bad = 1 / MEAN_BAD_SLOTS
    enter_bad = loss * exit_bad / (1 - loss)
    states = np.zeros(slots, dtype=bool)
    cursor = 0
    while cursor < slots:
        end = cursor + int(rng.geometric(exit_bad if bad else enter_bad))
        if bad:
            states[cursor:end] = True
        cursor = end
        bad = not bad
    return states


def transmit(stream, timestamps, condition, reliable, rng, burst_states=None):
    limit = MAX_ATTEMPTS if reliable else 1
    draws = rng.random((len(timestamps), MAX_ATTEMPTS)) if condition.kind == "iid" else None
    delays = (rng.integers(0, condition.jitter_ms + 1, (len(timestamps), MAX_ATTEMPTS))
              if condition.jitter_ms else None)
    messages = []
    for sequence, timestamp in enumerate(timestamps):
        attempts = []
        for retry in range(limit):
            sent = timestamp + retry * TIMEOUT_MS
            if condition.kind == "burst":
                lost = bool(burst_states[sent // SLOT_MS])
                state = "B" if lost else "G"
            elif condition.kind == "iid":
                lost = bool(draws[sequence, retry] < condition.loss)
                state = "iid"
            else:
                lost, state = False, condition.kind
            delay = 0 if delays is None else int(delays[sequence, retry])
            attempts.append(Attempt(sent, None if lost else sent + delay, state))
            if not lost:
                break
        messages.append(Message(stream, sequence, timestamp, tuple(attempts)))
    return messages


@dataclass(frozen=True)
class Receiver:
    sequence_id: int = -1
    timestamp_tx: int = -1
    timestamp_rx: int = -1


def step(receiver, arrivals):
    newest = max(arrivals, key=lambda message: message.sequence_id, default=None)
    if newest is not None and newest.sequence_id > receiver.sequence_id:
        return Receiver(newest.sequence_id, newest.timestamp_tx, newest.timestamp_rx)
    return receiver

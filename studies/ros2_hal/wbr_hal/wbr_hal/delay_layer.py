"""Integer-nanosecond timing reference for dependency-free replay."""

from dataclasses import dataclass


@dataclass(frozen=True)
class CommandRecord:
    sequence: int
    joint: str
    value: float
    source_time_ns: int
    apply_time_ns: int
    age_ns: int


class DelayLayer:
    def __init__(self, delays_ns: dict[str, int]):
        self.delays_ns = dict(delays_ns)
        if any(delay < 0 for delay in self.delays_ns.values()):
            raise ValueError('negative delay')
        self.pending: list[tuple[int, int, str, float, int]] = []
        self.sequence = 0

    def submit(self, joint: str, value: float, source_time_ns: int) -> None:
        due = source_time_ns + self.delays_ns[joint]
        self.pending.append((due, self.sequence, joint, value, source_time_ns))
        self.sequence += 1

    def apply(self, now_ns: int) -> list[CommandRecord]:
        ready = []
        waiting = []
        for due, sequence, joint, value, source in self.pending:
            if due <= now_ns:
                ready.append(CommandRecord(sequence, joint, value, source, now_ns, now_ns - source))
            else:
                waiting.append((due, sequence, joint, value, source))
        self.pending = waiting
        return ready

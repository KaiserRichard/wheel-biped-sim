from dataclasses import dataclass

from channel import Condition


DURATION_MS = 32_000
SEEDS = tuple(range(6100, 6112))
COMMAND_PERIOD_MS = 4
FAST_PERIOD_MS = 4
HEALTH_PERIOD_MS = 100
HEALTH_PHASE_MS = 2
CONTROL_PERIOD_MS = 2
WATCHDOG_MS = 150
OUTAGE_MS = (10000, 10640)
PACKET_BITS_EXAMPLE = 256
BER_EXAMPLE = 1e-5
FALL_TILT_DEG = 30
STREAMS = ("pilot", "telem_fast", "telem_health")
MESSAGE_FIELDS = ("stream", "timestamp_tx", "timestamp_rx", "sequence_id", "dropped",
                  "channel_state", "delay_ms", "attempt_count")
ATTEMPT_FIELDS = ("stream", "sequence_id", "attempt", "timestamp_tx", "timestamp_rx",
                  "dropped", "channel_state", "delay_ms")
TRACE_FIELDS = ("time_ms", "outage", "cmd_seq", "cmd_age_ms", "cmd_silence_ms",
                "requested_m_s", "received_m_s", "local_ref_m_s", "speed_m_s", "pitch_deg",
                "est_pitch_deg", "safety_state", "safety_reason", "fall", "fast_seq",
                "fast_age_ms", "remote_pitch_deg", "health_seq", "health_age_ms")


@dataclass(frozen=True)
class Cell:
    name: str
    pilot: Condition
    telemetry: Condition
    reliable: bool
    outage: bool = False

    @property
    def key(self):
        return f"{self.name}__{'reliable' if self.reliable else 'best_effort'}"


IDEAL = Condition()
PROFILES = {
    "ideal": IDEAL, "iid1": Condition("iid", .01), "iid5": Condition("iid", .05),
    "burst1": Condition("burst", .01), "burst5": Condition("burst", .05),
    **{f"jitter{delay}": Condition("jitter", jitter_ms=delay) for delay in (5, 10, 20)},
}
CELLS = tuple(Cell(name, profile, profile, reliable)
              for name, profile in PROFILES.items() for reliable in (False, True)) + (
    Cell("telemetry_only_burst5", IDEAL, PROFILES["burst5"], False),
    Cell("scripted_outage", IDEAL, IDEAL, False, outage=True),
)


def source_outage(time_ms, cell):
    return cell.outage and OUTAGE_MS[0] <= time_ms < OUTAGE_MS[1]


def send_times(stream, duration_ms, cell):
    if stream == "pilot":
        return [time_ms for time_ms in range(0, duration_ms, COMMAND_PERIOD_MS)
                if not source_outage(time_ms, cell)]
    if stream == "telem_fast":
        return range(0, duration_ms, FAST_PERIOD_MS)
    return range(HEALTH_PHASE_MS, duration_ms, HEALTH_PERIOD_MS)


def reference(time_ms):
    phase = time_ms % 8000
    if phase < 1000 or phase >= 7000:
        return 0.0
    if phase < 3000:
        return .18
    if phase < 5000:
        return .08
    return .22

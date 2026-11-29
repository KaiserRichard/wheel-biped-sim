import numpy as np
import pytest

from channel import Condition, Receiver, gilbert_elliott, independent_bit_per, step, transmit
from study import BER_EXAMPLE, PACKET_BITS_EXAMPLE


def test_independent_bits():
    assert independent_bit_per(BER_EXAMPLE, PACKET_BITS_EXAMPLE) == pytest.approx(
        1 - (1 - BER_EXAMPLE) ** PACKET_BITS_EXAMPLE)
    assert independent_bit_per(0, 256) == 0
    assert independent_bit_per(1, 256) == 1
    with pytest.raises(ValueError):
        independent_bit_per(.1, 0)


def test_ideal():
    packet, = transmit("pilot", [12], Condition(), True, np.random.default_rng(3))
    assert packet.row() == ("pilot", 12, 12, 0, 0, "ideal", 0, 1)


def test_burst_with_and_without_retransmit():
    states = np.ones(80, dtype=bool)
    states[20:] = False
    packet, = transmit("pilot", [0], Condition("burst", .05), True, np.random.default_rng(3), states)
    unretired, = transmit("pilot", [0], Condition("burst", .05), False, np.random.default_rng(3), states)
    assert [(attempt.timestamp_tx, attempt.channel_state) for attempt in packet.attempts] == [(0, "B"), (40, "B"), (80, "G")]
    assert packet.row()[-2:] == (80, 3)
    assert unretired.row()[4:] == (1, "B", None, 1)


def test_retry_exhaustion():
    packet, = transmit("pilot", [0], Condition("iid", 1), True, np.random.default_rng(3))
    assert len(packet.attempts) == 7
    assert packet.timestamp_rx is None


@pytest.mark.parametrize("delay", [5, 10, 20])
def test_jitter_is_bounded_and_lossless(delay):
    packets = transmit("pilot", list(range(1000)), Condition("jitter", jitter_ms=delay), True, np.random.default_rng(3))
    assert {packet.timestamp_rx - packet.timestamp_tx for packet in packets} == set(range(delay + 1))
    assert all(len(packet.attempts) == 1 for packet in packets)


def test_receiver_keeps_newest_source_order_and_state_is_immutable():
    older, newer = transmit("pilot", [0, 4], Condition(), False, np.random.default_rng(3))
    empty = Receiver()
    taken = step(empty, [newer, older])
    assert empty.sequence_id == -1
    assert taken.sequence_id == 1
    assert step(taken, [older]) == step(taken, []) == taken


def test_ge_is_repeatable_and_has_persistent_loss():
    states = gilbert_elliott(.05, 30000, np.random.default_rng(19))
    assert np.array_equal(states, gilbert_elliott(.05, 30000, np.random.default_rng(19)))
    assert states[1:][states[:-1]].mean() > .75

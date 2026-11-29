import math

import numpy as np

from tel_lab.aoi import aoi_ge_analytic, aoi_iid_analytic, aoi_trace, simulate_aoi
from tel_lab.balance import BODY_PITCH, replay, step
from tel_lab.protocol import Message, classic_frame_bits, exact_dynamic_stuffing, fd_airtime_seconds, fd_frame_parts, response_time_analysis
from tel_lab.radio import stop_delay_probability_ge, stop_delay_probability_iid


def test_hand_classic_and_fd_lengths():
    assert exact_dynamic_stuffing([0, 0, 0, 0, 0]) == 1
    assert exact_dynamic_stuffing([0] * 5 + [1] * 4) == 2
    assert exact_dynamic_stuffing([0, 1] * 8) == 0
    assert classic_frame_bits(mode="floor") == 111
    assert classic_frame_bits(mode="worst") == 135
    assert fd_frame_parts(mode="floor") == (29, 97, 126)
    assert fd_frame_parts(mode="worst") == (33, 115, 148)
    assert math.isclose(fd_airtime_seconds(33, 115), 56.0e-6)


def test_hand_aoi_no_loss_and_iid_formula():
    mean, peak = aoi_iid_analytic(0.002, 0.004, 0.0)
    assert math.isclose(mean, 0.005, rel_tol=0, abs_tol=1e-12)
    assert math.isclose(peak, 0.006, rel_tol=0, abs_tol=1e-12)
    mean_loss, peak_loss = aoi_iid_analytic(0.002, 0.004, 0.5)
    assert math.isclose(mean_loss, 0.007, rel_tol=0, abs_tol=1e-12)
    assert math.isclose(peak_loss, 0.008, rel_tol=0, abs_tol=1e-12)


def test_hand_ge_moments_reduce_to_no_loss():
    assert aoi_ge_analytic(0.002, 0.004, 0.0) == (0.005, 0.006)
    mean, peak = aoi_ge_analytic(0.002, 0.004, 0.2, mean_bad_slots=2.0)
    assert math.isclose(mean, 0.0058)
    assert math.isclose(peak, 0.0065)


def test_fixed_priority_rta_hand_case():
    messages = [Message("high", 1, 0.01, 0.001), Message("low", 2, 0.01, 0.002)]
    result = response_time_analysis(messages)
    assert math.isclose(result["high"], 0.003, abs_tol=1e-12)
    assert math.isclose(result["low"], 0.003, abs_tol=1e-12)


def test_overloaded_streams_do_not_get_a_full_set_bound():
    messages = [Message("command", 1, 0.01, 0.007), Message("poll", 0x7FF, 0.01, 0.004)]
    assert response_time_analysis(messages) == {"command": None, "poll": None}


def test_zero_loss_jitter_uses_mean_delay():
    observed = simulate_aoi(0.002, 0.004, 0, slots=5000, jitter_s=0.001)
    assert abs(observed.mean_s - 0.0055) < 0.00003
    assert abs(observed.mean_peak_s - 0.0065) < 0.00003


def test_older_arrival_does_not_roll_back_age():
    ages = aoi_trace(np.array([1., 2., 3.]), 1., np.array([0, 1]), np.array([2., 1.]))
    np.testing.assert_allclose(ages, [0., 1., 2.])


def test_step_feedback_sign_and_body_pitch():
    np.testing.assert_allclose(step(np.array([[2.]]), np.array([[1.]]), np.array([[3.]]),
                                    np.array([4.]), np.array([2.])), [2.])
    run = replay(duration_s=0.020, delay_s=0.0)
    assert math.isclose(run.state[0, BODY_PITCH], math.radians(2.0))
    assert run.state[0, 2] == 0.0


def test_stop_with_random_slot_phase():
    assert math.isclose(stop_delay_probability_iid(0.5, 10, 0.15), 0.375)
    assert math.isclose(stop_delay_probability_ge(0.25, 10, 0.15, 2), 0.1875)


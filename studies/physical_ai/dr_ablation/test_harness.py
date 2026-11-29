from dataclasses import replace

import numpy as np
import pytest

from dr_harness import CONTROL_DT, OBS_FIELDS, AblationEnv, Params, motor_command


@pytest.fixture(scope="module")
def env():
    return AblationEnv()


def test_motor_mapping_is_pure_and_preserves_gating():
    request = np.arange(6, dtype=float)
    mapped = motor_command(request, [9, -9], np.ones(6) * .5, np.ones(6) * 2, True)
    np.testing.assert_array_equal(mapped, [0, .5, 1.125, 1.5, 2, 2])
    np.testing.assert_array_equal(request, np.arange(6))
    assert not motor_command(request, [9, -9], np.ones(6), np.ones(6), False).any()


def test_noisy_reset_is_repeatable_and_restores_plant(env):
    params = Params(seed=12, task="hold", pitch0_deg=.2, gyro_noise_rad_s=.005, obs_delay_ms=1)
    obs0 = env.reset(params)
    obs1, terminated, truncated, info = env.step([0, 0])
    assert obs0.shape == obs1.shape == (len(OBS_FIELDS),)
    assert info["time_s"] == CONTROL_DT and not (terminated or truncated)
    env.reset(replace(params, mass_kg=8.5, floor_mu=.1, wheel_damping=.01))
    assert np.isclose(env.rig.m.body_mass.sum(), 8.5)
    np.testing.assert_array_equal(env.reset(params), obs0)
    np.testing.assert_array_equal(env.step([0, 0])[0], obs1)
    assert env.rig.m.body_mass.sum() == env.nominal_mass
    np.testing.assert_array_equal(env.rig.m.geom_friction, env.original["geom_friction"])


def test_residual_wheel_signs_and_command_delay(env):
    params = Params(seed=12, task="hold", control_delay_ms=2)
    env.reset(params)
    with pytest.raises(ValueError):
        env.step([0, np.nan])
    _, _, _, first = env.step([.1, -.1])
    _, _, _, second = env.step([0, 0])
    expected = first["requested_nm"] + [0, 0, .1, 0, 0, -.1]
    np.testing.assert_array_equal(first["applied_nm"], np.zeros(6))
    np.testing.assert_allclose(second["applied_nm"], expected)
    np.testing.assert_allclose(env.rig.d.ctrl[env.rig.axis], expected * env.rig.sign6)


def test_observation_delay_delivers_past_sample(env):
    params = Params(seed=12, task="hold", obs_delay_ms=2, accel_bias_m_s2=(1, 0, 0))
    initial = env.reset(params)
    assert initial[3] == 0.0
    delivered, _, _, _ = env.step([0, 0])
    direct = env.reset(replace(params, obs_delay_ms=0))
    np.testing.assert_array_equal(delivered, direct)


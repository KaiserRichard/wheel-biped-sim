"""MuJoCo wrapper around the unmodified accepted WBR C firmware (simulation only)."""

from collections import deque
import ctypes
from dataclasses import dataclass
from importlib.util import module_from_spec, spec_from_file_location
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
WBR = HERE.parents[2]
MODEL = HERE / "build/ablation_plant.xml"
LIBRARY = HERE / "build/libwbr_balance_ctrl.so"
spec = spec_from_file_location("upstream_wbr_fil", WBR / "firmware/tests/fil/run_fil.py")
fil = module_from_spec(spec)
spec.loader.exec_module(fil)


def prepare_model():
    tree = ET.parse(WBR / "models/assembly.xml")
    chassis = tree.find(".//body[@name='chassis']/inertial")
    del chassis.attrib["fullinertia"]
    chassis.attrib.update({
        "mass": "3.3629954715040937",
        "pos": "-0.011641550474275991 1.5332899978764999e-07 0.034470744322891697",
        "diaginertia": "0.020386408451024282 0.015191171578182349 0.0071459724566897299",
        "quat": "0.49476081021077639 0.49489640282718039 -0.50505156256454575 0.50518532272761685",
    })
    for name in ("left_wheel", "right_wheel"):
        tree.find(f".//joint[@name='{name}']").set("damping", "0.041004614913625399")
    for name in ("floor", "left_wheel_collision", "right_wheel_collision"):
        tree.find(f".//geom[@name='{name}']").attrib.update({
            "friction": "0.37884506146961616 0.0050000000000000001 0.0001",
            "solref": "0.0080000000000000002 1",
            "solimp": "0.94999999999999996 0.98999999999999999 0.001 0.5 2",
        })
    tree.find("./sensor/gyro").set("name", "torso_gyro")
    tree.find("./sensor/accelerometer").set("name", "torso_acc")
    MODEL.parent.mkdir(exist_ok=True)
    tree.write(MODEL, encoding="utf-8")

DT = fil.DT
CONTROL_DT = 2 * DT
RESIDUAL_CAP_NM = 0.25
PUSH_START_S = 2.0
PUSH_DURATION_S = 0.1
PUSH_LEVELS_N = (30, 60, 90)
TASKS = ("hold", "push", "step")
WHEEL = np.array([2, 5])
LEG = np.array([0, 1, 3, 4])
OBS_FIELDS = ("gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s", "accel_x_m_s2", "accel_y_m_s2",
              "accel_z_m_s2", "angle_LF_rad", "angle_LR_rad", "angle_LW_rad", "angle_RF_rad",
              "angle_RR_rad", "angle_RW_rad", "rate_LF_rad_s", "rate_LR_rad_s", "rate_LW_rad_s",
              "rate_RF_rad_s", "rate_RR_rad_s", "rate_RW_rad_s", "target_v_m_s")


@dataclass(frozen=True)
class Params:
    seed: int
    task: str
    pitch0_deg: float = 0.0
    direction: int = 1
    push_n: float = 30.0
    mass_kg: float | None = None
    chassis_inertia_scale: float = 1.0
    wheel_damping: float | None = None
    leg_damping_scale: float = 1.0
    leg_coulomb_nm: float = 0.0
    wheel_coulomb_nm: float = 0.0
    hip_strength: float = 1.0
    wheel_strength: float = 1.0
    hip_sat_scale: float = 1.0
    wheel_sat_scale: float = 1.0
    control_delay_ms: int = 0
    obs_delay_ms: int = 0
    gyro_noise_rad_s: float = 0.0
    accel_noise_m_s2: float = 0.0
    gyro_bias_rad_s: tuple = (0.0, 0.0, 0.0)
    accel_bias_m_s2: tuple = (0.0, 0.0, 0.0)
    floor_mu: float | None = None


def motor_command(request, residual, strength, limits, enabled):
    """Pure torque-mapping step in firmware axis order, before transport."""
    if not enabled:
        return np.zeros(6)
    corrected = np.array(request, dtype=np.float64, copy=True)
    corrected[WHEEL] += np.clip(residual, -RESIDUAL_CAP_NM, RESIDUAL_CAP_NM)
    return np.clip(corrected * strength, -limits, limits)


def delayed(fifo, sample):
    fifo.append(sample)
    return fifo.popleft()


class AblationEnv:
    """Reuse per process; initialize a new firmware state and RNG at every reset."""

    def __init__(self):
        self.lib = fil.load_library(LIBRARY)
        self.rig = fil.RobotRig(MODEL, chassis_com_x_m=fil.NOMINAL_CAD_CHASSIS_COM_X_M)
        model = self.rig.m
        self.nominal_mass = self.rig.total_mass
        self.chassis = model.body("chassis").id
        self.geom_ids = [self.rig.floor_id, *sorted(self.rig.wheel_geoms)]
        self.wheel_dofs = np.asarray(self.rig.vidx)[WHEEL]
        self.leg_dofs = np.asarray([self.rig.jv[side][name] for side in "LR"
                                    for name in ("hip_front", "hip_rear", "knee_front", "knee_rear")])
        self.original = {field: getattr(model, field).copy() for field in (
            "body_mass", "body_inertia", "dof_damping", "dof_frictionloss", "geom_friction")}
        self.limits = model.actuator_ctrlrange[self.rig.axis, 1].copy()
        self.done = True

    def reset(self, params):
        """Load a Params or dict; return the initial float64 policy observation."""
        self.params = p = params if isinstance(params, Params) else Params(**params)
        if p.task not in TASKS or p.direction not in (-1, 1) or min(p.control_delay_ms, p.obs_delay_ms) < 0:
            raise ValueError("invalid task, direction or delay")
        rig = self.rig
        model, data = rig.m, rig.d
        for field, values in self.original.items():
            getattr(model, field)[:] = values
        if p.mass_kg is not None or p.chassis_inertia_scale != 1.0:
            base_mass = model.body_mass[self.chassis]
            delta = 0.0 if p.mass_kg is None else p.mass_kg - self.nominal_mass
            model.body_mass[self.chassis] += delta
            model.body_inertia[self.chassis] *= p.chassis_inertia_scale * (base_mass + delta) / base_mass
        if p.wheel_damping is not None:
            model.dof_damping[self.wheel_dofs] = p.wheel_damping
        model.dof_damping[self.leg_dofs] *= p.leg_damping_scale
        model.dof_frictionloss[self.leg_dofs] += p.leg_coulomb_nm
        model.dof_frictionloss[self.wheel_dofs] += p.wheel_coulomb_nm
        if p.floor_mu is not None:
            model.geom_friction[self.geom_ids, 0] = p.floor_mu
        mujoco.mj_setConst(model, data)
        rig.reset_standing()
        if p.pitch0_deg:
            angle = math.radians(p.pitch0_deg)
            cosine, sine = math.cos(angle), math.sin(angle)
            rotation = np.array([[cosine, 0.0, sine], [0.0, 1.0, 0.0], [-sine, 0.0, cosine]])
            axle = data.xpos[list(rig.wheel.values())].mean(axis=0)
            data.qpos[:3] = axle + rotation @ (data.qpos[:3] - axle)
            data.qpos[3:7] = [math.cos(angle / 2), 0.0, math.sin(angle / 2), 0.0]
            mujoco.mj_forward(model, data)

        self.tick = 0
        self.done = False
        self.rng = np.random.default_rng(p.seed)
        self.state = ctypes.create_string_buffer(self.lib.balance_ctrl_state_size())
        self.lib.balance_ctrl_fil_init(self.state, self.nominal_mass, fil.LEG_REF_M, fil.RADIO_LOSS_BRAKE_BALANCE)
        self.cgyro, self.cacc = ((ctypes.c_double * 3)() for _ in range(2))
        self.cang, self.crate = ((ctypes.c_double * 6)() for _ in range(2))
        self.out, self.diag, self.drive_diag = ((ctypes.c_float * size)() for size in (6, 10, 4))
        angles, rates = rig.read_encoders()
        self.cang[:], self.crate[:] = angles, rates
        acc0 = data.xmat[self.chassis].reshape(3, 3).T @ np.array([0.0, 0.0, fil.GRAVITY])
        self.cacc[:] = acc0
        for tick in range(-120, 0):
            self.lib.balance_ctrl_fil_imu_1khz(self.state, tick, self.cgyro, self.cacc)
        self.mode = self.lib.balance_ctrl_fil_arm_and_handoff(self.state, 10000, -10, self.cang, self.crate)
        if self.mode != fil.SAFETY_STATE_BALANCING:
            raise RuntimeError(f"FIL handoff failed: state={self.mode}")
        self.obs_fifo = deque([(np.zeros(3), acc0, angles, rates)] * p.obs_delay_ms)
        self.cmd_fifo = deque([np.zeros(6)] * p.control_delay_ms)
        self.strength = np.full(6, p.hip_strength)
        self.strength[WHEEL] = p.wheel_strength
        self.caps = self.limits * p.hip_sat_scale
        self.caps[WHEEL] = self.limits[WHEEL] * p.wheel_sat_scale
        self.request = np.zeros(6)
        self.applied = np.zeros(6)
        self.origin_x = float(data.qpos[0])
        self.deadline = round((5.0 if p.task == "push" else 6.0) / DT)
        self._acquire()
        return self._observation()

    def _command(self):
        if self.params.task == "step":
            return tuple(self.params.direction * value for value in fil.g2_speed_profile(self.tick * DT))
        return 0.0, 0.0, 0.0

    def _acquire(self):
        rig, p = self.rig, self.params
        self.pushing = (p.task == "push" and p.push_n > 0 and
                        round(PUSH_START_S / DT) <= self.tick < round((PUSH_START_S + PUSH_DURATION_S) / DT))
        rig.d.xfrc_applied[self.chassis, 0] = p.direction * p.push_n if self.pushing else 0.0
        mujoco.mj_forward(rig.m, rig.d)
        gyro, acc = rig.read_imu()
        if p.gyro_noise_rad_s or p.accel_noise_m_s2:
            gyro += self.rng.normal(0.0, p.gyro_noise_rad_s, 3)
            acc += self.rng.normal(0.0, p.accel_noise_m_s2, 3)
        gyro += p.gyro_bias_rad_s
        acc += p.accel_bias_m_s2
        self.sample = delayed(self.obs_fifo, (gyro, acc, *rig.read_encoders()))

    def _observation(self):
        return np.concatenate((*self.sample, [self._command()[0]]))

    def step(self, action_residual):
        """Advance one control period; return (observation, terminated, truncated, info)."""
        if self.done:
            raise RuntimeError("reset before stepping a completed episode")
        action = np.asarray(action_residual, dtype=float)
        if action.shape != (2,) or not np.isfinite(action).all():
            raise ValueError("expected two finite wheel residual torques (N m)")
        rig = self.rig
        target, accel, jerk = self._command()
        samples = []
        failed = False
        for substep in range(2):
            gyro, acc, angles, rates = self.sample
            self.cgyro[:], self.cacc[:] = gyro, acc
            self.lib.balance_ctrl_fil_imu_1khz(self.state, self.tick, self.cgyro, self.cacc)
            if substep == 0:
                self.cang[:], self.crate[:] = angles, rates
                self.mode = self.lib.balance_ctrl_fil_step_500hz_ex(
                    self.state, 20000 + self.tick * 1000, self.tick, self.cang, self.crate,
                    target, 0.0, accel, jerk, 0, 0, int(self.pushing), self.out, self.diag, self.drive_diag)
                self.request = np.array(self.out, dtype=float)
                correction = action if self.mode == fil.SAFETY_STATE_BALANCING else np.zeros(2)
                self.issued = motor_command(self.request, correction, self.strength, self.caps, bool(self.diag[9]))
                if not self.diag[9]:
                    self.cmd_fifo = deque([np.zeros(6)] * self.params.control_delay_ms)
            self.applied = delayed(self.cmd_fifo, self.issued)
            rig.d.ctrl[rig.axis] = rig.sign6 * self.applied
            mujoco.mj_step(rig.m, rig.d)
            if rig.d.warning.number.any():
                raise RuntimeError(f"MuJoCo numerical warning at tick {self.tick}")
            pitch, roll, _, hit = rig.chassis_metrics()
            speed, _, _ = rig.motion_metrics()
            samples.append((self.tick * DT, pitch, roll, speed, target, float(rig.d.qpos[0]) - self.origin_x))
            self.tick += 1
            failed = hit or abs(pitch) > 45.0 or abs(roll) > 45.0 or self.mode not in (3, 4, 5)
            if failed or self.tick >= self.deadline:
                break
            self._acquire()
        self.done = failed or self.tick >= self.deadline
        obs = self._observation()
        info = {"time_s": self.tick * DT, "samples": samples, "firmware_state": self.mode,
                "truth_pitch_deg": pitch, "truth_roll_deg": roll, "truth_speed_m_s": speed,
                "body_contact": hit, "requested_nm": self.request.copy(), "applied_nm": self.applied.copy()}
        return obs, failed, self.done and not failed, info

# Communication impairments in simulation

Compare ideal delivery, independent and burst losses, jitter, and a scripted outage with best-effort and retry delivery. The public MuJoCo plant runs the existing firmware controller; pilot commands and telemetry are tracked separately.

**Portable replay (E2 [COMPUTED]):** 216 episodes across 18 conditions and zero falls [COMPUTED]. In the higher-loss burst condition, retries reduced final pilot loss from 5.051% to 0.000% [FROM FILE: `expected_metrics.md`], but the command-age p99 stayed at 61.67 ms [FROM FILE: `expected_metrics.md`]. The gate checks loss calibration, the complete [reference tables](expected_metrics.md), ideal stability, telemetry isolation and the outage control. [Age distribution](demo/age_cdf.png) · [Condition comparison](demo/metrics_by_condition.png) · [Simulated burst replay](demo/burst_run.mp4).

**Run** from this directory with Python, NumPy, MuJoCo 3.3.7 [FROM FILE: `../../../README.md`], pytest, a host C build toolchain and FFmpeg:

```bash
cmake -S ../../../firmware -B build/firmware -DCMAKE_BUILD_TYPE=Release
cmake --build build/firmware --target wbr_balance_ctrl -j 4
python -B -m pytest -q -p no:cacheprovider test_channel.py
python -B campaign.py --jobs 6
python -B check_gates.py --summarize
python -B check_gates.py
```

The parallelism options are examples [ASSUMED]. To regenerate the gallery media with Matplotlib, Pillow, DejaVu Sans and offscreen EGL: `MPLCONFIGDIR="$PWD/build/matplotlib" MUJOCO_GL=egl python -B make_demo.py`.

**Limitation:** This synthetic model does not validate a physical link, protocol, receiver, bandwidth, range, or stop behavior.

The [repository notice](../../../NOTICE.md) covers the reused model and firmware.

3D CAD replay (kinematic replay of the logged states, not a CAD physics run): `demo/hero_3d.png`, `demo/outage_3d.mp4`.

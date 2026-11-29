# Domain-randomization ablation

Measure the unchanged classical controller on paired hold, push, and speed-step episodes as simulated perturbations are added cumulatively. This is an evaluation, not a trained policy. The model is generated from the public primitive assembly with a numerical overlay for the original chassis inertia, wheel damping, and contact calibration; it uses no mesh or private file.

**Portable replay (E2 [COMPUTED]):** 984 episodes across 7 stages, with 24 paired draws per task and push level [COMPUTED]. The frozen evaluation-only panels had 72/72 nominal and 58/72 mismatch successes [COMPUTED]. All 6 FIL checks matched at their printed precision; both matrix push references matched with 0° maximum error [COMPUTED]. The gate pins the ordered parameter sets, historical FIL summary digest, and push reference scalars in [`check_gates.py`](check_gates.py). [Ablation figure](robustness_vs_stage.png) · [Paired replay clip](nominal_vs_worst.mp4).

**Run** from this directory with Python, NumPy, MuJoCo 3.3.7 [FROM FILE: `../../../README.md`], pytest and a host C build toolchain:

```bash
cmake -S ../../../firmware -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target wbr_balance_ctrl -j 4
python -B run_ablation.py prepare
python -B -m pytest -q -p no:cacheprovider test_harness.py
python -B run_ablation.py replay > evidence/fil_replay.log
python -B run_ablation.py sweep --jobs 6
python -B check_gates.py
```

The parallelism options are examples [ASSUMED]. `MPLCONFIGDIR="$PWD/build/matplotlib" python -B make_demo.py` regenerates both media files with Matplotlib and FFmpeg. Keep the frozen sets out of training, normalization, tuning, and model selection.

**Limitation:** Synthetic plant, sensor, actuator and uncertainty models do not establish hardware robustness or failure probability.

The [repository notice](../../../NOTICE.md) covers the reused model and firmware.

3D CAD replay (kinematic replay of the logged states, not a CAD physics run): `demo/hero_3d.png`, `demo/nominal_vs_worst_3d.mp4`.

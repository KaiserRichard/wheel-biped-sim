# Firmware command timing

![Calculated command ages at a staggered schedule playhead](figures/firmware-timing.svg)

**CALCULATED:** The figure shows the commands held by each motor at the playhead for `4 ms` extra transport [ASSUMED]. Open the [offline viewer](../../studies/timing_viz/timing_viz.html) locally to change the schedule, transport delay, or playhead. Command age is the time since the currently applied command was computed; it does not include motor response. This is schedule arithmetic, not a stability or hardware result.

The schedule checker covers `4,158` frame/apply instants and `23,058` held-age values [COMPUTED]. The timing rules come from the wheel-biped simulation studies; this viewer and the calculation are distributed under the [repository license](../../LICENSE).

```sh
python -B studies/timing_viz/check_gates.py
python -B studies/timing_viz/check_gates.py --write-demo
```

This release verifies timing arithmetic and the static figure. Browser interaction and desktop/mobile layout are not verified in this release. With an existing Chromium executable, run `python -B studies/timing_viz/check_gates.py --browser "$(command -v chromium)"` in a scratch checkout.

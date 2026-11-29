# Robot Control Links: A Telecommunications Simulation

[![Play the animation: packet age and simulated balance pitch](tel_lab/media/video_preview.png)](tel_lab/media/aoi_balance.mp4)

[Watch the MP4](tel_lab/media/aoi_balance.mp4) · [CAN load](tel_lab/media/can_load.svg) · [Packet age](tel_lab/media/aoi_balance.svg) · [Balance boundary](tel_lab/media/balance_boundary.svg) · [Radio stop delay](tel_lab/media/radio_estop.svg)

**Simulation only.** This study asks how much traffic fits on a robot bus, how stale a controller's data becomes when packets are dropped, and how often a held radio stop command misses a delivery deadline. There were no hardware or radio measurements.

- **CAN:** On each wheel-biped bus, the worst-case wire budget drops from 40.5% to 16.8% with CAN-FD [COMPUTED]. OpenArm's command-and-reply schedule fits on CAN-FD in the model, but adding a status poll per joint exceeds capacity even without counting extra replies.
- **Balance:** At the same average packet-loss rate, bursts can leave the controller with older data than independent drops do. The linear balance replay shows failures under burst loss at delays that pass with independent loss. The boundary is a finite simulation result, not a robot operating limit.
- **Radio:** A free-space power budget and a packet deadline answer different questions. A strong calculated signal does not rule out long outages, and delivery of a stop command is not the same as coming to a stop.

The [study report](STUDY_DETAILS.md) has the methods, source assumptions, gate results, and archive comparison. The [machine-readable results](tel_lab/results.json) include per-message response bounds and the full balance grid.

## Replay

Use Python with NumPy, SciPy, Matplotlib and pytest, plus FFmpeg and ffprobe. The commands below use the existing environments. The read-only reference trees default to `~/wheel-biped-sim` and `~/openarm-handbook-clean`; override them with `WBR_ROOT` or `OPENARM_ROOT` if needed.

```sh
PYTHONDONTWRITEBYTECODE=1 MPLCONFIGDIR="$PWD/tel_lab/.mplconfig" python -m tel_lab.run_study
PYTHONDONTWRITEBYTECODE=1 python -m pytest -q -p no:cacheprovider tel_lab/tests
PYTHONDONTWRITEBYTECODE=1 python -m tel_lab.check_gates
```

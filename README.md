# Wheel-biped simulation

A wheel-legged biped robot built three ways before any motor turns: **MuJoCo** physics, a **MATLAB Simscape Multibody** model, and the robot's own **KiCad 9 electronics**. Two five-bar legs each end in a driven wheel; the robot balances like an inverted pendulum, drives, turns, changes height and jumps.

![CAD robot at an assumed 8.5 kg clearing an 8 cm obstacle in MuJoCo](media/preview-obstacle.gif)

*Simulation only: the CAD robot at an assumed 8.5 kg clearing an 8 cm obstacle in MuJoCo.*

This project builds on Trần Nguyên Bình's [DM-jump](https://github.com/nguyenbinh-shark/DM-jump) (MIT) and [dmBots/wheel-legged](https://github.com/dmBots/wheel-legged) (MIT). It is a personal refactor and extension: the concept and scenarios come from that work, and the code here was rewritten and reorganized. CAD meshes are not included. AI coding tools were used heavily in building it; the author reviewed and is responsible for all content. See [NOTICE.md](NOTICE.md).

## Simulation

Click any clip for the full MP4. All clips are played back from simulation runs, not footage of a real robot.

<table>
<tr>
<td align="center"><a href="media/m14-simscape-replay.mp4"><img src="media/preview/m14-simscape-replay.gif" width="260" alt="Simscape Multibody replay of the 16 s mission"></a><br>Simscape Multibody: full 16 s mission</td>
<td align="center"><a href="media/ppo-vs-lqr.mp4"><img src="media/preview/ppo-vs-lqr.gif" width="260" alt="PPO policy against LQR recovering from a 40 degree tilt"></a><br>PPO vs LQR: recovery from a 40° tilt</td>
<td align="center"><a href="media/cad-model-turntable.mp4"><img src="media/preview/cad-model-turntable.gif" width="260" alt="CAD model turning on the spot"></a><br>CAD model in MuJoCo</td>
</tr>
<tr>
<td align="center"><a href="media/cad-stand.mp4"><img src="media/preview/cad-stand.gif" width="260" alt="Stand with a push"></a><br>Stand and reject a push</td>
<td align="center"><a href="media/cad-drive.mp4"><img src="media/preview/cad-drive.gif" width="260" alt="Drive"></a><br>Drive</td>
<td align="center"><a href="media/cad-turn.mp4"><img src="media/preview/cad-turn.gif" width="260" alt="Turn"></a><br>Turn</td>
</tr>
<tr>
<td align="center"><a href="media/cad-leg-height.mp4"><img src="media/preview/cad-leg-height.gif" width="260" alt="Leg height"></a><br>Change leg height</td>
<td align="center"><a href="media/cad-jump.mp4"><img src="media/preview/cad-jump.gif" width="260" alt="Jump"></a><br>Jump</td>
<td align="center"><a href="media/cad-obstacle.mp4"><img src="media/preview/cad-obstacle.gif" width="260" alt="8 cm obstacle"></a><br>Clear an 8 cm obstacle</td>
</tr>
<tr>
<td align="center"><a href="media/mass-8.5kg-one-sided-ramp.mp4"><img src="media/preview/mass-8.5kg-one-sided-ramp.gif" width="260" alt="8.5 kg, one-sided ramp"></a><br>8.5 kg: one-sided ramp</td>
<td align="center"><a href="media/mass-8.5kg-drop.mp4"><img src="media/preview/mass-8.5kg-drop.gif" width="260" alt="8.5 kg, 0.245 m drop"></a><br>8.5 kg: 0.245 m drop</td>
<td align="center"><a href="media/cad-obstacle-2ms-falls.mp4"><img src="media/preview/cad-obstacle-2ms-falls.gif" width="260" alt="2 ms delay: falls"></a><br>2 ms extra delay: the first controller falls</td>
</tr>
<tr>
<td align="center"><a href="media/figure-8-path-tracking.mp4"><img src="media/preview/figure-8-path-tracking.gif" width="260" alt="Figure-8 path tracking at 0.4 m/s with the C firmware in the loop"></a><br>Firmware in the loop: <a href="docs/studies/figure-8-path-tracking.md">figure-8 path tracking</a></td>
<td align="center"><a href="media/lateral-push-low-friction.mp4"><img src="media/preview/lateral-push-low-friction.gif" width="260" alt="30 N sideways push on friction 0.25, earlier and current firmware side by side"></a><br>Firmware in the loop: <a href="docs/studies/lateral-push-low-friction.md">30 N push on a slippery floor</a></td>
<td></td>
</tr>
<tr>
<td align="center"><a href="docs/studies/push-window.md"><img src="docs/studies/figures/push-window-peak-pitch.svg" width="260" alt="Peak pitch after a 30 N standing push in 64 cases: worst 9.33 degrees before, 1.35 degrees with the push window"></a><br>Firmware in the loop: <a href="docs/studies/push-window.md">push window, worst pitch 9.3° → 1.4°</a></td>
<td align="center"><a href="docs/studies/grip-aware-braking.md"><img src="docs/studies/figures/grip-aware-braking-falls.svg" width="260" alt="Commanded-brake falls by floor friction: 37 of 96 before, 0 of 96 with grip-aware braking when grip is known"></a><br>Firmware in the loop: <a href="docs/studies/grip-aware-braking.md">grip-aware braking, falls 37/96 → 0/96</a></td>
<td></td>
</tr>
</table>

The full clip list, the MATLAB figures and the control story are in [docs/DETAILS.md](docs/DETAILS.md).

## Electronics

Three boards designed in KiCad 9 for a 6S battery (18.0–25.2 V). Design only: not fabricated or powered. Sources, schematic PDFs and check reports: [hardware/](hardware/README.md).

<table>
<tr>
<th>6S power and monitor board</th>
<th>STM32H723 control board</th>
<th>Motor power board</th>
</tr>
<tr>
<td align="center"><a href="media/hardware/power-board-perspective.png"><img src="media/hardware/power-board-perspective.png" width="260" alt="3D render of the 6S power and monitor board"></a></td>
<td align="center"><a href="media/hardware/control-board-perspective.png"><img src="media/hardware/control-board-perspective.png" width="260" alt="3D render of the STM32H723 control board"></a></td>
<td align="center"><a href="hardware/motor-power-board/motor_power_3d.png"><img src="hardware/motor-power-board/motor_power_3d.png" width="260" alt="3D view of the motor power board"></a></td>
</tr>
<tr>
<td align="center"><a href="media/hardware/power-board-top.png"><img src="media/hardware/power-board-top.png" width="260" alt="Top view of the 6S power and monitor board"></a></td>
<td align="center"><a href="media/hardware/control-board-top.png"><img src="media/hardware/control-board-top.png" width="260" alt="Top view of the STM32H723 control board"></a></td>
<td align="center"><a href="hardware/motor-power-board/motor_power_top.png"><img src="hardware/motor-power-board/motor_power_top.png" width="260" alt="Top view of the motor power board"></a></td>
</tr>
<tr>
<td>Input protection, 5 V buck rails for the Raspberry Pi and auxiliary loads, power monitoring and e-stop status. KiCad 9, ERC/DRC clean.</td>
<td>MCU with three CAN buses to the joint and wheel motors, USB to the Pi and an IMU sensor on SPI. KiCad 9, ERC/DRC clean.</td>
<td>Contactors, precharge, brake chopper and safety latch for the motor bus. KiCad 9, rev 2 schematic ERC clean; views are of the earlier layout.</td>
</tr>
</table>

Renders show archived layouts; the newest power and control revisions are listed in [hardware/README.md](hardware/README.md).

Pin review (29 Nov): the 6S power board passed a pin-by-pin symbol check, and the controller CAN connector pinout was corrected (pin 4 is +5 V). New renders: [top](media/hardware/power-board-rev3/pcb-top.png), [bottom](media/hardware/power-board-rev3/pcb-bottom.png), [3D](media/hardware/power-board-rev3/pcb-3d.png). Details in [hardware/README.md](hardware/README.md#pin-review-29-nov-2026-design-only).

<table>
<tr><th>Control board (rev 3)</th><th>Motor power board (rev 3, routed; K4 drill map pending)</th></tr>
<tr><td align="center"><a href="media/hardware/control-board-rev3/pcb-3d.png"><img src="media/hardware/control-board-rev3/pcb-3d.png" width="320" alt="3D render of the control board, revision 3"></a></td><td align="center"><a href="media/hardware/motor-power-board-rev3/pcb-3d.png"><img src="media/hardware/motor-power-board-rev3/pcb-3d.png" width="320" alt="3D render of the routed motor power board, revision 3"></a></td></tr>
</table>

## What's inside

| Area | What it is | Read more |
| --- | --- | --- |
| MuJoCo model | Five-bar kinematics, controller and scenarios with a CPU parity test | [docs/PROJECT.md](docs/PROJECT.md) |
| Simscape model | Multibody robot with contact, six drives on a battery bus and sensor models; 16 s mission, reproducible | [docs/studio/m14-delay-robustness.md](docs/studio/m14-delay-robustness.md) |
| Control and estimation | Delay-aware LQR, gyro-bias estimator, wheel-loss feedforward, safe stop, optional PPO helper | [docs/evidence/README.md](docs/evidence/README.md) |
| Firmware | Portable C firmware with host tests and firmware-in-the-loop runs against MuJoCo | [firmware/README.md](firmware/README.md) |
| Electronics | KiCad 9 sources, schematic PDFs, ERC/DRC reports, BOM | [hardware/README.md](hardware/README.md) |
| Log tools | One telemetry format for simulation and hardware; synthetic log import and identification rehearsal | [docs/studies/log-format.md](docs/studies/log-format.md), [analyses/logsysid](analyses/logsysid/README.md) |
| Perception and SLAM | Dataset-free perception scripts and an RGB-D SLAM launch kit | [perception/README.md](perception/README.md), [slam/README.md](slam/README.md) |
| Studies | Sensitivity, contact, timestep and sim-to-real studies | [docs/studies/](docs/studies/), [sim-to-real checklist](docs/sim-to-real/sim-to-real-checklist.md) |

> **Note on delay numbers.** Delay numbers on this page come from different controllers, masses and pass tests, and most count *total* command transport; the delay-aware studies (`studies/delay_aware_v*`) use *extra* delay on top of the firmware schedule, so the numbers are not directly comparable.

## Quick start

Use Python with NumPy, SciPy, MuJoCo 3.3.7, and pytest. These commands were run on CPU:

```bash
export PYTHONDONTWRITEBYTECODE=1
python check.py
python -m pytest -q -p no:cacheprovider
python models/generate.py
python scripts/stand.py --seed 0
```

More commands (log tools, log import rehearsal, project layout) are in [docs/DETAILS.md](docs/DETAILS.md).

## Status

Everything here is simulation or design: no board has been built and no motor has been powered. Results and limits, including the failures: [docs/RESULTS.md](docs/RESULTS.md).

## CAD model

<table><tr><td align="center"><a href="models/wbr_cad/README.md"><img src="models/wbr_cad/wbr_cad_hero.png" alt="WBR CAD model in MuJoCo"></a><br>The robot's own CAD design as an articulated MuJoCo model: two closed five-bar legs, 11 meshes.</td></tr></table>

Interactive 3D view of the full CAD assembly (rotate and inspect each part in the browser): [Wheel-Biped Robot on Tnkr](https://tnkr.ai/projects/central-docs/283158b2-2fb7-475d-be9a-ff1e3a50238b).

## Physical AI: Communication impairments

<table><tr><td align="center"><a href="studies/physical_ai/comms_impair/demo/outage_3d.mp4"><img src="studies/physical_ai/comms_impair/demo/hero_3d.png" alt="Pilot command age distributions"></a><br>How simulated packet loss, jitter and retries change pilot command age.</td></tr></table>

## Telecommunications: control links

<table><tr><td align="center"><a href="studies/telecom_links/tel_lab/media/aoi_balance.mp4"><img src="studies/telecom_links/tel_lab/media/video_preview.png" alt="Packet age under burst loss next to the simulated balance pitch"></a><br>CAN vs CAN-FD bus load, age of information under burst loss, and radio stop-command deadlines (<a href="studies/telecom_links/README.md">study</a>).</td></tr></table>

## Physical AI: Domain-randomization ablation

<table><tr><td align="center"><a href="studies/physical_ai/dr_ablation/demo/nominal_vs_worst_3d.mp4"><img src="studies/physical_ai/dr_ablation/demo/hero_3d.png" alt="Simulated controller robustness by perturbation stage"></a><br>How cumulative perturbations affect the unchanged simulated balance controller.</td></tr></table>

## Simulink / Simscape models

Grouped overviews of the studio models (simulation only). Each folder also has controller, estimator or drive, and mechanics close-ups. Wiring was checked by update diagnostics, an algebraic-loop query and a smoke simulation before publishing.

<table>
<tr><td><b>M12</b><br>Switched-drive FOC model</td><td><a href="media/figures/simulink/M12/M12_overview.png"><img src="media/figures/simulink/M12/M12_overview.png" width="560"></a></td></tr>
<tr><td><b>M13</b><br>Full robot with estimator loop</td><td><a href="media/figures/simulink/M13/M13_overview.png"><img src="media/figures/simulink/M13/M13_overview.png" width="560"></a></td></tr>
<tr><td><b>M14</b><br>R2 nominal mission</td><td><a href="media/figures/simulink/M14/M14_overview.png"><img src="media/figures/simulink/M14/M14_overview.png" width="560"></a></td></tr>
<tr><td><b>M15</b><br>5.1 kg mass check</td><td><a href="media/figures/simulink/M15/M15_overview.png"><img src="media/figures/simulink/M15/M15_overview.png" width="560"></a></td></tr>
<tr><td><b>M16</b><br>Nominal H1 model</td><td><a href="media/figures/simulink/M16/M16_overview.png"><img src="media/figures/simulink/M16/M16_overview.png" width="560"></a></td></tr>
</table>

# Control-Link Telecommunications

**Simulation only.** This replay separates three questions: how much time frames occupy on the wire, how old a held sample becomes, and how long it takes for a repeated radio command to arrive. It uses no devices, network, or native-tool runner. `[COMPUTED]` denotes this run; `[FROM FILE: …]` denotes an archived value or declared input. Bracketed provenance on a table row applies to all numeric cells unless individually tagged.

## CAN and CAN-FD

**Traffic.** WBR uses three motor axes on each active leg bus, at 500 Hz with the command and feedback IDs in the rev4 map [FROM FILE: `wheel-biped-sim/firmware/can_map/REV4_CAN_MAPPING.md`]. One feedback frame per command is the source's modeling assumption [FROM FILE: `wheel-biped-sim/firmware/can_map/REV4_CAN_MAPPING.md`]. The OpenArm case uses seven joints without the gripper and the archive's 1 kHz design cadence [FROM FILE: `openarm-handbook-clean/experiments/OA06/config.json`, `openarm-handbook-clean/docs/releases/OA06/producer/docs/oa06-can-load.md`]. This is not the documented 750 Hz ROS controller configuration [FROM FILE: `openarm-handbook-clean/docs/releases/OA06/producer/docs/oa06-can-load.md`]. The base case offers one command and one reply per joint per period; the polling sensitivity adds a status poll per joint, still only one reply in total per joint. Reply cadence and reply bit-rate switching (BRS) are not verified [FROM FILE: `openarm-handbook-clean/docs/releases/OA06/producer/docs/oa06-can-load.md`]. Neither case is a deployed schedule.

**Frame accounting.** Both use base identifiers and eight data bytes; modeled rates are 1 Mbit/s classical and 1/5 Mbit/s nominal/data for ISO CAN-FD [FROM FILE: `tel_lab/protocol.py`, `tel_lab/run_study.py`]. Include arbitration, CRC, ACK, end-of-frame and intermission. For classical CAN, dynamically stuff through CRC and compute the CRC for the representative payload. For FD, dynamically stuff through the data field; include the ISO stuff count/parity and fixed CRC stuff bits even at the zero-dynamic-stuff floor. Assign BRS and CRC delimiter jointly to one bit-equivalent per phase. The worst bound allows a carry-in run at the phase boundary; it need not be attainable. “Typical” means a deterministic fixture using sequential payload bytes, not a measured mean. Both bounds exclude errors, retries, host/drive latency and other traffic.

| Frame | No dynamic stuff | Typical, ID `0x001` | Conservative worst | Provenance |
| --- | ---: | ---: | ---: | --- |
| Classical: wire bits / airtime | 111 / 111 us | 122 / 122 us | 135 / 135 us | [COMPUTED] |
| ISO FD: nominal + data bits / total / airtime | 29 + 97 / 126 / 48.4 us | 31 + 106 / 137 / 52.2 us | 33 + 115 / 148 / 56.0 us | [COMPUTED] |

| Schedule | Classical typical / worst | FD typical / worst | Largest worst-case response, classical / FD | Provenance |
| --- | ---: | ---: | ---: | --- |
| WBR left | 36.50% / 40.50% | 15.51% / 16.80% | 0.810 / 0.336 ms | [COMPUTED] |
| WBR right | 36.75% / 40.50% | 15.36% / 16.80% | 0.810 / 0.336 ms | [COMPUTED] |
| OpenArm, joint-only command/reply | 171.0% / 189.0% | 71.98% / 78.40% | overloaded / 0.784 ms | [COMPUTED] |
| OA06 comparison, including gripper per split bus | 195.60% / 216.0% | 82.42% / 89.60% | overloaded / 0.896 ms | [COMPUTED] |
| OpenArm joints + status polls | 256.40% / 283.50% | 108.52% / 117.60% | overloaded / overloaded | [COMPUTED] |

**Per-message response.** Use nonpreemptive fixed-priority CAN analysis: a frame's response is its airtime plus the longest lower-priority blocking frame plus higher-priority interference. With a common period, deadline equal to that period, zero release jitter and total frame airtime within one period, the waiting-time recurrence counts at most one release per higher-priority stream. Bounds start at each message's bus release, not sample acquisition; command-to-reply turnaround is outside this model. For an overloaded offered set, no complete schedulability bound is issued (`null`), rather than claiming that every high-priority frame must miss. IDs and arrays below correspond in order; all exact records are in `tel_lab/results.json` under `can.rta`.

| Bus / method | Command IDs / reply IDs (ordered) | Worst response times (ms, same order) |
| --- | --- | --- |
| WBR either leg, classical | Left `0x001..0x003` / `0x011..0x013`; right `0x004..0x006` / `0x014..0x016` [FROM FILE: `wheel-biped-sim/firmware/can_map/REV4_CAN_MAPPING.md`] | 0.270, 0.405, 0.540, 0.675, 0.810, 0.810 [COMPUTED] |
| WBR either leg, FD | Same ID order | 0.112, 0.168, 0.224, 0.280, 0.336, 0.336 [COMPUTED] |
| OpenArm joint-only, FD | `0x001..0x007` / `0x011..0x017` [FROM FILE: `openarm-handbook-clean/docs/releases/OA06/producer/docs/oa06-can-load.md`] | 0.112, 0.168, 0.224, 0.280, 0.336, 0.392, 0.448, 0.504, 0.560, 0.616, 0.672, 0.728, 0.784, 0.784 [COMPUTED] |

**OpenArm cross-check.** The archived split-bus CSV at the same bit rates gives 47.6/52.6 us floor/bound and 76.16%/84.16% occupied [FROM FILE: `openarm-handbook-clean/experiments/OA06/raw.csv`]. Recomputing its own phase counts reproduces all four values [COMPUTED]. The revised ISO model gives 48.4/56.0 us and 77.44%/89.60% for the same frame count [COMPUTED]. The archived nominal budget of 29 equivalents already accounts for the tail and rate transitions in its airtime calculation [FROM FILE: `openarm-handbook-clean/models/comms/canfd_timing.py`, `openarm-handbook-clean/docs/releases/OA06/producer/docs/oa06-can-load.md`]. The archive's printed total adds a separate tail even though the airtime calculation does not use that extra term. The floor airtime difference is the four missing fast stuff-count/parity bits; at the bound the archive charges all dynamic stuffing at the fast rate and extends the stuffing calculation into CRC, while the revised budget splits insertions by phase and ends dynamic stuffing at the data boundary. This changes the bound by 3.4 us [COMPUTED]. Polling is described in the archive but excluded from its frozen command/reply CSV; adding it at the design cadence gives 101.64% at the FD floor before any additional replies [COMPUTED].

## Sample Age and Balance

**Age model.** AoI is current time minus the generation time of the newest delivered sample. For successful generations separated by `K` sample periods `P`, with independent bounded delivery jitter that preserves arrival order, renewal-reward averaging gives `mean = A + P E[K^2]/(2 E[K])`, `mean peak = A + P E[K]`, where `A` is mean arrival delay [COMPUTED]. With no drops this gives the sawtooth mean `A + P/2` [COMPUTED]. For independent losses of probability `p`, the gap is geometric with success probability `1-p`. For Gilbert–Elliott (GE), all good-state packets arrive and all bad-state packets drop; with probability `p_gb` a successful slot is followed by a geometric bad run before the next success. Set `p_bg = 1 / mean_bad_slots` and `p_gb = p p_bg / (1-p)` so the stationary bad fraction equals the independent loss rate [COMPUTED]. At a common loss rate the mean peak is the same; the mean age is larger with bursts because the long gaps occupy more time. Mean peak is the expected age just before an update, not the maximum; the theoretical maximum is unbounded at positive loss in these scenarios.

**Replay inputs.** CAN-like uses a 2 ms sampling period and 4 ms fixed service delay; radio-like uses 4 ms and 3 ms. Both add uniform jitter from 0 to 1 ms. GE bursts last 10 slots on average (20 ms for CAN-like and 40 ms for radio-like). Monte Carlo integrates every interarrival trapezoid and samples 1,000,000 offered slots per case with fixed seeds [FROM FILE: `tel_lab/run_study.py`, `tel_lab/aoi.py`]. These are synthetic grouped-link service delays; the CAN RTA above measures release-to-wire response only and is not a calibration of this AoI input.

| Link / loss | Independent mean / mean peak, analytical | Burst mean / mean peak, analytical | Independent / burst empirical peak p99 | Provenance |
| --- | ---: | ---: | ---: | --- |
| CAN-like / none | 5.500 / 6.500 ms | 5.500 / 6.500 ms | 6.990 / 6.990 ms | [COMPUTED] |
| CAN-like / 5% | 5.605 / 6.605 ms | 6.500 / 6.605 ms | 8.845 / 6.995 ms | [COMPUTED] |
| CAN-like / 20% | 6.000 / 7.000 ms | 9.500 / 7.000 ms | 10.934 / 24.773 ms | [COMPUTED] |
| Radio-like / 20% | 6.500 / 8.500 ms | 13.500 / 8.500 ms | 15.934 / 43.773 ms | [COMPUTED] |

At low burst loss, even a peak percentile can miss rare long runs; the CAN-like 5% row illustrates this, with a smaller burst p99 despite larger mean AoI [COMPUTED]. All analytical and Monte Carlo results are in `tel_lab/results.json` under `aoi.rows`.

**Phase and replay.** Load the WBR linearized plant and polynomial LQR schedule at 0.18 m leg height [FROM FILE: `tel_lab/balance.py`; model and controller: `wheel-biped-sim/models/design.json`, `wheel-biped-sim/wbr/dynamics/model.py`, `wheel-biped-sim/wbr/control/lqr.py`]. For the continuous return ratio `K(jωI − A)^−1 B`, the first common-delay limit among unity-magnitude eigenlocus crossings occurs at 148.36 rad/s, with 87.20° of phase available and a 10.26 ms constant delay margin [COMPUTED]. A pure delay loses `ω_c τ` radians at that crossing. Substituting the 20% CAN-like mean age gives 51.00° loss for independent drops versus 80.75° for GE, leaving 36.20° versus 6.45° [COMPUTED]. That substitution is an illustration, not a stability certificate: discrete control sees a time-varying held state, not a constant delay equal to the mean.

The time-domain plant uses exact zero-order-hold discretization at 2 ms; packets arriving between ticks wait until the next tick. Feedback holds the latest complete state vector without prediction. The fixture starts at 2° body pitch; after startup it adds 20°/s pitch-rate kicks every 0.4 s. The grid checks `abs(pitch) < 12°` over 4 s for seeds 11 through 26 inclusive [FROM FILE: `tel_lab/balance.py`, `tel_lab/run_study.py`]. The startup hold is initialized to the initial state. The pitch threshold marks a finite-horizon loss-of-balance proxy, not a simulated physical fall. Under 0–1 ms positive jitter, base delays of 6 and 7 ms effectively give the same 8 ms tick-quantized delay, while 8 ms base gives 10 ms at consumption [COMPUTED].

| Sampled loss scenario | 4 ms base | 6 ms base | 7 ms base | 8 ms base | Provenance |
| --- | ---: | ---: | ---: | ---: | --- |
| No loss, either model | 16/16 | 16/16 | 16/16 | 0/16 | [COMPUTED] |
| Independent, 20% | 16/16 | 16/16 | 16/16 | 0/16 | [COMPUTED] |
| GE, 5% | 16/16 | 15/16 | 15/16 | 0/16 | [COMPUTED] |
| GE, 10% | 16/16 | 16/16 | 16/16 | 0/16 | [COMPUTED] |
| GE, 20% | 16/16 | 6/16 | 6/16 | 0/16 | [COMPUTED] |

The clean grid brackets the transition at 7–8 ms base delay; at 20% GE, the all-pass to mixed-outcome transition is bracketed at 4–6 ms [COMPUTED]. The GE counts are nonmonotonic across seeds at intermediate loss rates; do not interpolate them into a probability or safe envelope. The archived S11 C packet guard predicts up to two consecutive 2 ms encoder misses, reduces host command authority on the third, and latches on the fourth or age above 10 ms. Its MuJoCo pass counts rose from 104/200 to 200/200 in the 3–6 ms command-transport cohort, and from 23/50 to 50/50 at 6–9 ms [FROM FILE: `wheel-biped-sim/docs/evidence/s11-packet-tolerance.md`]. S14 reports 9/20 mission passes at 10.5% encoder-group loss and 0/20 at 12.0 ms actuator residual delay [FROM FILE: `wheel-biped-sim/docs/evidence/s14-sensitivity-radio.md`]. These are consistent with loss and delay mattering, not a replication of those thresholds: the archive has separate channels and mission criteria, packet prediction, contact dynamics and fault logic absent from this grouped full-state linear replay. Radio loss in WBR affects host commands, not this feedback vector.

## Radio E-Stop Delivery

**RF budget.** The archive uses 2.4 GHz, +20 dBm transmit power, and an illustrative −108 dBm sensitivity [FROM FILE: `wheel-biped-sim/docs/studies/elrs-link-budget.md`]. For comparison, use zero net antenna/cable/polarization gain, numerically 0 dB [FROM FILE: `tel_lab/radio.py`]. Compute free-space path loss as `20 log10(4πd/λ)` and margin as received power minus sensitivity [COMPUTED]. Distances are scenarios, not operating ranges.

| Distance | Free-space loss | Received power | Margin | Provenance |
| ---: | ---: | ---: | ---: | --- |
| 1 m | 40.05 dB | −20.05 dBm | 87.95 dB | [COMPUTED] |
| 10 m | 60.05 dB | −40.05 dBm | 67.95 dB | [COMPUTED] |
| 25 m | 68.01 dB | −48.01 dBm | 59.99 dB | [COMPUTED] |
| 100 m | 80.05 dB | −60.05 dBm | 47.95 dB | [COMPUTED] |
| 200 m | 86.07 dB | −66.07 dBm | 41.93 dB | [COMPUTED] |

At 200 m the archive reports 42.8 dB free-space and 29.4 dB two-ray [FROM FILE: `wheel-biped-sim/docs/studies/elrs-link-budget.md`]. The zero-net-gain free-space comparison is 0.87 dB lower [COMPUTED]; the note does not give sufficient components to resolve the offset or reproduce its two-ray case. The RF table does not determine `p`: no link-level calibration relates signal margin to outage tails here.

**Delivery deadline.** Use the archived 150 ms watchdog interval and replay rates of 250 and 500 Hz [FROM FILE: `wheel-biped-sim/docs/evidence/s12-comms-in-loop.md`]. Start the interval at switch actuation, assume the switch remains asserted and its phase relative to packet slots is uniform, and neglect fixed post-slot service time [FROM FILE: `tel_lab/radio.py`]. That gives 37 or 38 opportunities with equal probability at the lower rate, and 75 at the higher rate. For `n` opportunities, no-delivery probability is `p^n` for independent loss and `p(1-p_bg)^(n-1)` for stationary GE. Hold mean burst duration at 40 ms by using 10 and 20 slots respectively [COMPUTED; scenario choice FROM FILE: `tel_lab/radio.py`, `tel_lab/run_study.py`].

| Loss fraction | 250 Hz independent | 250 Hz GE | 500 Hz independent | 500 Hz GE | Provenance |
| ---: | ---: | ---: | ---: | ---: | --- |
| 1% | 5.05e−75 | 2.14e−4 | 1.00e−150 | 2.25e−4 | [COMPUTED] |
| 5% | 3.82e−49 | 1.07e−3 | 2.65e−98 | 1.12e−3 | [COMPUTED] |
| 10% | 5.50e−38 | 2.14e−3 | 1.00e−75 | 2.25e−3 | [COMPUTED] |
| 20% | 8.25e−27 | 4.28e−3 | 3.78e−53 | 4.49e−3 | [COMPUTED] |

The near equality of the GE rates at fixed burst duration agrees qualitatively with the archive's timeout trend. These are probabilities of missing a command-delivery deadline after actuation, not probabilities of a watchdog trip or collision. The real freshness timer runs from the last valid frame, not from the switch edge. In WBR simulation, stale radio causes a local brake and continued balancing, whereas a delivered radio e-stop switch requests immediate torque disable; mechanical stopping is a separate question [FROM FILE: `wheel-biped-sim/docs/evidence/s14-sensitivity-radio.md`, `wheel-biped-sim/docs/studies/firmware-safety-fixes.md`].

## Gate Table

| Gate | Target | Result | Evidence |
| --- | --- | --- | --- |
| Hand-worked formula and control tests | All pass | 9 passed [COMPUTED] | `tel_lab/tests/test_formulas.py`; command below |
| Stuffed-frame arithmetic | Classical worst 135 bits; FD floor/worst 126/148 bits [FROM FILE: `tel_lab/check_gates.py`] | 135; 126/148 [COMPUTED] | `can.frames` |
| WBR load and per-ID timing | Each leg: 40.5% / 16.8%; all six IDs per protocol; max 0.810 / 0.336 ms [FROM FILE: `tel_lab/check_gates.py`] | All targets met [COMPUTED] | `can.loads`, `can.rta` |
| OpenArm offered traffic | Joint-only FD < 1.0 ms for all fourteen streams; classical and polling variants no full-set bound; poll FD floor 101.64% [FROM FILE: `tel_lab/check_gates.py`] | Joint-only FD max 0.784 ms; overloaded cases `null`; poll floor 101.64% [COMPUTED] | `can.loads`, `can.rta` |
| OpenArm archival cross-check | Reproduce archive airtime/occupancy; revised ISO 48.4 / 56.0 us [FROM FILE: `tel_lab/check_gates.py`] | Reproduced archive; revised 48.4 / 56.0 us [COMPUTED] | `can.cross_check`, archived CSV |
| AoI analytic vs Monte Carlo | All twenty cases; max errors < 0.35 / 0.12 ms for mean / mean peak [FROM FILE: `tel_lab/check_gates.py`] | 0.069 / 0.005 ms [COMPUTED] | `aoi.rows` |
| Simulated balance boundary | No loss: all pass at 7 ms, none at 8 ms; burst case fails at or below 6 ms; continuous delay margin between 10 and 11 ms [FROM FILE: `tel_lab/check_gates.py`] | 16/16, 0/16; 6/16 at 6 ms and 20% GE; 10.26 ms [COMPUTED] | `aoi.boundary`, `aoi.phase` |
| Radio scenario | GE miss probability > independent at every modeled loss; free-space margin within 1 dB of archive at 200 m [FROM FILE: `tel_lab/check_gates.py`] | All comparisons pass; margin difference 0.87 dB [COMPUTED] | `radio.stop_rows`, `radio.link_rows` |
| Demo artifacts | Four readable PNG/SVG pairs and MP4 in 20–40 s range [FROM FILE: `tel_lab/check_gates.py`] | Four pairs; 20.00 s; video decodes [COMPUTED] | `tel_lab/media/`, `ffprobe`, FFmpeg decode |

## Media and Reproduction

- CAN occupancy: `tel_lab/media/can_load.png`, `tel_lab/media/can_load.svg`.
- Age and pitch trace: `tel_lab/media/aoi_balance.png`, `tel_lab/media/aoi_balance.svg`.
- Delay/loss sweep: `tel_lab/media/balance_boundary.png`, `tel_lab/media/balance_boundary.svg`.
- RF margin and command delivery: `tel_lab/media/radio_estop.png`, `tel_lab/media/radio_estop.svg`.
- Animation and poster: `tel_lab/media/aoi_balance.mp4`, `tel_lab/media/video_preview.png`.

Run from the job directory with the pre-existing Python environments, FFmpeg/ffprobe, and the read-only WBR and OpenArm reference trees at the locations documented in `README.md`. Numeric results are in `tel_lab/results.json` and the gate command exits nonzero on failure.

```sh
PYTHONDONTWRITEBYTECODE=1 MPLCONFIGDIR="$PWD/tel_lab/.mplconfig" python -m tel_lab.run_study
PYTHONDONTWRITEBYTECODE=1 python -m pytest -q -p no:cacheprovider tel_lab/tests
PYTHONDONTWRITEBYTECODE=1 python -m tel_lab.check_gates
ffmpeg -v error -i tel_lab/media/aoi_balance.mp4 -map 0:v:0 -f null -
```

Observed summary lines [COMPUTED], in command order (the final decode exited successfully without text):

```text
Telecom link study generated: 4 figure pairs, 20 s MP4, results.json
9 passed in 0.66s
PASS: CAN/RTA, AoI max mean/mean-peak error 0.069/0.005 ms, balance bracket, radio, 4 PNG/SVG pairs, 20.00 s MP4
```

**Sources and what remains.** The study imports WBR's MIT-licensed model and gain design at runtime; it uses the OpenArm handbook's Apache-licensed timing archive as reference data. Their notices stay in the reference trees. PX4 verification was not used as a source for these robot links. Unverified inputs include payload distributions, on-wire reply cadence and BRS, error/retry load, per-axis timestamp skew, nonlinear balance under actuator limits, and actual radio outage tails. Nothing here sets a hardware operating limit or establishes a safety rating.

RESULT_VALIDITY: PASS  
EVIDENCE_LEVEL: E2  
RELEASE: YES_WITH_LIMITATION. Results are portable simulation evidence only, not measured bus, balance, radio, or safety performance.



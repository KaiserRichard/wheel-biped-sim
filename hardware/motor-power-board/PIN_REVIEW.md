# WBR motor power board pin review

**Design review only. K4’s drill pattern is open.**

## Board connectors

Pin numbers follow the KiCad board pads. Verify the pin-1 mark and the mating-side orientation on the physical cable before wiring.

| Reference | Function | Nets in ascending pin order |
| --- | --- | --- |
| J1 | Safety contacts | `THERM_A`, `EDM_1`, `THERM_B`, `SR_B`, `EDM_4`, `RESET_OUT` |
| J2 | Coil control | `STOP_24`, `GND`, `COILP_24`, `COIL2_RET`, `COIL1_RET`, `COILP_RET` |
| J3 | Contactor auxiliary feedback | `+5_CTL`, `K1_FB`, `K2_FB`, `GND` |
| J4 | Voltage sense taps | `PRE_SENSE`, `LINK_SENSE`, `GND` |
| J5 | Clamp supply and Kelvin negative | `CLAMP_FEED`, `LINK_KMIN` |
| J6 | Dump resistor low terminal | `DUMP_SW` |
| J7 | Dump current return | `CLAMP_GND` |
| J8 | CTRL status and permit, JST XH 8-way | `GND`, `PERMIT_IN`, `K1_FB_J8`, `K2_FB_J8`, `LINK_GOOD_J8`, `CLAMP_FAULT_J8`, `ESTOP_OK_J8`, `K4_NC_MON_J8` |
| J9 | Optional INA228 I²C, JST XH 5-way | `GND`, `T11_3V3`, `INA_SDA`, `INA_SCL`, `INA_ALERT` |

J8 pin 2 is the 3.3 V active-high permit input. Pins 3–8 carry open-drain status with receiver-side 3.3 V pull-ups. J8 pin 8 reports the K4 NC monitor. J5 pin 2 is the clamp’s signed link-negative sense lead. J7 carries dump current on its own return to the link-negative star. [JST XH product family](https://www.jst-mfg.com/product/index.php?lang=2&series=277)

## K4 relay

The ELESTA SIS212 SEN 5 V relay has coil and contact labels in the schematic. Its board footprint reserves the body and uses eight conceptual copper anchors without drilled holes. The labelled, dimensioned hole grid and viewing orientation still need confirmation from the exact relay drawing or a measured sample. Confirm the map against an unpowered continuity measurement before replacing the proxy footprint and rechecking the routed escapes. [ELESTA relay product data](https://www.elesta-gmbh.com/en/relays/relay-products/)

## RS1 and INA228

RS1 and its current-monitor assembly are optional. With the board viewed from the component side, RS1 pad 1 is the left current terminal on `MOTOR_FUSED` and pad 2 is the right current terminal on `MOTOR_IN`. RS1 pad 3 (`IS_P`) reaches U17 pin 10 (IN+) through R82. RS1 pad 4 (`IS_N`) reaches U17 pin 9 (IN−) through R83. The current lugs attach at the shunt studs. The proposed mechanical fit and sense-pin drilling require confirmation with the physical shunt. [Vishay WSBS8518-35](https://www.vishay.com/docs/30355/wsbs8518-35.pdf), [TI INA228](https://www.ti.com/lit/ds/symlink/ina228.pdf)

U14 is the five-pin UCC27517DBV gate driver. Pins 1 and 2 are `+10_CL` and `CLAMP_GND`. Pin 3 receives `CL_ON`, pin 4 is tied to `CLAMP_GND`, and pin 5 drives `DUMP_GATE_RAW`. [TI UCC27517](https://www.ti.com/lit/ds/symlink/ucc27517.pdf)


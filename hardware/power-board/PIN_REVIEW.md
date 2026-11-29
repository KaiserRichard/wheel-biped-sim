# WBR power-board KiCad review notes

Design-only copy. No fabrication or procurement approval.

## Package and mating harness map

| Ref | Exact package / footprint | Pin map to mating harness or net |
| --- | --- | --- |
| J1 | AMASS XT30PW-M, 1x02 P5.00 horizontal | 1 = GND / battery negative; 2 = BAT_IN / battery positive. Confirm keyed mate numbering. |
| J2 | Phoenix MKDS 1x02 P5.08 horizontal | 1 = PI 5.1 V; 2 = GND. |
| J3 | Molex Micro-Fit 43045-0200 1x02 | 1 = AUX_5V; 2 = GND. |
| J4 | JST GH BM04B-GHS-TBT 1x04 | 1 = SH_3V3; 2 = GND; 3 = SCL; 4 = SDA. Confirm cable-view numbering. |
| J5 | Molex Micro-Fit 43045-0400 2x02 | 1 = ADC_PA3; 2 = NC; 3 = GND; 4 = NC. |
| J6 | Phoenix MKDS 1x02 P5.08 horizontal | Isolated status loop: 1 = loop positive; 2 = loop return. Verify terminal-view polarity. |
| J7 | Molex Micro-Fit 43045-0200 1x02 | 1 = SH_3V3; 2 = ESTOP_OK. |

WIN20 uses stock KiCad symbols for LM76005, INA228, LM4040 and 4N25. The LTC4368 MSOP and TMUX1511 PW symbols use the vendor pin tables. Their exact parts were absent from the installed stock library. The CAN connector erratum applies to the two controller boards. This board uses J5 for ADC monitoring, J6 for loop status and J7 for status I/O.

## Supply-pin bypass table

| Device supply pin(s) | Net | Bypass group to verify locally |
| --- | --- | --- |
| U1 VIN | RAW_FUSED | C1 to GND at the input protection device. |
| U2 PVIN/VCC/AGND/PGND/EP_GND | PI_VIN / PI_VCC / GND | C20-C22 on PI_VIN and C24 on PI_VCC; all ground pins use the local ground copper. |
| U3 PVIN/VCC/AGND/PGND/EP_GND | AX_VIN / AX_VCC / GND | C40-C42 on AX_VIN and C44 on AX_VCC; all ground pins use the local ground copper. |
| U4 VS/VBUS/GND | SH_3V3 / VB_PROT / GND | C61/C62/C64/C81 on SH_3V3 and C4/C5 on VB_PROT. |
| U5 VDD/GND | SH_3V3 / GND | One local 100 nF bypass at the package is required; placement is not proven by the schematic netlist. |

## Kelvin sign

This copy has no J8. The signed external `PI_KELVIN_P` / `PI_KELVIN_N` connector is specific to WBR AUX; do not use that harness map here.

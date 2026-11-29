# WBR AUX KiCad review notes

Design-only copy. No fabrication or procurement approval.

## Package and mating harness map

| Ref | Exact package / footprint | Pin map to mating harness or net |
| --- | --- | --- |
| J1 | AMASS XT30PW-M, 1x02 P5.00 horizontal | 1 = GND / battery negative; 2 = BAT_IN / battery positive. Verify keyed mating shell and manufacturer terminal numbering. |
| J2 | Phoenix MKDS 1x02 P5.08 horizontal | 1 = PI 5.1 V; 2 = GND. Confirm terminal numbering from the mating plug side. |
| J3 | Molex Micro-Fit 43045-0200 1x02 | 1 = AUX_5V; 2 = GND. |
| J4 | JST GH BM04B-GHS-TBT 1x04 | 1 = SH_3V3; 2 = GND; 3 = SCL; 4 = SDA. Confirm cable-view numbering. |
| J5 | Molex Micro-Fit 43045-0400 2x02 | 1 = ADC_PA3; 2 = NC; 3 = GND; 4 = NC. |
| J6 | Phoenix MKDS 1x02 P5.08 horizontal | 1 = LOOP_PLUS; 2 = LOOP_RET. |
| J7 | Molex Micro-Fit 43045-0200 1x02 | 1 = SH_3V3; 2 = ESTOP_OK. |
| J8 | Molex Micro-Fit 43650-0215 1x02 | 1 = PI_KELVIN_P; 2 = PI_KELVIN_N. Kelvin sign is positive at the shunt high-potential side and negative at the low-potential side. |
| J9 | JST PH B4B-PH-K 1x04 | 1 = GND; 2 = AUX_RAW_FAULT_N; 3 = AUX_PI_PG; 4 = AUX_AX_PG. |

WIN20 uses stock KiCad symbols for LM76005, INA228, LM4040 and 4N25. The LTC4368 MSOP and TMUX1511 PW symbols use the vendor pin tables. Their exact parts were absent from the installed stock library. The CAN connector erratum applies to the two controller boards. This board uses J5 for ADC monitoring, J6 for loop status and J7 for status I/O.

## Supply-pin bypass table

| Device supply pin(s) | Net | Required local bypass evidence |
| --- | --- | --- |
| U1 VIN | RAW_FUSED | C1 to GND at the protection IC input. |
| U2 PVIN, VCC, AGND/PGND/EP_GND | PI_VIN, PI_VCC, GND | C20-C22 on PI_VIN, C24 on PI_VCC, and exposed/ground pins tied to the local ground copper. |
| U3 PVIN, VCC, AGND/PGND/EP_GND | AX_VIN, AX_VCC, GND | C40-C42 on AX_VIN, C44 on AX_VCC, and exposed/ground pins tied to the local ground copper. |
| U4 VS, VBUS, GND | SH_3V3, VB_PROT, GND | C61/C62/C64/C81 on SH_3V3; C4/C5 on VB_PROT; ground return is explicit. |
| U5 VDD, GND | SH_3V3, GND | Local 100 nF bypass is required at the package; verify placement in PCB review. |

The netlist confirms one bypass group per supply rail, but placement and exact mating harness polarity remain physical checks.

## Kelvin sign

The J8 pair is `PI_KELVIN_P` then `PI_KELVIN_N`; retain that sign at the harness and INA228 differential inputs. No sign reversal is authorized by this copy.

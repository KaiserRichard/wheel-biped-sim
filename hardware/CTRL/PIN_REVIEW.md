# WBR CTRL pin review

Design-only copy. No fabrication or procurement approval.

## Package and mating harness map

| Ref | Exact package / footprint | Mating harness map |
| --- | --- | --- |
| J3 | HRO TYPE-C-31-M-12 USB-C receptacle | Reversible USB-C VBUS/GND/USB2 pair; CC1/CC2 are the orientation pins. Use the connector manufacturer's cable-view drawing. |
| J5/J6/J7 | Molex Micro-Fit 43045-0400 2x02 | CAN1/CAN2/CAN3: 1 = CAN_H, 2 = CAN_L, 3 = GND, 4 = +5V. Confirm shell key and cable-view numbering. |
| J9 | 1x06 2.54 mm pin header | 1 = +5V; 2 = GND; 3 = PI_TX; 4 = PI_RX; 5 = +3V3; 6 = ESTOP_STATUS. |
| J12 | JST PH B4B-PH-K 1x04 | 1 = GND; 2 = RC_5V; 3 = CRSF_TX_FROM_MCU; 4 = CRSF_RX_TO_MCU. |
| J14 | JST PH B4B-PH-K 1x04 | Dry-contact motor-board interface; map each contact from the schematic labels. |
| J15 | JST PH B8B-PH-K 1x08 | Motor-board status/watchdog; schematic labels are authoritative. |

The STM32H723, USBLC6, regulators, INA240 and PC817 use KiCad stock symbols. U8 uses a project-local IMU sensor symbol and 16-pad LGA footprint. The TCAN1042V pin map follows the TI D-package drawing, including pin 5 (VIO). The J5-J7 CAN connector map was verified in the schematic netlist and PCB.

## Supply-pin bypass table

| Device supply pin(s) | Net | Bypass requirement |
| --- | --- | --- |
| U3 VDD/VBAT/VDDA and VSS | +3V3 / VDDA / GND | Keep each MCU supply group locally bypassed; C11-C21 and the VDDA capacitors are the documented groups. |
| U5/U6/U7 VCC | +5V | One local 100 nF bypass per transceiver supply group. |
| U5/U6/U7 VIO | +3V3 | One local 100 nF bypass per transceiver I/O supply group. |
| U9 VS | +3V3 | Local 100 nF bypass at the INA240 supply pin; REF1/REF2 are signal references, not supply pins. |
| U1 VIN/EP_GND | VBUS / GND | Input and exposed-pad bypass/ground return must remain local to the regulator. |

No shunt is present on this board; no Kelvin sign is claimed.

## IMU sensor SPI pin review

U8 uses SPI4. Pins 15 (SDO1) and 10 (SDO2) share MISO. The accelerometer and gyroscope selects are on U8 pins 14 and 5, and the interrupt outputs are on U8 pins 1 and 12. Firmware must keep the accelerometer and gyroscope chip selects mutually exclusive.

## Library attribution

The project-local IMU sensor symbol, footprint and STEP model are adapted from KiCad library data under CC BY-SA 4.0 with the KiCad library exception. The adaptations update names and metadata. [KiCad library license](https://www.kicad.org/libraries/license/).

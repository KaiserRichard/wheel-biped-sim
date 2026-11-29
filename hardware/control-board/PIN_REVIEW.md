# WBR control-board pin review

Design-only copy. No fabrication or procurement approval.

J3 is the reversible USB-C receptacle. J5/J6/J7 are Molex Micro-Fit 43045-0400 connectors with CAN H/L/GND/+5V on pins 1-4. J9 is a 1x06 2.54 mm header: +5V, GND, PI_TX, PI_RX, +3V3, ESTOP_STATUS on pins 1-6. J12, J14 and J15 are not on this copy. Confirm the mating connector cable view before any harness is made.

## Supply-pin bypass table

| Device supply pin(s) | Net | Bypass requirement |
| --- | --- | --- |
| U3 VDD/VBAT/VDDA and VSS | +3V3 / VDDA / GND | C11-C21 and the VDDA capacitor group are the documented local bypass set. |
| U5/U6/U7 VCC | +5V | One local 100 nF bypass per CAN transceiver. |
| U5/U6/U7 VIO | +3V3 | One local 100 nF bypass per CAN I/O supply. |
| U9 VS | +3V3 | Local 100 nF bypass at INA240; REF1/REF2 remain signal references. |
| U1 VIN/EP_GND | VBUS / GND | Keep input and exposed-pad returns local. |

The STM32H723, USBLC6, regulators, INA240 and PC817 use KiCad stock symbols. U8 uses a project-local IMU sensor symbol and 16-pad LGA footprint. The TCAN1042V pin map follows the TI D-package drawing, including pin 5 (VIO). The J5-J7 CAN connector map was verified in the schematic netlist and PCB.

## IMU sensor SPI pin review

U8 uses SPI4. Pins 15 (SDO1) and 10 (SDO2) share MISO. The accelerometer and gyroscope selects are on U8 pins 14 and 5, and the interrupt outputs are on U8 pins 1 and 12. Firmware must keep the accelerometer and gyroscope chip selects mutually exclusive.

## Library attribution

The project-local IMU sensor symbol, footprint and STEP model are adapted from KiCad library data under CC BY-SA 4.0 with the KiCad library exception. The adaptations update names and metadata. [KiCad library license](https://www.kicad.org/libraries/license/).

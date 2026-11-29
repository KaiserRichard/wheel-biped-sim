# WBR CAN connector correction

On **WBR CTRL** and **WBR control-board**, J5 (CAN1), J6 (CAN2), and J7 (CAN3) use the following pinout. **Pin 4 carries +5 V. Pin 3 is the ground return.** Any earlier listing of pin 4 as ground is superseded.

| Pin | Signal |
| --- | --- |
| 1 | CAN_H |
| 2 | CAN_L |
| 3 | GND |
| 4 | +5 V |

The schematic and PCB agree on all three connectors on both boards. Use the numbered cavities on the keyed mating connector when checking a harness. This correction applies to the three CAN ports on these two controller boards. Other WBR boards reuse some of the same reference designators for different connectors.

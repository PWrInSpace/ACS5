# Board (ORC Meteor)

| Function | Pins |
|---|---|
| IMU / baro / mag | SPI2 (PB13–15), CS PD13 / PD10 / PD8 |
| SD card | SDMMC1, detect PD1 |
| LEDs | PA8 / PA4 |
| Buzzer | PE5, TIM15 |
| GNSS (on-board MAX-M10S) | UART9: PD15 TX, PD14 RX; reset PC6 |
| Cameras (SPLIT V3) | PC1 MOSFET, HIGH = on; on at STANDBY → ACCELERATION |
| Servos / lock | TIM3 CH1–4 (PA6/PA7/PB0/PB1 = J4 CH5..CH2) / TIM2_CH1 (PA5 = J4 CH6) |

J4 CH1 has no MCU pin on this board revision.

The flight build keeps the lock closed on the pad, opens it at launch detection,
holds the roll rate with the canards once the lock has cleared and the rocket is
above the altitude floor, and flies the full maneuver once the controller arms,
about 1 s after launch detection.
Do not fly it before the servo sign test (`docs/bench/servo_bench.md`) has filled
`AIRFRAME_CANARD_ROLL_POS_DEG` and `AIRFRAME_CANARD_SERVO_SIGN` and the controller
gains have been tuned in the simulator.

The GPS sheet nets `TX4/RX4` (module TXD/RXD) reach PD14/PD15, UART9 AF11.
`TX6/RX6` on PE7/PE8 go to the external `UART6` port and are not configured.

## Mechanics

| Item | Value |
|---|---|
| Outline | 69 × 69 mm (measured), rounded corners, radius about 3 mm (estimated) |
| Mounting holes | 4, one per corner |
| Parts past the outline (estimated) | J4 header pins about 6 mm (CH1–CH6 edge); two power connectors about 2 mm (USB-C edge); microSD about 1 mm |
| Body axes | +Z out of the component side, toward the nose; +X toward the USB-C edge; +Y = Z × X |
| Mounting | across the airframe axis (component side forward) |
| Minimum airframe inner diameter | about 95 mm across the rounded corners, 97.6 mm with square corners |

Edge connectors: J4 servo header, USB-C, microSD, two SMA (one GNSS),
three camera ports, UART and I2C ports, terminal block, two pyro channels
(FIRE_1/FIRE_2), SWD header, BOOT switch, NRST button.

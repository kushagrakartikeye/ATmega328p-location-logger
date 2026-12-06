# Schematic Notes

Wiring summary for the ATmega328P GPS-less location logger. Pin numbers are for the 28-pin DIP package.

## Power rails

| Rail | Source | Feeds |
| --- | --- | --- |
| 5 V / 3.3 V logic | Main regulator | ATmega328P, MPU6050, UART mux |
| 3.3 V (switched) | Via `Q1` (AO3401 high-side P-MOSFET) | NEO-8M |
| ~4.0 V, 2 A peak | Dedicated buck converter (LM2596 / MP1584) | SIM800L, with >= 1000 uF low-ESR cap at the module |

All grounds must be common.

## Connections

| Signal | MCU pin | Goes to | Notes |
| --- | --- | --- | --- |
| RESET | 1 (PC6) | SW1 to GND, 10 k to VCC, 100 nF to GND | Reset button starts a new session |
| RXD | 2 (PD0) | Mux COM_RX | Shared by NEO-8M and SIM800L |
| TXD | 3 (PD1) | Mux COM_TX | Shared by NEO-8M and SIM800L |
| MPU INT | 4 (PD2) | MPU6050 INT | Optional, unused by current firmware |
| MUX_SEL | 5 (PD3) | Analog switch select | 0 = NEO-8M, 1 = SIM800L |
| GPS_PWR | 6 (PD4) | Q1 gate | LOW = NEO-8M on, HIGH = off |
| BUZZER | 11 (PD5) | 1 k to 2N2222 base | Buzzer on collector, emitter to GND |
| LED | 12 (PD6) | 330 R to LED to GND | Status LED |
| SDA | 27 (PC4) | MPU6050 SDA | 4.7 k pull-up |
| SCL | 28 (PC5) | MPU6050 SCL | 4.7 k pull-up |

## UART multiplexer

Use a dual SPDT analog switch (e.g. TS5A23157). Switch both TX and RX lines with the same `MUX_SEL`.

- `MUX_SEL = 0`: MCU TX/RX <-> NEO-8M RX/TX
- `MUX_SEL = 1`: MCU TX/RX <-> SIM800L RXD/TXD

## Level shifting

If the ATmega328P runs at 5 V, level-shift TXD, RXD, SDA and SCL for the 3.3 V NEO-8M and MPU6050, and keep the SIM800L UART at its supported logic level (about 2.8 V to 3.3 V).

## Firmware notes

- Both UART devices must be set to the same baud (default 9600).
- Edit the APN in `sim800l_init_basic()` if your carrier needs one for GPRS location.
- The cell-location request needs SIM data and an active GPRS bearer.

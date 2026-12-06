# ATmega328P GPS-Less Location Logger with Kalman Filtering

An embedded C location-tracking system built around the **ATmega328P**. A hardware button tied to the **RESET** line starts a fresh boot cycle: the **NEO-8M** GNSS module acquires a single initial fix over **UART** and is then powered down to save energy. From then on, position is tracked by **dead reckoning** from an **MPU6050** IMU (**I2C**), fused inside a **Kalman filter** with **SIM800L** GSM cell-network location data (**UART**). A buzzer and LED give clear state feedback during acquisition, tracking, and logging.

![MCU](https://img.shields.io/badge/MCU-ATmega328P-blue)
![Language](https://img.shields.io/badge/language-Embedded%20C-orange)
![Toolchain](https://img.shields.io/badge/toolchain-avr--gcc-green)

---

https://github.com/user-attachments/assets/46239427-36a5-4f20-903a-f7c0920adfe1

## Table of Contents

1. [System Concept](#system-concept)
2. [System Architecture and State Machine](#system-architecture-and-state-machine)
3. [Hardware Bill of Materials](#hardware-bill-of-materials)
4. [Pinout and Bus Interfacing](#pinout-and-bus-interfacing)
5. [Kalman Filter and Hybrid Localization Model](#kalman-filter-and-hybrid-localization-model)
6. [Buzzer and LED Status Signaling](#buzzer-and-led-status-signaling)
7. [Software Architecture](#software-architecture)
8. [Memory, Timing and Power Considerations](#memory-timing-and-power-considerations)
9. [Build, Flash and Verification](#build-flash-and-verification)
10. [Limitations and Future Improvements](#limitations-and-future-improvements)

---

## System Concept

Continuous GNSS operation drains the battery and fails indoors or in urban canyons. This project uses GNSS **only as a boot/reset seed**, then switches to low-power inertial plus cellular-assisted estimation.

1. **Reset button, buzzer and LED:** Pressing the tactile switch pulls `RESET` (`PC6`) low and restarts the ATmega328P from `0x0000`. Every session starts from a deterministic state with an LED flash and a startup tone.
2. **Single UART, time-multiplexed:** The ATmega328P has **one hardware USART** (`PD0`/`PD1`). To talk to both the NEO-8M and SIM800L without software-UART timing jitter, the firmware switches the bus using an analog switch (e.g. `TS5A23157`) or a MOSFET bus steer, controlled by a GPIO.
   - **Phase 1 (Seed):** UART routes to the **NEO-8M** until a valid fix is parsed (or a timeout occurs). The firmware then sends a UBX power-save/off command (`UBX-CFG-RST` / `UBX-RXM-PMREQ`) and cuts the NEO-8M supply with a high-side P-MOSFET (`AO3401`).
   - **Phase 2 (Logger loop):** UART routes to the **SIM800L**, which is polled periodically for cell/network location (`AT+CIPGSMLOC`, `AT+CENG`, `AT+CSQ`).
3. **Cellular localization:** The SIM800L does not do raw TDOA/AOA RF triangulation. The firmware uses **network-assisted cell location** as a coarse position measurement in the Kalman filter to correct inertial drift over time.
4. **Local and remote logging:** Each filtered coordinate is stored in the ATmega328P internal **EEPROM** (ring buffer for offline recovery) and can optionally be pushed over SIM800L GPRS/SMS.

> **Assumptions:** Several hardware details were not specified in the original design brief (UART multiplexing, exact pin assignments, buzzer/LED cues, and how tower data is combined with dead reckoning). This README documents the engineering choices made so the system connects end to end.

---

## System Architecture and State Machine

```text
[Reset Button (PC6)]
        |
        v
[BOOT & INIT] ---> LED ON + short beep
        |  (Init TWI @ 400 kHz, USART @ 9600/115200, Timer1 100 Hz tick, EEPROM)
        v
[GPS_ACQUIRE] ---> Route UART -> NEO-8M | slow LED blink
        |  (Parse NMEA $GNRMC / $GNGGA until fix valid, or timeout)
        v
[GPS_DISABLE] ---> UBX sleep/shutdown + gate NEO-8M VCC off | double beep
        |  (Seed Kalman state [x, y, vx, vy]; switch UART -> SIM800L)
        v
[TRACK_AND_LOG] <--- 100 Hz Timer1 ISR flags IMU read + Kalman predict
        |-- Every 10 ms : read MPU6050 accel/gyro -> bias-correct -> predict
        |-- Every ~5 s  : query SIM800L cell location -> Kalman measurement update
        |-- Every ~2 s  : write compact record to EEPROM + LED heartbeat
        `-- On fault / low battery / buffer full: alert pattern on buzzer + LED
```

---

## Hardware Bill of Materials

| Ref | Component | Notes / Specs |
| --- | --- | --- |
| `U1` | ATmega328P-PU / TQFP-32 | 16 MHz crystal + 22 pF caps, 10 kΩ pull-up on `RESET` |
| `U2` | u-blox NEO-8M | GNSS module, 3.3 V supply and logic (level-shift if MCU runs at 5 V) |
| `U3` | MPU6050 | 6-axis IMU (3-axis accel + 3-axis gyro), I2C address `0x68` (`AD0` to GND) |
| `U4` | SIM800L | Quad-band GSM/GPRS module, 3.7 V to 4.2 V supply, ~2 A peak bursts |
| `Q1` | AO3401 (P-channel MOSFET) | High-side switch to cut power to NEO-8M after the initial fix |
| `U5` | Dual analog switch (e.g. TS5A23157) | Multiplexes ATmega328P `TXD`/`RXD` between NEO-8M and SIM800L |
| `SW1` | Tactile pushbutton | Between `RESET` (`PC6`) and `GND`, with 100 nF debounce capacitor |
| `BZ1` | Active or passive piezo buzzer | Driven via NPN transistor (`2N2222`) with base resistor |
| `D1` | Status LED + 330 Ω resistor | Visual indicator for GPS lock, tracking, and alerts |

> **SIM800L power warning:** Do **not** power the SIM800L from the ATmega328P's linear regulator or a USB-UART bridge. Use a dedicated high-current buck converter (e.g. LM2596 / MP1584 set to about 4.0 V) with a ≥ 1000 µF low-ESR bulk capacitor close to the module's `VCC`/`GND`, and tie all grounds together.

---

## Pinout and Bus Interfacing

Pin numbers below refer to the **28-pin DIP** package. On TQFP-32, use the port names (`PCx`, `PDx`) and consult the datasheet for physical pins.

| Pin | Port / Function | Connected To | Notes |
| --- | --- | --- | --- |
| 1 | `PC6` (`RESET`) | `SW1` to GND, 10 kΩ to VCC | Active-low reset trigger |
| 2 | `PD0` (`RXD`) | UART mux `COM_RX` | NMEA from NEO-8M or AT responses from SIM800L |
| 3 | `PD1` (`TXD`) | UART mux `COM_TX` | Commands to NEO-8M or SIM800L |
| 4 | `PD2` (`INT0`) | MPU6050 `INT` (optional) | Data-ready interrupt or general GPIO |
| 5 | `PD3` | UART mux `SEL` | `0` = NEO-8M path, `1` = SIM800L path |
| 6 | `PD4` | `Q1` gate (NEO-8M power gate) | Drive LOW to power NEO-8M, HIGH to power off |
| 11 | `PD5` (`OC0B`) | Buzzer driver base (1 kΩ) | Audible state/alert signaling |
| 12 | `PD6` (`OC0A`) | Status LED (330 Ω series) | Visual state/heartbeat |
| 27 | `PC4` (`SDA`) | MPU6050 `SDA` (+ 4.7 kΩ pull-up) | I2C data |
| 28 | `PC5` (`SCL`) | MPU6050 `SCL` (+ 4.7 kΩ pull-up) | I2C clock |

---

## Kalman Filter and Hybrid Localization Model

The ATmega328P has only **2 KB SRAM** and no hardware FPU, so the filter uses a compact **2D local tangent-plane state** (meters and meters/second) relative to the initial GPS anchor `(lat0, lon0)`:

$$
\mathbf{x}_k = \begin{bmatrix} p_{x,k} \\ p_{y,k} \\ v_{x,k} \\ v_{y,k} \end{bmatrix}
$$

- $p_{x,k}, p_{y,k}$: East and North displacement (m) from the initial NEO-8M fix.
- $v_{x,k}, v_{y,k}$: East and North velocity (m/s).
- Heading (yaw) $\psi_k$ is tracked by integrating the gyro z-axis, with a stationary bias calibration at startup.

### 1. Prediction step (MPU6050 at 100 Hz)

Using body-frame linear acceleration $(a_x, a_y)$ after gravity/bias removal, rotated into the local ENU frame by $\psi_k$:

$$
\mathbf{x}_{k|k-1} = \mathbf{F}\,\mathbf{x}_{k-1|k-1} + \mathbf{B}\,\mathbf{u}_k
$$

$$
\mathbf{P}_{k|k-1} = \mathbf{F}\,\mathbf{P}_{k-1|k-1}\,\mathbf{F}^\top + \mathbf{Q}
$$

$\mathbf{F}$ advances position by $v\,\Delta t$, and $\mathbf{B}$ integrates acceleration over $\Delta t = 0.01\ \text{s}$. The process noise matrix $\mathbf{Q}$ reflects accelerometer noise and gyro drift.

### 2. Update step (SIM800L cellular position)

When the SIM800L returns a network-estimated position `(lat_gsm, lon_gsm)`, it is converted to local `(z_x, z_y)` meters relative to `(lat0, lon0)` and applied as a position measurement $\mathbf{z}_k = [z_x,\ z_y]^\top$. The measurement noise $\mathbf{R}$ is scaled according to cell coverage and signal quality:

$$
\mathbf{K}_k = \mathbf{P}_{k|k-1}\,\mathbf{H}^\top\left(\mathbf{H}\,\mathbf{P}_{k|k-1}\,\mathbf{H}^\top + \mathbf{R}\right)^{-1}
$$

$$
\mathbf{x}_{k|k} = \mathbf{x}_{k|k-1} + \mathbf{K}_k\left(\mathbf{z}_k - \mathbf{H}\,\mathbf{x}_{k|k-1}\right)
$$

$$
\mathbf{P}_{k|k} = \left(\mathbf{I} - \mathbf{K}_k\,\mathbf{H}\right)\mathbf{P}_{k|k-1}
$$

### 3. Zero-velocity update (ZUPT)

When accelerometer variance and gyro magnitude stay below motion thresholds for consecutive samples, velocity is pulled toward `[0, 0]` to suppress drift while stationary.

---

## Buzzer and LED Status Signaling

| System Event | Status LED (`PD6`) | Buzzer (`PD5`) |
| --- | --- | --- |
| Reset pressed / MCU boot | Solid 300 ms, then slow blink (500 ms) | Single 120 ms chirp |
| Acquiring initial NEO-8M fix | Slow blink | Quiet (optional 50 ms tick every 5 s in debug) |
| Fix locked, NEO-8M disabled | Two quick flashes | Two short beeps (80 ms on / 80 ms off) |
| Tracking (MPU6050 + Kalman) | 30 ms heartbeat pulse every 2 s | Silent |
| SIM800L update received | Fast double-blink | Silent |
| Sensor/UART timeout or EEPROM full | Rapid triple-blink | Three low pulses |

---

## Software Architecture

Suggested modular layout using AVR-GCC (`avr-libc`) with direct register-level peripheral configuration (`DDRx`, `PORTx`, `UCSR0x`, `TWBR/TWSR/TWDR`, `TCCR1x`, `EEAR/EEDR/EECR`):

```text
.
├── Makefile
├── src/
│   ├── main.c            # State machine, main loop, power and mux sequencing
│   ├── config.h          # Pin macros, F_CPU, sample rates, thresholds
│   ├── uart.c / uart.h   # USART0 init, ring-buffer RX, blocking TX
│   ├── i2c.c / i2c.h     # TWI master driver (start, stop, write, read, ACK/NACK)
│   ├── mpu6050.c / .h    # Wake/config registers, bias calibration, raw accel/gyro read
│   ├── neo8m.c / .h      # NMEA parser ($GNRMC/$GNGGA) + UBX power-down command
│   ├── sim800l.c / .h    # AT command state machine, registration, cell location query
│   ├── kalman.c / .h     # 4-state Kalman predict/update + ZUPT + lat/lon <-> ENU helpers
│   ├── logger.c / .h     # Wear-aware EEPROM ring buffer + dump routine
│   └── io_feedback.c/.h  # Non-blocking LED and buzzer patterns
└── docs/
    └── schematic_notes.md
```

### Key configuration details

- **`F_CPU`:** Define `F_CPU 16000000UL` consistently (compiler flag `-DF_CPU=16000000UL`) so `UBRR0` baud generation and `<util/delay.h>` stay accurate.
- **Timer1 CTC tick:** Configure Timer1 in CTC mode (`WGM12`) for a deterministic 100 Hz (10 ms) scheduling flag (`volatile uint8_t tick_10ms`). Keep heavy math and I2C/UART transactions out of the ISR.
- **Watchdog timer:** Enable the WDT in system-reset mode during tracking so a hung AT response or bus stall recovers automatically.

---

## Memory, Timing and Power Considerations

- **SRAM (2,048 bytes):** Avoid large `sprintf` stacks or multi-hundred-byte buffers in nested calls. Keep NMEA/AT line buffers around 96 to 128 bytes and store static AT strings and format templates in flash with `PROGMEM` / `PSTR`.
- **Flash and EEPROM (32 KB / 1 KB):** A compact binary log entry (`uint32_t ms_since_boot`, `int32_t x_mm`, `int32_t y_mm`, `int16_t vx_mms`, `int16_t vy_mms`, `uint8_t flags` = 17 bytes) fits roughly 60 entries in 1 KB of EEPROM. Rotate write pointers across sessions to spread wear.
- **IMU drift:** Consumer MEMS sensors drift noticeably over minutes of pure integration. Keep intervals between SIM800L updates short and rely on ZUPT whenever the device is at rest.

---

## Build, Flash and Verification

1. **Install the toolchain:** `avr-gcc`, `avr-libc`, and `avrdude`.
2. **Compile:**

   ```bash
   make clean && make
   ```

3. **Flash via ISP (e.g. USBasp):**

   ```bash
   avrdude -c usbasp -p m328p -U flash:w:build/logger.hex:i
   ```

4. **Bench verification:**
   - Keep the device still after pressing **RESET** so gyro bias calibration completes cleanly.
   - Confirm the NEO-8M acquires a fix, the LED double-flashes, the buzzer double-beeps, and the NEO-8M supply rail drops to 0 V.
   - Move along a known path (e.g. a 10 m straight line or an indoor loop) and compare pure IMU dead reckoning against the Kalman output with SIM800L updates.

---

## Limitations and Future Improvements

- **Cellular accuracy:** Cell-based location (`AT+CIPGSMLOC`) can be off by tens to hundreds of meters depending on tower density. It corrects long-term drift, not footstep-level motion. It also requires an active GPRS bearer and SIM data.
- **Heading:** Without a magnetometer (e.g. `QMC5883L` or `MPU9250`), yaw relies on gyro integration and initial motion alignment.
- **Storage:** Add an SPI `W25Q` flash chip or microSD card if you need thousands of log points instead of 1 KB of EEPROM.

---

## License

Add your license here (e.g. MIT).

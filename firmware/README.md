# Firmware (PIC32MZ, MPLAB X + XC32)

A short, easy-to-read build of the cube firmware: one mode that balances on whichever edge (A, B, C) or the corner the cube is held nearest to. Gains, wheel axes and balance points are plain numbers at the top of `main.c`.

## Build

1. Open `self_balance_cube.X` in **MPLAB X** (we used v6.15) with the **XC32** compiler (v5.10).
2. Board: **PIC32MZ EF Starter Kit** (PIC32MZ2048EFM144). Every signal goes through the kit's J12 header; see the wiring diagram on the website.
3. Keep the linker heap at 8192 bytes (`sscanf` needs it; the project already sets this).
4. *Make and Program Device* through the kit's on-board debugger.
5. After flashing, unplug both the battery and USB before connecting over Bluetooth, or the Bluefruit link drops.

## Files

| File | What it does |
|---|---|
| `main.c` | Gains, geometry, the 10 ms control loop (Timer 3 interrupt), the `d` run, the commands, `main()` |
| `ACCEL.c/.h` | IMU (LSM6DSO over SPI): setup, read, gyro offset calibration |
| `PWM.c/.h` | Motor PWM (OC4 / OC2 / OC1, 20 kHz) and direction pins |
| `ADC.c/.h` | Battery voltage on AN14 |
| `bluetooth.c/.h` | Text lines and plots sent to the tuner app |
| `serial.c/.h` | Bluetooth driver (Adafruit Bluefruit LE SPI Friend, SDEP over SPI) |
| `SPI.c/.h`, `delay.c/.h`, `config_bits.h` | SPI bus, delays, PIC32 configuration bits |

## Bluetooth commands

Send these as text lines over the Bluefruit's UART service (any BLE UART app works).

| Command | Effect |
|---|---|
| `d` | Run: hold the cube near edge A, B, C or the corner; it starts once it is within 4° for 0.2 s. Any key stops it, then the tilt plot is sent. |
| `k K1 K2 K3` | Edge gains (default `k 160 10.5 0.016`) |
| `c K1 K2 K3` | Corner gains (default `c 100 12 0.016`) |
| `y v` | Corner yaw gain (default 0.002) |
| `m tau beta`, `m 0` | Corner motor model (default `m 0.7 1`), `m 0` = off |
| `n a b` | Move the last balance point by a° (and b° on the corner) |
| `r` | Reset the balance points |
| `v` | Battery voltage |
| `g` | Show the gains |

The tilt plot comes back as `index,value` text lines.

## Pins (J12 header)

| Signal | Pin |
|---|---|
| SPI1 SCK / MOSI / MISO | RD1 / RD10 / RA14 |
| IMU chip select | RA3 |
| Bluefruit CS / IRQ / RST | RA2 / RJ5 / RD0 |
| Motor A PWM / DIR | RB3 (OC4) / RH9 |
| Motor B PWM / DIR | RB14 (OC2) / RK4 |
| Motor C PWM / DIR | RF2 (OC1) / RK5 |
| Brake, all motors (low = brake) | RJ13 |
| Battery sense | AN14 (RG6), 33k/10k divider + LM741 follower |
| Status LED (on while balancing) | RH2 |

The IMU and the Bluefruit share SPI1, which runs at 2.5 MHz for the Bluefruit.

## Safety stops

- **Edge:** the run ends past 25°.
- **Corner:** the motors stop past 10°, or after 0.6 s with a wheel at full power; it then waits to be put back on a balance point.
- **Battery:** motors off below 9.9 V for 2 s, and `d` is refused while the battery is low.
- Whenever the motors stop, the shared brake (RJ13) is applied.

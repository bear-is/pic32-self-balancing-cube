# The Self Balancing Cube

**PIC32 · three reaction wheels · 10 ms control loop**

A 3D-printed cube that balances on any of the three edges around its balance corner, and on that corner, by spinning flywheels inside it. Built around a Microchip PIC32MZ for a microprocessors course.

![The cube balancing on its corner](site/assets/img/photo_corner.webp)

## How it works

Spinning a wheel one way pushes the cube the other way. Every 10 ms the PIC32 reads the IMU, works out which way is up, picks the nearest balance point (edge A, B, C or the corner) and sets the wheel speeds:

```
Speed = K1·error + K2·Δerror + K3·wheel speed
```

- **K1 · error** pushes back against gravity, a bit too hard, so it overshoots.
- **K2 · Δerror** (how fast the error is changing) damps the swing, like a shock absorber.
- **K3 · wheel speed** keeps the wheel from creeping up to full speed, so there is always push left.

The website explains it with diagrams, real tuning plots and a 3D simulator that runs the firmware's balancing logic.

## Hardware

PIC32MZ EF Starter Kit · LSM6DSO IMU · 3× Nidec 24H motors with 126 mm flywheels · Adafruit Bluefruit LE SPI Friend · 3S LiPo + LM7805 · 152 mm 3D-printed frame.

## Repository

| Path | What |
|---|---|
| `firmware/` | MPLAB X project for the PIC32: build steps, commands and pins in [firmware/README.md](firmware/README.md) |
| `site/` | The website, plain HTML/CSS/JS with no build step; `site/sim/` is the simulator |
| `tools/` | `inline_svgs.py` builds `site/index.html` from `tools/index.template.html`; `build_sim.py` builds `site/sim/index.html` |

Preview the site with `cd site && python3 -m http.server`. After editing the template or `tools/sim/`, rerun both scripts and commit the generated files.

## Credits

Frame, parts and control idea from [remrc/Self-Balancing-Cube](https://github.com/remrc/Self-Balancing-Cube) (ESP32/Arduino); thanks for sharing it. The PIC32 firmware is a separate implementation, written with help from AI assistants (Claude and Gemini). Inspired by the Cubli from ETH Zurich.

Spacecraft photo NASA/JPL-Caltech · wiring-diagram part art SparkFun (CC BY-SA 4.0) and Adafruit (CC BY-SA 3.0) · fonts Source Serif 4, Inter and JetBrains Mono (SIL Open Font License, texts in `site/assets/fonts/`) · three.js (MIT).

## Licence

Our own code, text and figures are released into the public domain under the [Unlicense](LICENSE). Third-party items keep their own terms: the wiring-diagram part art (SparkFun, Adafruit), the NASA photo, the fonts (SIL OFL) and three.js (MIT).

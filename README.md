# MSP432 Wall-Following Robot

Autonomous wall-following robot built on a **Texas Instruments MSP432P401R** LaunchPad with a
Robotis Dynamixel-based differential drive and three IR distance sensors. Written in bare-metal C
with no RTOS — everything runs off interrupts, timers, and a single cooperative loop in `main`.

This was my final project for **Programació d'Arquitectures Encastades (PAE)** at the
University of Barcelona.

## What it does

Drops the robot into an arbitrary arena and it finds the nearest wall, latches onto it, and
follows it indefinitely. It handles inside corners, outside corners, dead-ends, and sudden
obstacles without any map or global plan — pure reactive control.

- **Wall tracking** with a four-zone proportional controller on the side IR sensor.
- **Front obstacle avoidance** with three urgency levels (gentle nudge / medium turn / hard evasion).
- **Corner recovery**: when the tracked wall drops off, drive forward, then turn in to re-acquire.
- **Dead-end recovery**: 180° turn + swap the tracking side.
- **Runtime controls**: joystick flips which wall to hug, S2 is a hard-stop toggle.

## Hardware

| Part | Role |
| --- | --- |
| MSP432P401R LaunchPad | MCU (48 MHz ARM Cortex-M4F, running at 24 MHz here) |
| BOOSTXL-EDUMKII | Joystick, buttons, RGB LED, LCD |
| Robotis CM-510 + Dynamixel AX-12 (x2) | Motor controller + wheels |
| Robotis IR sensor array | Left / center / right distance readings |

Communication with the CM-510 is Dynamixel Protocol 1.0 over a half-duplex UART at ~500 kbps,
direction toggled on GPIO P3.0.

## Architecture

```
main.c
 └── init()                 // clocks, GPIO, timers, UART, LCD, IR threshold
 └── while(1):
      ├── leerSensor()      // one Dynamixel round-trip, returns L/C/R IR bytes
      ├── robotRoute()      // navigation state machine (see RobotDrivers.c)
      └── button handler    // edge-triggered menu + hard stop
```

The navigation is a small hierarchical state machine:

1. Mid-spin? Keep spinning, ignore sensors.
2. Front too close? Emergency spin. Three thresholds give three turn magnitudes.
3. Side wall disappeared? Corner recovery (forward, then turn).
4. Front blocked but not urgent? Dead-end: 180° and swap sides.
5. Otherwise: four-zone correction to stay inside the wall-follow band.

Interrupts used:
- **EUSCI_A2 RX**: byte-by-byte Dynamixel receive.
- **TimerA1 CCR0**: 1 ms tick used as a UART read timeout.
- **P3 / P4 / P5**: buttons + joystick (edge triggered, debounced in hardware).

## Build

Open the folder as a project in **Code Composer Studio 12+** with the MSP432 SDK and TI ARM
compiler installed. The linker command file (`msp432p401r.cmd`) and startup (`startup_msp432p401r_ccs.c`)
are bundled. `lib_PAE.lib` is the precompiled LCD/clock library from the course — header in
`lib_PAE.h`.

```
Target:        Texas Instruments MSP432P401R
Compiler:      TI ARM Compiler (ti-cgt-arm)
Optimization:  -O2
Clock:         24 MHz (DCO, via init_ucs_24MHz)
```

Flash over the on-board XDS110 debug probe.

## Files

| File | What's in it |
| --- | --- |
| `main.c` | Entry point, init call, main loop, button dispatch. |
| `RobotDrivers.c` / `.h` | Peripheral bring-up, Dynamixel protocol, navigation state machine. |
| `lib_PAE.h` / `.lib` | University-provided LCD + clock library (binary). |
| `startup_msp432p401r_ccs.c` | TI default vector table / reset handler. |
| `system_msp432p401r.c` | TI default SystemInit. |
| `msp432p401r.cmd` | Linker memory map. |
| `targetConfigs/` | CCS debug target setup. |

## Controls

| Input | Action |
| --- | --- |
| Joystick left / right | Switch wall to follow (left wall / right wall) |
| S1 (P5.1) | Cycle / confirm menu option |
| S2 (P3.5) | Toggle hard stop |

## Limitations / known issues

- No PID — the controller is a hand-tuned step function. Tuning constants live at the top of
  `RobotDrivers.c` (`WALL_THRESHOLD`, `FRONT_DANGER`, `CORNER_TURN_TIME`, etc.). Retune if you
  change surface, sensor, or wheel diameter.
- Some identifiers and LCD strings are still in Spanish/Catalan (`moverRobot`, `estructura`, `WALL_I`
  for *izquierda*, `WALL_D` for *derecha*). Not renamed so diffs against the course baseline stay small.
- `lib_PAE.lib` is a binary blob. If you don't have the header, the build won't resolve LCD symbols.

## Authors

- Anass Baki
- Zakaria Ait Moha

University of Barcelona, Faculty of Physics — PAE 2024/25.

## License

MIT — see `LICENSE`.

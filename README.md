# PAROL6 Leader Arm

A concise PlatformIO firmware for an Arduino Mega 2560 that reads potentiometers on a leader arm and controls six stepper-driven joints on a follower robot.

The firmware samples and filters leader poses using a One Euro Filter, queues them, and converts poses into synchronized multi-axis motion segments so the follower tracks the leader with low jitter and low latency.

## What this repository contains

```text
.
├── calibration/
│   ├── calibration.cpp        # Interactive serial calibration utility
│   └── README.md
├── demo/
│   ├── Leader-follow-demo1.mp4        # Longer demo video of the working robot
│   └── Leader-follow-demo2.mp4        # Short demo video
├── docs/
│   ├── README.md
│   ├── architecture.md        # Firmware structure and control flow
│   ├── setup.md               # Hardware/software setup and usage
│   └── calibration.md         # Calibration workflow and integration
├── hardware/
│   └── README.md              # Hardware documentation index and folder map
├── references/
│   ├── CHI2012-casiez.pdf     # One Euro Filter paper
│   └── README.md              # Reference notes and attribution
├── src/
│   ├── main.cpp               # Main leader-follow firmware
│   └── README.md
├── LICENSE
├── platformio.ini
└── README.md
```

The documentation is grouped by purpose rather than by file type:

- [`docs/`](docs/) contains the firmware guides and explanations,
- [`calibration/`](calibration/) contains the standalone calibration utility,
- [`references/`](references/) contains supporting papers and attribution,
- [`hardware/`](hardware/) contains the mechanical, fabrication, wiring, and media material for the leader arm build.

The hardware folder is intentionally split into themed subfolders so the CAD files, build photos, wiring diagrams, and print notes do not end up mixed together.

## See it working first

If you only want to know what this project actually *does* before reading any
code, watch the videos in the `demo/` folder. They show the leader arm
guiding the follower robot in real time and are the fastest way to understand
the goal of this firmware.

- [`demo/Leader-follow-demo1.mp4`](demo/Leader-follow-demo1.mp4) -
  longer demo of the working setup,
- [`demo/Leader-follow-demo2.mp4`](demo/Leader-follow-demo2.mp4) -
  short clip of the basic follower behaviour.

## Project summary

The project controls a small robot arm as a **follower**.
A manually actuated **leader arm** with potentiometers provides the input pose.
The firmware then:

1. reads the potentiometers on the leader arm,
2. converts raw ADC values to calibrated joint angles,
3. filters the signal with a **One Euro Filter**,
4. stores filtered poses in a short queue,
5. converts each queued pose into a synchronized multi-axis motion segment,
6. executes all joints on one shared timing base.

The important design choice is that this is **not** a naive joint-by-joint follower. The code tries to preserve the overall **shape of the motion** by synchronizing the axes in time.

## Why the firmware is structured around one `main.cpp`

The runtime firmware is intentionally kept in a single `src/main.cpp` file.

That choice was made to keep the active embedded program easy to open, inspect, and modify during lab work. The file is large, but the internal sections are clearly grouped:

- hardware and pin definitions,
- calibration data,
- filtering,
- queue handling,
- motion-segment generation,
- synchronized step execution,
- button handling,
- setup and main loop.

For future work, this can still be split into multiple modules, but for the current course project the priority was a **single readable runtime entry point** rather than a heavily abstracted architecture.

## Main files to understand first

### `src/main.cpp`
The normal application. This is the firmware that makes the robot follow the leader arm.

Read this file first if you want to understand:

- how the potentiometers are read,
- how raw values become angles,
- how the filter works,
- how latency is managed,
- how step pulses are generated,
- how synchronized multi-axis motion is implemented.

### `calibration/calibration.cpp`
A separate calibration utility.

This file is **not** part of normal runtime operation. It is uploaded temporarily when the potentiometer mapping needs to be recalibrated. After running it through the serial monitor, the generated calibration values are copied into `src/main.cpp`.

This workflow is documented in detail in:

- [`calibration/README.md`](calibration/README.md)
- [`docs/calibration.md`](docs/calibration.md)

## Control philosophy

A simple follower often updates every axis independently. That is easy to write, but it tends to distort the path when one joint is slower than the others.

This implementation uses another strategy:

- the leader pose is sampled at a fixed rate,
- filtered poses are placed in a short queue,
- the next pose is converted into a multi-axis step segment,
- the **slowest / most demanding axis** determines the common segment timing,
- other axes are distributed across the same event schedule with a DDA/Bresenham-style method.

That makes the motion closer to a coordinated robot move than to six unrelated axis updates.

A high-level view is:

```text
Leader arm potentiometers
-> ADC sampling + oversampling
-> raw-to-angle calibration mapping
-> One Euro Filter
-> short pose queue
-> synchronized motion-segment generation
-> timed step pulses on 6 axes
-> follower robot
```

## Why specific low-level choices were made

### Fast pin writes
`main.cpp` uses direct port access (`FastIOPin` + `fastWrite`) instead of relying only on `digitalWrite()` for the step and direction outputs.

This was done to:

- reduce software overhead,
- reduce timing jitter on step pulses,
- free CPU time for reading and filtering the leader arm,
- keep synchronized step generation more consistent.

### Faster ADC configuration
The code explicitly changes the ADC prescaler through `configureFastADC()`.

That is done because six analog channels are sampled repeatedly, often with oversampling. At the default ADC speed, analog reads consume too much time and increase latency and timing jitter. Running the ADC faster improves responsiveness of the teleoperation loop.

### Oversampling
Each potentiometer is read multiple times and averaged.

This reduces:

- ADC jitter,
- small electrical spikes,
- wiring noise,
- small short-lived disturbances.

### Hysteresis deadbands
Separate start and stop deadbands are used per axis.

This avoids a controller that constantly chatters around tiny errors when the leader is nearly still.

### Queue backlog limit
The queue is deliberately short and older samples are dropped when the robot cannot keep up.

That trade-off is important: in teleoperation, following a slightly less smooth but more recent target is usually preferable to executing a long backlog of outdated poses.

## Filter choice and reference

The leader-arm signal is filtered with a **One Euro Filter**.

The reason for that choice is practical:

- when the leader is almost still, stronger filtering suppresses visible jitter;
- when the leader moves quickly, the filter becomes less aggressive and reduces lag;
- the filter is computationally light enough for this embedded setup;
- the parameters are intuitive enough to retune for each joint.

Reference document included in this repository:

- [`references/CHI2012-casiez.pdf`](references/CHI2012-casiez.pdf)
- explanation and citation notes: [`references/README.md`](references/README.md)

## Acknowledgements and origin

This project was developed in the context of coursework at **KU Leuven**.

The robot platform used during development comes from the lab of **Koert Bruggeman**. We would like to acknowledge and thank him for making the robots available in the lab environment.

This code base was also started from earlier work related to the **PAROL6** robot. The original starting point and parts of the broader control approach trace back to code written by **Koert Bruggeman** for the PAROL6 platform. The present version has been adapted substantially for this project, but that origin should remain acknowledged.

## Future hardware documentation

The hardware documentation is already separated into a dedicated folder tree.
Start with [`hardware/README.md`](hardware/README.md) for the folder map and the recommended reading order.

The hardware area currently covers:

- CAD and mechanical models,
- STL and print-ready exports,
- wiring and connection schemes,
- potentiometer and encoder references,
- assembly photos and videos,
- limit-angle documentation,
- external websites and design notes.

## Future improvements

The current firmware is a working baseline, not a finished product. After the
last round of testing, the most realistic next steps are:

### Reduce residual shaking (hardware-side, highest impact)

The robot can still shake a little, especially on slow leader motion. The
working hypothesis is that this is dominated by the leader-arm sensing path
rather than by the motion controller itself. The Arduino Mega 2560's built-in
ADC is the slowest element in that loop: with six potentiometer channels and
oversampling, it cannot always sample fast enough to keep up with quick
operator motion, and it is also sensitive to electrical noise.

Realistic upgrades, roughly in order of expected impact:

- **Better potentiometers** (low-noise multi-turn types), or replacing them
  altogether with **magnetic absolute encoders** such as AS5600. This is the
  single change most likely to reduce visible jitter.
- **Cleaner wiring**: shorter leads, shielded cabling, twisted pairs for the
  analog signals, and a proper common ground between leader, controller, and
  power supply.
- **A faster microcontroller** (Teensy 4.x, RP2040, STM32, ESP32, …) with a
  faster ADC, DMA-based sampling, or a dedicated external ADC. This removes
  the current sampling-rate ceiling.
- **Better-tuned stepper drivers and motors** so the cruise step delays in
  `main.cpp` can be lowered safely. Several axes still cannot run at the
  speed they could mechanically reach, which is visible as the robot lagging
  slightly behind a fast leader move.

### Filtering improvements (software-side)

The current One Euro filter is light, well-suited to embedded hardware, and
adapts smoothly to motion speed. It is a good baseline. Future revisions
could explore:

- a small **Kalman-style filter** with an explicit position+velocity model,
- a **Savitzky–Golay** or polynomial smoother for very smooth offline-style
  motion when small added latency is acceptable,
- an explicit **median pre-filter** at the ADC stage to suppress single-sample
  spikes before they enter the One Euro filter.

### Filter and speed tuning are robot-specific

All deadbands, One Euro parameters, and step-delay arrays in `main.cpp` were
tuned by hand for *this specific* leader arm and *this specific* follower
robot. They are exposed as per-axis arrays exactly so future students can
re-tune them. If this firmware is ported to a different robot, expect to
retune those values rather than copying them blindly: they depend on the
mass and friction of each link, the gear ratios per joint, and the noise
level of the analog input chain on that build.

### Other software-side improvements

- **Closed-loop feedback** with encoders so the software angle estimate
  cannot silently drift if a step is missed under load.
- **Persistent calibration** in EEPROM or flash, so the manual copy-paste
  step from `calibration/calibration.cpp` to `src/main.cpp` becomes optional.
- **Splitting `main.cpp` into headers** once the project is extended further,
  to keep maintenance manageable.
- **Serial telemetry / data logging** for diagnosing tuning problems and
  plotting the system response.

A more detailed, stage-aware version of these notes lives in
[`docs/architecture.md`](docs/architecture.md), under "Future improvements".

## Getting started

1. Install PlatformIO.
2. Open the project on a machine with the Arduino Mega 2560 connected.
3. Review the setup notes in [`docs/setup.md`](docs/setup.md).
4. If necessary, run the calibration workflow documented in [`docs/calibration.md`](docs/calibration.md).
5. Build and upload `src/main.cpp` as the normal runtime application.

## Documentation structure

The documentation is intentionally split by purpose:

- `README.md` gives the project overview, repository structure, acknowledgements, and startup path.
- `docs/architecture.md` contains the **stage-by-stage control explanation** of the runtime firmware.
- `docs/calibration.md` contains the calibration workflow.
- `docs/setup.md` contains practical setup and usage notes.
- `hardware/` is reserved for CAD, STL files, print notes, and future model documentation.

If you want to understand **why the queue exists, why synchronized segments are used, and how the motion pipeline is built**, start with [`docs/architecture.md`](docs/architecture.md).

## Documentation map

- [`docs/setup.md`](docs/setup.md) - how to set up and run the project
- [`docs/architecture.md`](docs/architecture.md) - how the firmware is built internally
- [`docs/calibration.md`](docs/calibration.md) - how calibration works and how values are transferred
- [`src/README.md`](src/README.md) - notes specific to the runtime firmware
- [`calibration/README.md`](calibration/README.md) - notes specific to the calibration utility
- [`references/README.md`](references/README.md) - filter source and project acknowledgements
- [`hardware/README.md`](hardware/README.md) - placeholder for model/STL/print documentation

## License

This repository is released under the **MIT License**.
See [`LICENSE`](LICENSE).

# `src/` - runtime firmware

This folder contains the main runtime firmware:

- [`main.cpp`](main.cpp)

## Purpose

`main.cpp` is the actual leader-follow application.
It is the program that should be uploaded for normal use after calibration values have been set.

## What the runtime firmware does

The control pipeline is:

```text
analog leader input
-> oversampling
-> ADC-to-angle mapping
-> One Euro filtering
-> target queue
-> synchronized segment generation
-> step pulse output to the robot
```

## Main internal blocks in `main.cpp`

- pin and hardware configuration,
- joint calibration definitions,
- fast ADC setup,
- fast digital output helpers,
- One Euro filter,
- leader sample queue,
- synchronized motion segment generation,
- segment execution,
- button and emergency-stop handling.

## Important practical note

In the checked-in version of `main.cpp`, all six entries of `leaderAxisEnabled[]`
are set to `true`, so the firmware drives the full 6-DOF arm by default.
If you are testing only a partial build (for example a leader arm with only
the first four joints wired), individual axes can be disabled there without
changing the rest of the firmware.

## Tuning entry points

The most useful per-axis tuning arrays are grouped near the top of `main.cpp`:

- `LEADER_START_DEADBAND_DEG_AXIS[]` and `LEADER_STOP_DEADBAND_DEG_AXIS[]`
  (hysteresis: how much leader motion is required before an axis starts
  following, and below what error it stops again),
- `ONE_EURO_MIN_CUTOFF_HZ[]`, `ONE_EURO_BETA[]`, `ONE_EURO_D_CUTOFF_HZ[]`
  (per-axis One Euro filter tuning),
- `LEADER_START_STEP_DELAY_US[]` and `LEADER_CRUISE_STEP_DELAY_US[]`
  (acceleration ramp and top speed for each axis),
- `LEADER_RAMP_STEPS`, `LEADER_QUEUE_CAPACITY`, `LEADER_QUEUE_MAX_BACKLOG`
  (overall motion smoothness vs. latency).

A short reminder for porting: these values were tuned by hand for *this
specific* leader-follower build. When the same firmware is used on a
different robot, expect to retune them. See the future-improvements section
in [`../docs/architecture.md`](../docs/architecture.md) for the reasoning.

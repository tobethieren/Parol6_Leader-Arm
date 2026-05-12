# Setup and usage

This document explains how to prepare the project, calibrate it, and run the leader-follow firmware.

## 1. Hardware required

Minimum setup:

- Arduino Mega 2560,
- follower robot with 6 stepper-controlled joints,
- 6 potentiometers on the leader arm,
- suitable stepper drivers wired to the configured pulse and direction pins,
- enable line for the drivers,
- at least buttons A and B,
- emergency-stop input,
- USB connection for programming and serial output.

## 2. Software required

- PlatformIO,
- a serial monitor at `115200` baud,
- a development environment such as VS Code with the PlatformIO extension.

## 3. PlatformIO configuration

The repository is currently configured for:

- `platform = atmelavr`
- `board = megaatmega2560`
- `framework = arduino`

See [`../platformio.ini`](../platformio.ini).

## 4. Normal workflow

There are two code paths in this repository:

### Runtime firmware

- file: [`../src/main.cpp`](../src/main.cpp)
- purpose: normal leader-follow operation

### Calibration utility

- file: [`../calibration/calibration.cpp`](../calibration/calibration.cpp)
- purpose: generating the potentiometer-to-angle mapping values

The runtime firmware is the firmware you normally keep on the board.
The calibration utility is uploaded only when recalibration is needed.

## 5. Uploading the runtime firmware

From the project root:

```bash
pio run -t upload
```

If you prefer, you can also build first:

```bash
pio run
```

## 6. Enabling leader control

After startup, the firmware prints status information over serial.
The main runtime behavior is:

1. place leader arm and follower robot in a matching pose,
2. press **button A**,
3. the firmware synchronizes its software angle state to the current leader pose,
4. the drivers are enabled,
5. leader-follow control starts.

Button behavior in the current code:

- **button A**: enable leader-follow mode after matching the start pose,
- **button B**: resynchronize while running,
- **E-stop**: disable control, stop the current segment, and clear queued motion.

## 7. Important implementation notes for operation

### Drivers and enable logic
The code uses one shared enable pin:

- `enPin = 34`

Check your driver wiring carefully before powering the robot.

### Pulse and direction outputs
The six stepper channels use:

- pulse pins `22, 24, 26, 28, 30, 32`
- direction pins `23, 25, 27, 29, 31, 33`

These values are defined in `main.cpp` and should match the final wiring.

### Analog leader inputs
The current leader-arm potentiometer inputs are:

- `A2` base
- `A3` shoulder
- `A4` elbow
- `A5` ulna
- `A6` wrist
- `A7` fingers

## 8. First things to verify on a new setup

Before a full run, verify:

1. every joint moves in the expected direction,
2. calibration values are valid for the current hardware,
3. mechanical limits do not exceed the configured angle mapping,
4. the emergency stop line works,
5. axis-enable flags reflect the build you actually want to test.

After the most recent round of testing, all six axes are enabled in the
checked-in version of `leaderAxisEnabled[]` (see [`../src/main.cpp`](../src/main.cpp)).
If you are temporarily working with only a partial build of the leader arm,
you can disable individual axes there by setting their entry to `false`.

## 9. Common issues

### The robot moves in the wrong direction
The most likely causes are:

- reversed calibration angle order,
- reversed motor direction wiring,
- changed mechanical mounting,
- different reference zero position than during calibration.

Check the calibration mapping first. Swapping `angleMinDeg` and `angleMaxDeg`
in the relevant `JointCalibration` line (or recalibrating with the joint
moving in the inverted sense) is usually enough.

### The robot shakes / jitters when the leader is still
This is the most common visible problem and is almost always caused by the
analog input chain rather than by the motion logic. Check:

- potentiometer quality and wiring,
- grounding and power-supply stability,
- the per-axis deadbands `LEADER_START_DEADBAND_DEG_AXIS[]` and
  `LEADER_STOP_DEADBAND_DEG_AXIS[]`,
- the One Euro filter tuning per axis
  (`ONE_EURO_MIN_CUTOFF_HZ`, `ONE_EURO_BETA`, `ONE_EURO_D_CUTOFF_HZ`),
- whether `LEADER_ADC_SAMPLES` is sufficient for your noise level.

If shaking persists after tuning, this is most likely a hardware limit. See
the **Future improvements** section in [`../README.md`](../README.md) for the
hypothesis that the Mega's ADC is the bottleneck, and for hardware upgrade
suggestions (better potentiometers, shielded wiring, faster controller).

### The robot lags behind the leader on fast moves
Check:

- ADC speed configuration (`configureFastADC()` should be called from
  `setup()`),
- queue backlog limit (`LEADER_QUEUE_MAX_BACKLOG`),
- filter parameters (too low `ONE_EURO_MIN_CUTOFF_HZ` adds visible lag),
- per-axis cruise speed (`LEADER_CRUISE_STEP_DELAY_US[j]`),
- mechanical friction or torque limits that force a slower cruise interval.

Several axes still have a deliberately conservative `LEADER_CRUISE_STEP_DELAY_US`
to stay clear of missed steps on the current hardware. Lowering those values
makes the robot faster, but should be done one axis at a time with verification.


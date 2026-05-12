# Calibration workflow

This project uses a separate calibration utility rather than embedding calibration interaction inside the runtime follower firmware.

That choice keeps `src/main.cpp` focused on the actual teleoperation loop while still allowing the potentiometer mapping to be recalculated whenever the mechanics change.

## Files involved

- calibration utility: [`../calibration/calibration.cpp`](../calibration/calibration.cpp)
- runtime firmware: [`../src/main.cpp`](../src/main.cpp)
- calibration folder notes: [`../calibration/README.md`](../calibration/README.md)

## What calibration produces

For each axis, the calibration utility determines four values:

- `rawMin`
- `rawMax`
- `angleMinDeg`
- `angleMaxDeg`

These values define the linear mapping from potentiometer reading to physical joint angle.

In the runtime firmware this appears as the `JointCalibration` structure.

## Why calibration is separate

The normal follower firmware should remain simple and predictable during runtime.

Calibration is a maintenance/setup task, not an operational control task. Keeping it in a separate file has a few advantages:

- easier serial interaction,
- less clutter in the runtime program,
- lower risk of accidental calibration changes during normal operation,
- clearer calibration workflow.

## How the interactive calibration works

For every axis, the program asks the operator to move the joint to two known
mechanical end positions. The on-screen prompts are in Dutch and include the
axis number, for example *"Draai de basis (as 1) volledig met de klok mee en
druk Enter."*

The general sequence is:

1. upload `calibration/calibration.cpp` to the Mega,
2. open the serial monitor at `115200` baud and set the line ending to
   `Newline` or `Both NL & CR`,
3. follow the prompts for the current axis,
4. move to the first requested position and press Enter,
5. move to the second requested position and press Enter,
6. repeat for all six axes.

The code then ensures that:

- the stored raw range is ordered as `rawMin < rawMax`,
- the matching physical angle values stay paired with the raw values, even if
  the potentiometer happens to be wired in reverse.

## How the results are transferred into runtime code

The current workflow is manual by design:

1. run `calibration/calibration.cpp`,
2. wait for the `KOPIEER DEZE CALIBRATIE` block to be printed at the end,
3. copy the generated `JointCalibration ... = {...};` lines,
4. paste the updated values over the corresponding lines in `src/main.cpp`,
5. upload `src/main.cpp` again.

The labels printed by the calibration utility match the variable names used
in `main.cpp` exactly, so no renaming is needed:

- `BaseCal`
- `ShoulderCal`
- `ElbowCal`
- `UlnaCal`
- `WristCal`
- `FingersCal`

A future improvement would be to keep these values
in EEPROM so calibration becomes persistent — see the future-improvements
section in [`../README.md`](../README.md).

## When recalibration is needed

Recalibration is recommended when:

- a potentiometer is replaced,
- linkage geometry changes,
- zero positions are modified,
- the same code is moved to another mechanical build,
- a joint starts moving in the wrong range or with the wrong direction.

## Good practice after calibration

After updating the values in `main.cpp`:

1. upload the runtime firmware,
2. start with a safe pose and low-risk motion,
3. verify each axis separately,
4. confirm direction and range before enabling full movement.

## Notes for future improvements

A future revision could store calibration persistently or read it from a separate configuration layer. For the current repository, however, the explicit copy step has the advantage that the active runtime calibration remains visible directly in the source code being executed.

# `calibration/` - interactive calibration utility

This folder contains the standalone calibration program:

- [`calibration.cpp`](calibration.cpp)

## Purpose

This file is used only to determine the potentiometer-to-angle mapping for each leader-arm axis.
It is not meant to remain the active firmware during normal robot operation.

## How it is used

1. temporarily upload `calibration.cpp` instead of `src/main.cpp`,
2. open the serial monitor at `115200` baud,
3. follow the interactive Dutch prompts on screen — for every axis you will
   be asked to move that joint to two known mechanical end positions and
   press Enter,
4. when all six axes are done, the program prints a block of
   `JointCalibration ... = {...};` lines under a `KOPIEER DEZE CALIBRATIE`
   header,
5. copy those lines and paste them over the corresponding lines in
   [`../src/main.cpp`](../src/main.cpp) (look for `BaseCal`, `ShoulderCal`,
   `ElbowCal`, `UlnaCal`, `WristCal`, `FingersCal`),
6. upload `src/main.cpp` again as the normal runtime firmware.

The variable names printed by the calibration utility are deliberately the
same as the ones expected by `main.cpp`, so the copy-paste step does not
require any renaming.

## Why this folder exists separately

Keeping calibration separate from runtime control makes the project easier to understand:

- `src/main.cpp` stays focused on teleoperation,
- calibration remains a guided setup task,
- recalibration can be done without touching the runtime logic first.

For a more complete explanation, see [`../docs/calibration.md`](../docs/calibration.md).

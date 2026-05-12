# Firmware architecture

This document explains the control structure of [`src/main.cpp`](../src/main.cpp).

The runtime firmware is intentionally kept in a single file, but conceptually it is built as a **pipeline**. That pipeline matters more than the file count: the quality of the follower behavior comes from how sensing, filtering, buffering, timing, and step generation are combined.

This is therefore the best place to explain the system **stage by stage**.

## High-level idea

The goal of this controller is **not** to make each joint react independently as fast as possible.
The real goal is to make the follower robot reproduce the **same motion shape** as the leader arm as closely as possible.

A naive follower often works like this:

1. read one leader axis,
2. move one robot axis,
3. repeat for the next axis,
4. let each joint effectively solve its own timing problem.

That can work, but it easily distorts the path through space:

- one axis may move faster than another,
- one axis may reach its target earlier,
- the combined robot motion no longer matches the same spatial trajectory very well.

This project uses a different strategy:

- leader positions are sampled and filtered,
- filtered poses are stored in a short queue,
- each queued pose is turned into a **short synchronized motion segment**,
- the slowest or most demanding axis determines the timing of that segment,
- the other axes are scaled to the same event schedule.

That design is the main reason the robot follows the **shape of the motion** better than a simple axis-by-axis follower.

## Pipeline overview

```text
Leader arm potentiometers
-> ADC sampling + oversampling
-> ADC-to-angle calibration mapping
-> One Euro Filter per joint
-> short queue of filtered target poses
-> hysteresis-based motion decision
-> synchronized motion-segment generation
-> timed step distribution over all active axes
-> follower robot motion
```

---

## Stage 1 - Hardware and raw sensing

```text
[ Leader Arm Joint ] ---> (Physical movement)
         │
         ▼
[ Potentiometer ] ------> Analog voltage
         │
         ▼
[ Arduino ADC ] --------> Raw ADC value
```

Each leader joint is measured with a potentiometer connected to an analog input on the Arduino Mega.
The ADC converts the measured voltage into a raw reading.

At this stage the signal is still not suitable as a robot command. It is affected by:

- electrical noise,
- ADC jitter,
- wiring and supply ripple,
- small hand tremor,
- analog variation when switching channels.

The first job of the firmware is therefore not motion generation yet, but obtaining a stable enough estimate of the leader pose.

---

## Stage 2 - Raw signal conditioning

The code reads the analog channels with `readOversampledAnalog()`.

Important details in the implementation:

- the ADC is configured faster than the Arduino default using `configureFastADC()`,
- each channel is sampled multiple times,
- samples are averaged,
- a dummy read is performed after channel switching so the ADC can settle.

### Why the ADC is accelerated

With six analog channels, repeated leader sampling, and filtering, the default Arduino ADC settings create unnecessary latency.
The faster ADC configuration is used to:

- reduce sensing delay,
- keep the teleoperation loop responsive,
- reduce the chance that slow analog acquisition interferes with motion timing.

### Why oversampling is used

Oversampling does not magically improve the sensor, but it does reduce small short-lived disturbances.
That helps suppress:

- random ADC jitter,
- tiny spikes,
- small electrical disturbances.

This is especially useful in a teleoperation setup where visible micro-jitter quickly becomes annoying in the robot motion.

---

## Stage 3 - ADC-to-angle mapping

The oversampled raw ADC readings are converted into joint angles.

This is done with the calibration mapping stored in `JointCalibration`:

- `minADC`,
- `maxADC`,
- `minAngle`,
- `maxAngle`.

The helper `rawToAngleDeg()` performs a clamped linear interpolation from ADC space to angle space.

This stage is essential because the controller should reason in **joint angles**, not in raw ADC counts.
Future calibration changes therefore affect how the leader is interpreted, without changing the rest of the motion logic.

---

## Stage 4 - One Euro Filter

After mapping, each active joint angle is filtered with a **One Euro Filter**.

Relevant implementation blocks in `main.cpp`:

- `oneEuroAlpha()`,
- `lowPassFilterStep()`,
- `oneEuroFilterStep()`.

The filter keeps internal state for:

- filtered position,
- filtered derivative,
- initialization state.

### Why this filter was chosen

This project is a leader-follow teleoperation problem, so there is always a trade-off between:

- **stability**: remove jitter when the leader is still,
- **responsiveness**: avoid excessive lag during real motion.

A fixed heavy low-pass filter improves stability but makes the robot feel slow.
A very light filter reduces lag but passes too much jitter.

The One Euro Filter is a practical compromise because:

- near standstill, it smooths strongly,
- during fast motion, it opens up and reduces lag,
- it is computationally light enough for an Arduino-class controller,
- it is easy to retune per axis.

See [`../references/README.md`](../references/README.md) for the included reference to the original paper.

---

## Stage 5 - Queue-based pose buffering

This is one of the most important design choices in the whole project.

Filtered leader poses are **not executed immediately** as one direct jump.
Instead, the controller captures them at a fixed period and stores them in a short ring buffer.

Relevant settings in the current code include:

- `LEADER_CAPTURE_PERIOD_US`,
- `LEADER_QUEUE_CAPACITY`,
- `LEADER_QUEUE_MAX_BACKLOG`.

### Why there is a queue at all

The queue is not there as a generic software convenience. It is there to preserve the **temporal order of the motion**.

Without a queue, the robot would constantly chase only the newest filtered target.
That tends to create:

- jerky corrections,
- poor consistency between axes,
- distortion of the path through space,
- behavior where a faster axis gets ahead while a slower axis lags behind.

The queue solves that by preserving a short motion history:

- leader poses are recorded in sequence,
- the robot processes them in the same sequence,
- each pose becomes a short synchronized segment,
- the resulting robot motion stays closer to the original leader movement.

### Why this matters for motion shape

The design intent is not only “reach the same pose eventually”.
The intent is also “move through approximately the same intermediate shapes in the same order”.

That matters because the robot motion is spatial:

- if one axis is faster and another is slower,
- and both are updated independently,
- the robot can pass through the wrong intermediate positions,
- so the path through the air becomes visibly distorted.

By buffering leader poses and converting them into synchronized segments, the controller better preserves the **shape of the trajectory** rather than only the final endpoint.

### Why old samples may be dropped

The queue is deliberately short.
If the robot cannot physically keep up, a long backlog becomes counterproductive because the robot would end up following stale motion with increasing delay.

The backlog limiter therefore keeps latency under control:

- once too many samples are waiting,
- the oldest ones are discarded,
- the controller stays closer to the current operator motion.

That is a conscious trade-off:

- perfect replay of every old target is sacrificed,
- in exchange for lower perceived delay and more useful live teleoperation.

---

## Stage 6 - Hysteresis and motion decision

Not every tiny difference between the filtered leader angle and the current robot estimate should produce movement.

The code therefore uses hysteresis with:

- start deadband,
- stop deadband,
- `axisMoving[]` state.

The logic is:

- an axis only starts moving when the error becomes large enough,
- once moving, it only stops when the error becomes smaller than a lower threshold.

### Why this is needed

Without hysteresis, the controller would chatter around tiny errors caused by:

- sensor noise,
- very small hand tremor,
- tiny calibration mismatch,
- quantization effects.

The hysteresis gate therefore prevents constant nervous micro-corrections.

---

## Stage 7 - Synchronized motion-segment generation

The core motion-building logic lives in `startMotionSegment()`.

For each queued target pose, the controller:

1. checks which axes actually need motion,
2. computes the angular error for every active axis,
3. converts angle error into step counts,
4. finds the dominant axis,
5. computes one shared timing interval,
6. stores the segment description for execution.

### Why the segment is synchronized

This is the heart of the project.

If every axis were allowed to run on its own timing, the robot would not move as one coordinated system.
Instead, the segment is built so that:

- the most demanding axis determines the segment timing,
- the other axes are distributed across the same event schedule,
- all active joints therefore participate in one coordinated move.

This is exactly the mechanism that helps preserve motion shape.

---

## Stage 8 - Step scheduling and pulse generation

The segment is executed in `serviceMotionSegment()`.

The code uses a DDA/Bresenham-style distribution method:

- every axis has a step demand,
- all axes share the same global event timeline,
- at each event the code decides which axes need a step,
- required step pins are pulsed together.

Typical pulse sequence:

1. set required step pins HIGH,
2. wait for `LEADER_PULSE_WIDTH_US`,
3. set them LOW,
4. update step counters,
5. schedule the next event.

This keeps all axes tied to one common timing base instead of six independent micro-schedulers.

### Numerical example of the DDA distribution

Suppose a segment requires the following step counts:

- axis 1: 5 steps
- axis 2: 3 steps
- axis 3: 2 steps

The dominant axis has `dominantSteps = 5`. We execute exactly `dominantSteps` events; the dominant axis steps on every event and the other axes' steps are distributed across those events.

The distribution can be implemented with a simple accumulator (Bresenham-like) algorithm:

Pseudocode:

```
dominant = index_of_axis_with_max_steps()
for each non-dominant axis j: acc[j] = 0
for event = 1..dominantSteps:
  step(dominant)
  for each non-dominant axis j:
    acc[j] += steps[j]
    if acc[j] >= dominantSteps:
      step(j)
      acc[j] -= dominantSteps
```

Using this rule with the example numbers produces the following step schedule (showing which axes step on each event):

| Event | Axis 1 | Axis 2 | Axis 3 |
|:-----:|:------:|:------:|:------:|
| 1 | yes | no | no |
| 2 | yes | yes | no |
| 3 | yes | no | yes |
| 4 | yes | yes | no |
| 5 | yes | yes | yes |

Interpretation:

- Axis 1 (dominant) steps on every event (5 steps total).
- Axis 2 steps on events 2, 4 and 5 (3 steps total).
- Axis 3 steps on events 3 and 5 (2 steps total).

This method keeps a single global event clock while ensuring each axis performs exactly its requested number of steps, and it distributes steps as evenly as possible across the dominant axis's timeline.

---

## Stage 9 - Software state update

The robot state is tracked in software through arrays such as:

- `curAngle[]`,
- `dirState[]`,
- filter state arrays,
- queue indices and counters,
- the active motion `segment`.

This means the current implementation is still **open-loop**:

- the controller estimates robot joint position from commanded steps,
- it does not read true joint feedback from encoders.

That is important for anyone extending the project: if steps are missed mechanically, the software position estimate does not automatically correct itself.

---

## Stage 10 - Operator control and safety

The runtime loop also contains the surrounding operating logic:

- startup synchronization with button A,
- runtime resynchronization with button B,
- emergency stop handling.

The emergency stop logic disables leader control, cancels the active segment, and clears the queue.

That behavior is important because the queue and active segment together define pending robot motion. A stop should therefore clear both the current move and the buffered continuation.



## Current limitations and extension points

After the final round of testing, the runtime firmware works end-to-end with all
six axes enabled. The points below are the known limitations to keep in mind,
plus the directions where this controller can
realistically be improved further.

### Known limitations

- Runtime configuration, calibration, and tuning all live in one `main.cpp`
  file. That keeps the project easy to read on a resource-constrained embedded
  target, but it does not scale to a much larger system.
- Calibration values are copied manually from
  [`../calibration/calibration.cpp`](../calibration/calibration.cpp) into
  `main.cpp`. There is no persistent storage in EEPROM or on a host PC.
- The controller is **open loop**: robot joint position is estimated only from
  the steps that the firmware itself has commanded. If the mechanics skip a
  step under load, the software estimate will silently drift.
- Some axes do **not** yet run at the maximum speed they could mechanically
  handle. That can become visible as the robot lagging slightly behind a fast
  leader motion. Those axes can be tuned further by lowering
  `LEADER_CRUISE_STEP_DELAY_US[j]` and re-validating that no steps are
  missed and that motion stays smooth.
- The robot can still show small visible shaking, especially during slow
  motion. The current best hypothesis is that this is dominated by the leader
  arm's analog input chain (potentiometers + ADC sampling rate + wiring noise)
  rather than by the motion controller itself. See "Hardware-side improvements"
  below.

See [`../README.md`](../README.md) for the high-level future-improvements
section that summarises these points for a wider audience.

---

## Future improvements

The current implementation is a usable baseline, not a final design. The
sections below collect the most realistic next steps, grouped by where the
improvement would actually live.

### Hardware-side improvements

Most of the residual jitter and shaking that is still visible on the robot is
believed to come from the leader-arm sensing path, not from the motion
controller itself. Concretely:

- **Better potentiometers.** The current potentiometers are inexpensive and
  have visible electrical noise. Higher-quality, low-noise multi-turn
  potentiometers, or a non-contact alternative such as magnetic absolute
  encoders (e.g. AS5600), would give a much cleaner input signal and
  therefore a much steadier follower motion.
- **Cleaner wiring.** Long, thin, unshielded wires from the potentiometers to
  the Mega pick up electrical noise and capacitive coupling. Shorter wires,
  shielded cabling, twisted pairs for the analog signals, and a clean common
  ground would help noticeably.
- **More capable controller.** The Arduino Mega 2560 ADC is the slowest
  element in the leader-arm sampling loop. Even with the prescaler reduced,
  six channels with oversampling consume a significant share of CPU time. A
  more powerful microcontroller (Teensy 4.x, RP2040, STM32, ESP32, …) with
  a faster ADC, DMA-based sampling, or external high-resolution ADCs would
  remove this bottleneck and is the most direct way to reduce the residual
  shaking.
- **Better stepper drivers / motor sizing.** Some axes do not yet run at the
  speed they could mechanically reach. Better-tuned drivers, correct current
  limits, and motors that are not running near their pull-out torque would
  make it safe to lower the cruise step delays in `main.cpp` and reduce
  follower lag.

### Filtering improvements

The One Euro filter currently used in `main.cpp` is a deliberate choice and
behaves well as a baseline. It is light enough to run on the Mega and exposes
intuitive parameters per axis. For a future revision, filtering could still be
extended in several useful directions:

- A **Kalman-style filter** that uses a simple kinematic motion model
  (position + velocity + estimated acceleration) instead of a pure low-pass
  derivative. With reasonable noise tuning this would handle short signal
  outliers more gracefully than One Euro.
- A **Savitzky–Golay or polynomial smoother** as an alternative when the
  motion needs to be very smooth and a small fixed delay is acceptable.
- An explicit **median pre-filter** at the ADC stage to suppress single-sample
  ADC spikes before the One Euro filter sees them.

These options are listed as future ideas, not as required upgrades. For most
typical leader-follower use, the current One Euro filter is already a good fit.

### Filter tuning is robot-specific

The current `ONE_EURO_MIN_CUTOFF_HZ`, `ONE_EURO_BETA`, `ONE_EURO_D_CUTOFF_HZ`,
`LEADER_START_DEADBAND_DEG_AXIS`, `LEADER_STOP_DEADBAND_DEG_AXIS`,
`LEADER_START_STEP_DELAY_US`, and `LEADER_CRUISE_STEP_DELAY_US` values were
tuned by hand for *this specific* leader arm and *this specific* follower
robot. They are deliberately exposed as per-axis arrays so they are easy to
re-tune.

If this firmware is ported to a different robot, those values should not be
copied blindly. Expect to retune them, because the right setting depends on:

- the mass and inertia of each link,
- the gear ratios on each joint (already encoded per axis in `dl[]`),
- the friction and back-drive characteristics of the joint,
- the noise level of the potentiometer / ADC chain in that build,
- the operator's typical movement speed.

A future version of this project could include a small calibration helper that
runs a known motion profile on each axis and suggests starting values, but for
now the tuning workflow is manual.

### Software-side improvements

Beyond filtering and tuning, the firmware itself can also evolve:

- **Closed-loop feedback.** Adding an encoder per axis (or absolute joint
  sensors) and using that signal to correct the software angle estimate would
  remove the open-loop drift mentioned above.
- **Persistent calibration.** Storing `JointCalibration` values in EEPROM or
  in flash would remove the manual copy-and-paste workflow between
  `calibration/calibration.cpp` and `src/main.cpp`.
- **Configuration headers.** Splitting `main.cpp` into a small set of headers
  (`config.h`, `filters.h`, `motion.h`, …) once the project grows would make
  long-term maintenance easier without changing the runtime behaviour.
- **Serial telemetry / data logging.** Streaming filtered angles, segment
  intervals, queue depth, and step counts over USB would make it much easier
  to diagnose tuning problems, missed steps, or lag, and would make it easy to
  plot the system response.
- **Smarter motion planner.** The current segment-per-leader-sample approach
  is robust and easy to reason about, but a future version could blend
  consecutive segments instead of strictly finishing each one before starting
  the next, which would further reduce visible micro-stops on continuous
  motion.

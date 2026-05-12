#include <Arduino.h>
#include <math.h>

//Definitions
constexpr float PI_F = 3.14159265f;

//axis drivers
#define pulPin1 22 //pulses
#define dirPin1 23 //direction
#define pulPin2 24 //pulses
#define dirPin2 25 //direction
#define pulPin3 26 //pulses
#define dirPin3 27 //direction
#define pulPin4 28 //pulses
#define dirPin4 29 //direction
#define pulPin5 30 //pulses
#define dirPin5 31 //direction
#define pulPin6 32 //pulses
#define dirPin6 33 //direction

//enable pin
#define enPin 34

//pins as array
const uint8_t pulPin[6] = {pulPin1, pulPin2, pulPin3, pulPin4, pulPin5, pulPin6};
const uint8_t dirPin[6] = {dirPin1, dirPin2, dirPin3, dirPin4, dirPin5, dirPin6};

// Fast (direct-port) access for step/dir pins (much faster than digitalWrite()).
// This reduces jitter and frees CPU time for reading the leader arm.
struct FastIOPin {
  volatile uint8_t* out;
  uint8_t mask;
};

FastIOPin pulFast[6];
FastIOPin dirFast[6];

inline void fastWrite(const FastIOPin& pin, uint8_t value) {
  if (value) *pin.out |= pin.mask;
  else *pin.out &= (uint8_t)~pin.mask;
}

//button pins
#define buttonPinA 2
#define buttonPinB 3
#define buttonPinC 4
#define EStopPin 35
#define joystickXPin A0
#define joystickYPin A1

//current Joint angles (degrees)
float curAngle[6];

//states of the direction
uint8_t dirState[6];

//reductions
//degrees per pulse (= 360° / 200 pulses per revolution / microstepping / gear ratio)
const float dl0 = 360.0f / 200.0f / 32.0f / 96.0f * 15.0f;      //32 microsteps, belt i = 96/15   (0.008789°/pulse)
const float dl1 = 360.0f / 200.0f / 32.0f / 20.0f;               //32 microsteps, gearbox i=20     (0.002813°/pulse)
const float dl2 = 360.0f / 200.0f / 32.0f / 20.0f / 38.0f * 42.0f; //32 microsteps, gearbox i= 20 and belt i = 38/42 (0.003109°/pulse)
const float dl3 = 360.0f / 200.0f / 32.0f / 48.0f * 12.0f;      //32 microsteps, belt i = 48/12   (0.014063°/pulse)
const float dl4 = 360.0f / 200.0f / 32.0f / 48.0f * 12.0f;      //32 microsteps, belt i = 48/12   (0.014063°/pulse)
const float dl5 = 360.0f / 200.0f / 32.0f / 10.0f;               //32 microsteps, gearbox i=10     (0.005625°/pulse)
const float dl[6] = {dl0, dl1, dl2, dl3, dl4, dl5};

// =============================
// LEADER ARM SETUP
const uint8_t PotBase     = A2;
const uint8_t PotShoulder = A3;
const uint8_t PotElbow    = A4;
const uint8_t PotUlna     = A5;
const uint8_t PotWrist    = A6;
const uint8_t PotFingers  = A7;

struct JointCalibration {
  float minADC;
  float maxADC;
  float minAngle;
  float maxAngle;
};

// Pas deze aan met je eigen kalibratiewaarden
JointCalibration BaseCal      = {0, 1023, -240.00f, 60.00f};
JointCalibration ShoulderCal  = {456, 1023, 0.00f, 145.00f};
JointCalibration ElbowCal     = {0, 923, 0.00f, 250.00f};
JointCalibration UlnaCal      = {0, 1023, -195.00f, 105.00f};
JointCalibration WristCal     = {0, 1023, 150.00f, -150.00f};
JointCalibration FingersCal   = {0, 1023, -150.00f, 150.00f};

const uint8_t leaderPins[6] = {
  PotBase, PotShoulder, PotElbow, PotUlna, PotWrist, PotFingers
};
JointCalibration leaderCal[6] = {
  BaseCal, ShoulderCal, ElbowCal, UlnaCal, WristCal, FingersCal
};

bool leaderControlEnabled = false;

// Enable or disable following the leader arm per axis. (testing purposes)
const bool leaderAxisEnabled[6] = {
  true,   // joint 1 / base
  true,   // joint 2 / shoulder
  true,   // joint 3 / elbow
  true,   // joint 4 / ulna
  true,   // joint 5 / wrist
  true    // joint 6 / fingers
};

float lockedLeaderAngle[6] = {0, 0, 0, 0, 0, 0};

// =====================================================
// LEADER FOLLOWING / FILTER SETTINGS
// =====================================================

// Deadband before an axis starts moving.
// The leader arm must move at least this much before the robot reacts.
// Higher = less sensitive, better noise rejection.
// Lower = more sensitive, quicker response.
const float LEADER_START_DEADBAND_DEG = 0.5f;

// Deadband for stopping an already moving axis.
// Once an axis is moving, it keeps moving until the error becomes smaller than this.
// This should usually be smaller than the start deadband to create hysteresis.
// Higher = stops sooner, less hunting.
// Lower = follows more precisely, but may chatter more.
const float LEADER_STOP_DEADBAND_DEG  = 0.2f;

// Optional per-axis deadbands.
// Use these to calm only one axis (e.g. shoulder) without affecting the others.
const float LEADER_START_DEADBAND_DEG_AXIS[6] = {
  0.45f, // Joint 1 / base: iets gevoeliger, maar nog rustig
  0.45f, // Joint 2 / shoulder: lager dan 0.9, minder springerig bij traag bewegen
  0.28f, // Joint 3 / elbow
  0.28f, // Joint 4 / ulna
  0.30f, // Joint 5 / wrist
  0.25f  // Joint 6 / fingers: sneller reageren
};

const float LEADER_STOP_DEADBAND_DEG_AXIS[6] = {
  0.18f, // Joint 1 / base
  0.18f, // Joint 2 / shoulder: lager dan 0.5, minder stop/start schokken
  0.10f, // Joint 3 / elbow
  0.10f, // Joint 4 / ulna
  0.10f, // Joint 5 / wrist
  0.08f  // Joint 6 / fingers
};

// Tracks whether each axis is currently considered "in motion".
// Used together with the start/stop deadband hysteresis logic.
// false = axis is idle
// true  = axis is actively trying to follow the leader
bool axisMoving[6] = {
  false, false, false, false, false, false
};

// =====================================================
// ONE EURO FILTER SETTINGS
// =====================================================
// see /references/CHI2012-casiez.pdf
// These parameters smooth the leader potentiometer signal.
//
// The One Euro filter behaves like this:
// - When the signal moves slowly, it filters more strongly to reduce noise.
// - When the signal moves quickly, it filters less so the robot can respond faster.
//
// For each axis you tune 3 values:
// 1. MIN_CUTOFF_HZ  -> base smoothing at low speed
// 2. BETA           -> how much the filter opens up during fast motion
// 3. D_CUTOFF_HZ    -> smoothing of the derivative (speed estimate)

// Minimum cutoff frequency of the filter.
// Unit: Hz.
// This is the base smoothing level when the leader arm moves slowly.
// Lower = more smoothing, less noise, but more lag.
// Higher = less smoothing, faster response, but more noise.
const float ONE_EURO_MIN_CUTOFF_HZ[6] = {
  0.32f, // Joint 1
  0.42f, // Joint 2
  0.55f, // Joint 3
  0.65f, // Joint 4
  1.40f, // Joint 5
  2.20f  // Joint 6
};

// Speed sensitivity of the filter.
// Unit: no unit (gain factor).
// This determines how much the filter reduces smoothing when motion becomes faster.
// Lower = more stable, but more lag during fast moves.
// Higher = more responsive during fast motion, but can let more noise through.
const float ONE_EURO_BETA[6] = {
  0.006f, // Joint 1
  0.030f, // Joint 2
  0.035f, // Joint 3
  0.018f, // Joint 4
  0.10f,  // Joint 5
  1.20f   // Joint 6
};

// Cutoff frequency for the derivative estimate.
// Unit: Hz.
// The filter first estimates how fast the leader is moving.
// This value smooths that speed estimate.
// Lower = smoother speed estimate, more stable behaviour.
// Higher = more direct reaction to speed changes, but noisier.
const float ONE_EURO_D_CUTOFF_HZ[6] = {
  0.45f, // Joint 1
  0.75f, // Joint 2
  0.85f, // Joint 3
  0.75f, // Joint 4
  2.00f, // Joint 5
  2.50f  // Joint 6
};

// =====================================================
// LEADER SPEED / RESPONSE SETTINGS
// =====================================================

// Pulse HIGH duration sent to the stepper driver.
// Unit: microseconds.
// Must be long enough for the driver to detect a valid pulse.
const int LEADER_PULSE_WIDTH_US = 9; //9 already is quite short, if you have any problemns try increasing this.

// Delay between steps at the START of a move.
// Larger = slower startup, safer acceleration.
// Smaller = quicker startup, but greater risk of missed steps.
const int LEADER_START_STEP_DELAY_US[6] = {
  850, // Joint 1
  150, // Joint 2
  145, // Joint 3
  700, // Joint 4
  680, // Joint 5
  180  // Joint 6
};

// Delay between steps during the CRUISE phase of a move.
// This mainly determines top speed.
// Larger = slower axis.
// Smaller = faster axis.
const int LEADER_CRUISE_STEP_DELAY_US[6] = {
  70, // Joint 1
  5,  // Joint 2
  7,  // Joint 3
  40, // Joint 4
  70, // Joint 5
  15  // Joint 6
};

// Number of steps used to ramp up and ramp down speed.
// Higher = smoother acceleration/deceleration.
// Lower = more abrupt movement.
const uint8_t LEADER_RAMP_STEPS = 10;

// Snelle oversampling zonder lange delays om lag te voorkomen
const uint8_t LEADER_ADC_SAMPLES = 4;
const uint16_t LEADER_CAPTURE_PERIOD_US = 4000;  // 250 Hz sample rate

// Arduino Mega 2560 ADC prescaler.
// Default is typically 128 (~104 us per analogRead). With 6 pots and oversampling,
// that can consume most CPU time and cause step pulse timing jitter.
// Prescaler 32 runs the ADC at 500 kHz (16 MHz / 32), which is much faster.
const uint8_t LEADER_ADC_PRESCALER_BITS = 0x05; // 0b101 = prescaler 32

inline void configureFastADC() {
#if defined(ADCSRA)
  ADCSRA = (ADCSRA & 0xF8) | (LEADER_ADC_PRESCALER_BITS & 0x07);
#endif
}

// =====================================================
// LEADER QUEUE (latency vs smoothness)
// =====================================================
// The robot samples the leader arm at a fixed rate (LEADER_CAPTURE_PERIOD_US)
// and pushes those targets into a ring buffer (queue). While stepping, the robot
// consumes samples from this queue.
//
// Important: if the robot can't keep up, the queue can grow.
// Then you start "lagging behind" (extra delay) because you're executing old samples.

// PHYSICAL buffer size (ring buffer array).
// This is only the maximum storage you reserve in RAM.
// Bigger = more RAM, but not automatically a "faster" response.
const uint8_t LEADER_QUEUE_CAPACITY = 12;

// SOFT limit on how many samples are allowed to "wait".
// If the queue would grow beyond this, we drop the oldest samples
// so the robot stays closer to the newest pose (lower latency).
//
// Backlog-induced latency is roughly: LEADER_QUEUE_MAX_BACKLOG * LEADER_CAPTURE_PERIOD_US.
// Example: 4 * 4000 µs ≈ 16 ms extra (on top of mechanics + filter).
// 1 = always follow newest sample (lowest latency, can look less "smooth")
// 2-... = slightly smoother, but adds a few ms of lag
const uint8_t LEADER_QUEUE_MAX_BACKLOG = 3;

// Safety checks: backlog must be meaningful and never exceed the buffer.
static_assert(LEADER_QUEUE_MAX_BACKLOG >= 1, "LEADER_QUEUE_MAX_BACKLOG must be >= 1");
static_assert(LEADER_QUEUE_MAX_BACKLOG <= LEADER_QUEUE_CAPACITY, "LEADER_QUEUE_MAX_BACKLOG must be <= LEADER_QUEUE_CAPACITY");

float filteredLeaderTarget[6] = {0, 0, 0, 0, 0, 0};
bool leaderFilterInitialized = false;

// One Euro filter state
float oneEuroXHat[6] = {0, 0, 0, 0, 0, 0};
float oneEuroDXHat[6] = {0, 0, 0, 0, 0, 0};
bool oneEuroXInitialized[6] = {false, false, false, false, false, false};
bool oneEuroDXInitialized[6] = {false, false, false, false, false, false};
unsigned long leaderLastSampleMicros = 0;
unsigned long leaderLastCaptureMicros = 0;

// =====================================================
// QUEUE + MOTION DATA STRUCTURES
// =====================================================

// One captured leader-arm sample.
// Stores the filtered target joint angles at one moment in time.
struct LeaderSample {
  float angle[6];
};

// Circular queue of recent leader samples.
// The robot consumes these one by one so it can follow the leader motion
// in order, instead of always jumping directly to only the newest value.
LeaderSample leaderQueue[LEADER_QUEUE_CAPACITY];
uint8_t leaderQueueHead = 0;   // index where next sample will be written
uint8_t leaderQueueTail = 0;   // index where next sample will be read
uint8_t leaderQueueCount = 0;  // number of samples currently stored

// One synchronized motion segment.
// This represents one short multi-axis move derived from one leader sample.
struct MotionSegment {
  bool active;                    // true while this segment is still being executed

  long stepCount[6];              // number of steps each axis must do in this segment
  long stepSign[6];               // +1, -1 or 0 for each axis
  uint8_t stepDir[6];             // HIGH / LOW direction pin value for each axis
  long stepsDone[6];              // how many steps are already executed per axis

  // Bresenham / DDA-style accumulators:
  // these distribute steps across all event times so all axes stay synchronized.
  long accumulator[6];

  long dominantSteps;             // largest step count among all axes
  uint8_t dominantAxis;           // axis that determines the segment timing

  long rampEvents;                // number of events used for accel/decel ramp
  unsigned long baseIntervalUs;   // cruise interval between step events
  unsigned long nextEventMicros;  // timestamp for next event
  long eventsDone;                // how many synchronized events are already executed
};

MotionSegment segment = {};

// =====================================================
// SMALL MATH / HELPER FUNCTIONS
// =====================================================

// Clamp a float between low and high.
float clampFloat(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

// Fast oversampled ADC read to reduce noise.
// A dummy read is done first so the ADC can settle after channel switching.
float readOversampledAnalog(uint8_t pin, uint8_t samples = LEADER_ADC_SAMPLES) {
  analogRead(pin); // dummy read zodat ADC zich kan settelen na kanaalwissel
  unsigned long sum = 0;
  for (uint8_t i = 0; i < samples; i++) {
    sum += analogRead(pin);
  }
  return (float)sum / (float)samples;
}

// Convert raw ADC value to joint angle using calibration data.
float rawToAngleDeg(float raw, const JointCalibration& cal) {
  if (cal.maxADC == cal.minADC) return cal.minAngle;

  float t = (raw - cal.minADC) / (cal.maxADC - cal.minADC);
  t = clampFloat(t, 0.0f, 1.0f);

  return cal.minAngle + t * (cal.maxAngle - cal.minAngle);
}

// =====================================================
// ONE EURO FILTER
// =====================================================

// Compute filter alpha from sample rate and cutoff frequency.
float oneEuroAlpha(float rate, float cutoff) {
  if (cutoff <= 0.0f) cutoff = 0.0001f;
  if (rate <= 0.0f) rate = 1.0f;

  const float te = 1.0f / rate;
  const float tau = 1.0f / (2.0f * PI_F * cutoff);
  return 1.0f / (1.0f + tau / te);
}

// One low-pass filter step.
// On first call, initializes directly to x.
// After that, applies exponential smoothing.
float lowPassFilterStep(float x, float alpha, float& hatxPrev, bool& initialized) {
  if (!initialized) {
    initialized = true;
    hatxPrev = x;
    return x;
  }

  hatxPrev += alpha * (x - hatxPrev);
  return hatxPrev;
}

// One Euro filter update for one axis.
// This first filters the estimated velocity, then adapts the angle cutoff
// depending on how fast the leader moves.
float oneEuroFilterStep(uint8_t j, float x, float dt) {
  if (dt <= 0.0f) dt = 0.001f;

  const float rate = 1.0f / dt;
  float dx = 0.0f;

  // Estimate velocity from current input and previous filtered angle.
  if (oneEuroXInitialized[j]) {
    dx = (x - oneEuroXHat[j]) * rate;
  }

  // Filter the velocity estimate.
  const float alphaD = oneEuroAlpha(rate, ONE_EURO_D_CUTOFF_HZ[j]);
  const float edx = lowPassFilterStep(dx, alphaD, oneEuroDXHat[j], oneEuroDXInitialized[j]);

  // Adapt angle cutoff: slow motion = more smoothing, fast motion = less smoothing.
  const float cutoff = ONE_EURO_MIN_CUTOFF_HZ[j] + ONE_EURO_BETA[j] * fabsf(edx);
  const float alpha = oneEuroAlpha(rate, cutoff);

  return lowPassFilterStep(x, alpha, oneEuroXHat[j], oneEuroXInitialized[j]);
}

// =====================================================
// LEADER SAMPLE QUEUE
// =====================================================

// Clear the queue completely.
void clearLeaderQueue() {
  leaderQueueHead = 0;
  leaderQueueTail = 0;
  leaderQueueCount = 0;
}

// Add one leader sample to the queue.
// Returns false if the queue is already full.
bool enqueueLeaderSample(const float* targetAngles) {
  if (leaderQueueCount >= LEADER_QUEUE_CAPACITY) return false;

  for (uint8_t j = 0; j < 6; j++) {
    leaderQueue[leaderQueueHead].angle[j] = targetAngles[j];
  }

  leaderQueueHead++;
  if (leaderQueueHead >= LEADER_QUEUE_CAPACITY) leaderQueueHead = 0;

  leaderQueueCount++;
  return true;
}

// Remove one leader sample from the queue.
// Returns false if the queue is empty.
bool dequeueLeaderSample(float* targetAngles) {
  if (leaderQueueCount == 0) return false;

  for (uint8_t j = 0; j < 6; j++) {
    targetAngles[j] = leaderQueue[leaderQueueTail].angle[j];
  }

  leaderQueueTail++;
  if (leaderQueueTail >= LEADER_QUEUE_CAPACITY) leaderQueueTail = 0;

  leaderQueueCount--;
  return true;
}

// =====================================================
// LEADER READING / FILTERING
// =====================================================

// Read all leader axes, apply calibration and One Euro filtering,
// and output a filtered target angle per axis.
void readLeaderAngles(float* targetAngles) {
  const unsigned long nowMicros = micros();
  float dt = 0.003f; // veilige startwaarde

  if (leaderLastSampleMicros != 0) {
    dt = (nowMicros - leaderLastSampleMicros) * 1.0e-6f;
  }
  leaderLastSampleMicros = nowMicros;

  // Bescherming tegen rare timing-pieken
  if (dt < 0.001f) dt = 0.001f;
  if (dt > 0.050f) dt = 0.050f;

  for (uint8_t j = 0; j < 6; j++) {

    // Niet-aangesloten / gelockte assen niet uitlezen
    if (!leaderAxisEnabled[j]) {
      filteredLeaderTarget[j] = lockedLeaderAngle[j];
      targetAngles[j] = lockedLeaderAngle[j];
      continue;
    }

    // Read ADC and convert to angle.
    const float raw = readOversampledAnalog(leaderPins[j]);
    const float currentAngle = rawToAngleDeg(raw, leaderCal[j]);

    // Initialize the filter the first time to avoid a large startup jump.
    if (!leaderFilterInitialized) {
      filteredLeaderTarget[j] = currentAngle;
      oneEuroXHat[j] = currentAngle;
      oneEuroDXHat[j] = 0.0f;
      oneEuroXInitialized[j] = true;
      oneEuroDXInitialized[j] = true;
    } else {
      filteredLeaderTarget[j] = oneEuroFilterStep(j, currentAngle, dt);
    }

    targetAngles[j] = filteredLeaderTarget[j];
  }

  leaderFilterInitialized = true;
}

// Synchronize robot joint angles to the current leader pose.
// This is used when enabling leader control or resynchronizing.
void syncCurAnglesToLeader() {
  clearLeaderQueue();
  segment.active = false;

  for (uint8_t j = 0; j < 6; j++) {
    axisMoving[j] = false;

    if (leaderAxisEnabled[j]) {
      // Slightly fewer samples here for faster resync.
      const float raw = readOversampledAnalog(leaderPins[j], 8);
      const float angle = rawToAngleDeg(raw, leaderCal[j]);

      filteredLeaderTarget[j] = angle;
      lockedLeaderAngle[j] = angle;
      curAngle[j] = angle;

      // Initialize filter state directly to current leader position.
      oneEuroXHat[j] = angle;
      oneEuroDXHat[j] = 0.0f;
      oneEuroXInitialized[j] = true;
      oneEuroDXInitialized[j] = true;
    } else {
      // Disabled axes remain locked at their current robot angle.
      lockedLeaderAngle[j] = curAngle[j];
      filteredLeaderTarget[j] = curAngle[j];

      oneEuroXHat[j] = curAngle[j];
      oneEuroDXHat[j] = 0.0f;
      oneEuroXInitialized[j] = true;
      oneEuroDXInitialized[j] = true;
    }
  }

  leaderLastSampleMicros = micros();
  leaderLastCaptureMicros = 0;
  leaderFilterInitialized = true;
}

// =====================================================
// STEP-TIMING HELPERS
// =====================================================

// Cruise interval for one axis.
// This is the minimum time between step events during constant-speed motion.
inline unsigned long axisCruiseIntervalUs(uint8_t j) {
  return (unsigned long)LEADER_PULSE_WIDTH_US + (unsigned long)LEADER_CRUISE_STEP_DELAY_US[j];
}

// Start interval for one axis.
// This is slower than cruise and is used in the ramp-up / ramp-down zones.
inline unsigned long axisStartIntervalUs(uint8_t j) {
  return (unsigned long)LEADER_PULSE_WIDTH_US + (unsigned long)LEADER_START_STEP_DELAY_US[j];
}

// =====================================================
// SYNCHRONIZED MOTION SEGMENT CREATION
// =====================================================

// Build one synchronized multi-axis motion segment from one target sample.
// All axes are scaled in time together, so if one axis is slow,
// the others also slow down to preserve the path shape better.
bool startMotionSegment(const float* targetAnglesIn) {
  float targetAngles[6];
  long dominantSteps = 0;
  uint8_t dominantAxis = 0;

  // First pass:
  // - apply axis enable state
  // - apply hysteresis logic
  // - find the dominant axis (largest number of required steps)
  for (uint8_t j = 0; j < 6; j++) {
    float targetAngle = targetAnglesIn[j];

    if (!leaderAxisEnabled[j]) {
      targetAngles[j] = curAngle[j];
      axisMoving[j] = false;
      continue;
    }

    const float error = targetAngle - curAngle[j];
    const float absError = fabsf(error);
    const float startDeadband = LEADER_START_DEADBAND_DEG_AXIS[j];
    const float stopDeadband = LEADER_STOP_DEADBAND_DEG_AXIS[j];

    // Hysteresis:
    // axis starts moving only above start deadband,
    // and stops only below stop deadband.
    if (!axisMoving[j]) {
      if (absError > startDeadband) {
        axisMoving[j] = true;
      } else {
        targetAngle = curAngle[j];
      }
    } else {
      if (absError < stopDeadband) {
        axisMoving[j] = false;
        targetAngle = curAngle[j];
      }
    }

    targetAngles[j] = targetAngle;

    const float deltaDeg = targetAngles[j] - curAngle[j];
    const long steps = lroundf(fabsf(deltaDeg) / dl[j]);

    if (steps > dominantSteps) {
      dominantSteps = steps;
      dominantAxis = j;
    }
  }

  // Nothing to do.
  if (dominantSteps <= 0) return false;

  // Start from the dominant axis cruise interval.
  // This is the fastest allowed shared interval so far.
  unsigned long baseIntervalUs = axisCruiseIntervalUs(dominantAxis);

  // Second pass:
  // - store step counts and directions
  // - enlarge baseIntervalUs if any axis would otherwise be too fast
  for (uint8_t j = 0; j < 6; j++) {
    const float deltaDeg = targetAngles[j] - curAngle[j];
    const long steps = lroundf(fabsf(deltaDeg) / dl[j]);

    segment.stepCount[j] = steps;
    segment.accumulator[j] = 0;
    segment.stepsDone[j] = 0;

    if (deltaDeg > 0.0f) {
      segment.stepSign[j] = 1;
      segment.stepDir[j] = HIGH;
    } else if (deltaDeg < 0.0f) {
      segment.stepSign[j] = -1;
      segment.stepDir[j] = LOW;
    } else {
      segment.stepSign[j] = 0;
      segment.stepDir[j] = dirState[j];
    }

    // Compute the minimum shared interval required so this axis does not exceed
    // its own allowed cruise timing.
    if (steps > 0) {
      const unsigned long requiredIntervalUs =
        ((unsigned long)axisCruiseIntervalUs(j) * (unsigned long)steps + (unsigned long)dominantSteps - 1UL) /
        (unsigned long)dominantSteps;

      if (requiredIntervalUs > baseIntervalUs) {
        baseIntervalUs = requiredIntervalUs;
      }
    }
  }

  // Set all direction pins before the move starts.
  for (uint8_t j = 0; j < 6; j++) {
    if (segment.stepCount[j] > 0 && dirState[j] != segment.stepDir[j]) {
      fastWrite(dirFast[j], segment.stepDir[j]);
      dirState[j] = segment.stepDir[j];
    }
  }
  delayMicroseconds(5);

  // Finalize segment state.
  segment.active = true;
  segment.dominantSteps = dominantSteps;
  segment.dominantAxis = dominantAxis;
  segment.baseIntervalUs = baseIntervalUs;
  segment.nextEventMicros = micros();
  segment.eventsDone = 0;
  segment.rampEvents = LEADER_RAMP_STEPS;

  // If the segment is very short, shrink the ramp accordingly.
  if (segment.dominantSteps < 2L * segment.rampEvents) {
    segment.rampEvents = segment.dominantSteps / 2L;
  }

  return true;
}

// =====================================================
// MOTION SEGMENT TIMING
// =====================================================

// Compute the interval for one synchronized event index.
// Start and end are slower (ramp), middle is cruise.
inline unsigned long segmentIntervalUs(long eventIndex) {
  const unsigned long cruiseUs = segment.baseIntervalUs;
  const unsigned long startUs = axisStartIntervalUs(segment.dominantAxis);

  if (segment.rampEvents <= 0) return cruiseUs;

  // Ramp-up phase
  if (eventIndex < segment.rampEvents) {
    const float t = (float)eventIndex / (float)segment.rampEvents;
    const unsigned long intervalUs = startUs - (unsigned long)((startUs - cruiseUs) * t);
    return (intervalUs > cruiseUs) ? intervalUs : cruiseUs;
  }

  // Ramp-down phase
  const long remaining = segment.dominantSteps - eventIndex;
  if (remaining <= segment.rampEvents) {
    const float t = (float)remaining / (float)segment.rampEvents;
    const unsigned long intervalUs = startUs - (unsigned long)((startUs - cruiseUs) * t);
    return (intervalUs > cruiseUs) ? intervalUs : cruiseUs;
  }

  // Cruise phase
  return cruiseUs;
}

// =====================================================
// MOTION SEGMENT EXECUTION
// =====================================================

// Execute as many pending synchronized step events as needed.
// This is the core of the multi-axis synchronized stepping.
void serviceMotionSegment() {
  if (!segment.active) return;

  unsigned long nowMicros = micros();

  // Execute all events that are due.
  while (segment.active && (long)(nowMicros - segment.nextEventMicros) >= 0) {
    uint8_t stepMask = 0;

    // DDA / Bresenham-style scheduling:
    // each axis accumulates its own step demand,
    // but all axes are evaluated on the same shared event clock.
    for (uint8_t j = 0; j < 6; j++) {
      if (segment.stepCount[j] <= 0) continue;

      segment.accumulator[j] += segment.stepCount[j];
      if (segment.accumulator[j] >= segment.dominantSteps) {
        segment.accumulator[j] -= segment.dominantSteps;
        stepMask |= (uint8_t)(1U << j);
      }
    }

    // Generate simultaneous step pulses for all axes that must step now.
    if (stepMask != 0) {
      for (uint8_t j = 0; j < 6; j++) {
        if (stepMask & (uint8_t)(1U << j)) fastWrite(pulFast[j], HIGH);
      }

      delayMicroseconds(LEADER_PULSE_WIDTH_US);

      for (uint8_t j = 0; j < 6; j++) {
        if (stepMask & (uint8_t)(1U << j)) {
          fastWrite(pulFast[j], LOW);
          segment.stepsDone[j]++;
        }
      }
    }

    segment.eventsDone++;

    // Segment completed.
    if (segment.eventsDone >= segment.dominantSteps) {
      // Apply executed steps to current joint angles (float math only once per segment).
      for (uint8_t j = 0; j < 6; j++) {
        if (segment.stepsDone[j] != 0 && segment.stepSign[j] != 0) {
          curAngle[j] += (float)segment.stepSign[j] * (float)segment.stepsDone[j] * dl[j];
        }
      }
      segment.active = false;
      break;
    }

    // Schedule next synchronized event.
    segment.nextEventMicros += segmentIntervalUs(segment.eventsDone);
    nowMicros = micros();
  }
}

// =====================================================
// LEADER CAPTURE + FOLLOW CONTROL
// =====================================================

// Capture a fresh filtered leader sample at a fixed rate
// and push it into the queue.
void captureLeaderSampleIfDue() {
  const unsigned long nowMicros = micros();
  if ((unsigned long)(nowMicros - leaderLastCaptureMicros) < LEADER_CAPTURE_PERIOD_US) return;

  leaderLastCaptureMicros = nowMicros;

  float leaderTarget[6];
  readLeaderAngles(leaderTarget);

  // Keep latency low by dropping older samples if the robot can't keep up.
  while (leaderQueueCount >= LEADER_QUEUE_MAX_BACKLOG) {
    leaderQueueTail++;
    if (leaderQueueTail >= LEADER_QUEUE_CAPACITY) leaderQueueTail = 0;
    leaderQueueCount--;
  }

  enqueueLeaderSample(leaderTarget);
}

// Main leader-follow control.
// 1. Capture new leader samples
// 2. Service active synchronized motion
// 3. Start a new segment when the previous one is done
void followLeaderControl() {
  static unsigned long lastPrint = 0;

  captureLeaderSampleIfDue();
  serviceMotionSegment();

  // When current segment is finished, start the next queued segment.
  if (!segment.active) {
    float nextTarget[6];
    if (dequeueLeaderSample(nextTarget)) {
      startMotionSegment(nextTarget);
    }
  }

  // Debug print
  if (millis() - lastPrint > 500) {
    Serial.print("Robot angles: ");
    for (uint8_t j = 0; j < 6; j++) {
      if (leaderAxisEnabled[j]) {
        float angleNow = curAngle[j];
        if (segment.active && segment.stepSign[j] != 0 && segment.stepsDone[j] != 0) {
          angleNow += (float)segment.stepSign[j] * (float)segment.stepsDone[j] * dl[j];
        }
        Serial.print(angleNow, 1);
      } else {
        Serial.print("LOCK");
      }
      if (j < 5) Serial.print(", ");
    }
    Serial.print(" | queue=");
    Serial.println(leaderQueueCount);
    lastPrint = millis();
  }
}

// =====================================================
// BUTTON HANDLING
// =====================================================

// Simple blocking debounced button press detector.
bool buttonPressed(uint8_t pin) {
  if (digitalRead(pin) == LOW) {
    delay(25);
    if (digitalRead(pin) == LOW) {
      while (digitalRead(pin) == LOW) { delay(5); }
      delay(25);
      return true;
    }
  }
  return false;
}

// =====================================================
// SETUP
// =====================================================

void setup() {
  //pinModes
  pinMode(buttonPinA, INPUT_PULLUP);
  pinMode(buttonPinB, INPUT_PULLUP);
  pinMode(buttonPinC, INPUT_PULLUP);
  pinMode(EStopPin, INPUT_PULLUP);

  for (uint8_t j = 0; j < 6; j++) {
    pinMode(pulPin[j], OUTPUT);
    pinMode(dirPin[j], OUTPUT);

    pulFast[j].out = portOutputRegister(digitalPinToPort(pulPin[j]));
    pulFast[j].mask = digitalPinToBitMask(pulPin[j]);
    dirFast[j].out = portOutputRegister(digitalPinToPort(dirPin[j]));
    dirFast[j].mask = digitalPinToBitMask(dirPin[j]);

    fastWrite(pulFast[j], LOW);
    fastWrite(dirFast[j], LOW);
  }

  pinMode(enPin, OUTPUT);
  digitalWrite(enPin, LOW); // Start veilig

  //initialise arrays
  for (uint8_t j = 0; j < 6; ++j) {
    curAngle[j] = 0.0f;
    dirState[j] = LOW;
    lockedLeaderAngle[j] = 0.0f;
  }

  configureFastADC();

  Serial.begin(115200);
  Serial.println("Setup done");
  Serial.println("Press button A when robot and leader arm are in matching pose");
  Serial.println("E-Stop disables drivers");
  Serial.println("Leader axis lock active");
  Serial.println("Synchronized leader-follow program loaded");
  Serial.println();
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {
  // Emergency stop:
  // disable drivers, stop current segment, clear queued motion.
  if (digitalRead(EStopPin) == LOW) {
    digitalWrite(enPin, LOW);
    leaderControlEnabled = false;
    segment.active = false;
    clearLeaderQueue();
    while (digitalRead(EStopPin) == LOW) { delay(10); }
    delay(100);
    return;
  }

  // Waiting for enable command.
  if (!leaderControlEnabled) {
    if (buttonPressed(buttonPinA)) {
      syncCurAnglesToLeader();   // make robot and leader match before following starts
      digitalWrite(enPin, HIGH);
      leaderControlEnabled = true;
      Serial.println("Leader control enabled - synchronized multi-axis mode");
    }
    delay(5);
    return;
  }

  // Manual resynchronization while leader control is active.
  if (buttonPressed(buttonPinB)) {
    segment.active = false;
    clearLeaderQueue();
    syncCurAnglesToLeader();
    Serial.println("Resynchronized");
  }

  // Normal leader-follow operation.
  followLeaderControl();
}
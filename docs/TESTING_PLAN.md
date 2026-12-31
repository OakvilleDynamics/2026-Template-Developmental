# Unit Testing Plan and Progress Tracker

Goal: every class in this codebase has tests that run headless with `./gradlew test`.
None of this code has been checked on a robot yet, so these tests are its first real check.

**This file is the working tracker.** Read it at the start of a testing session and update it
in the same commit as the tests it describes.

---

## How to use this file

- Each class or sim object has its own subsection with a **Status** line and a checklist of
    cases. Tick a case (`- [x]`) when its test is committed and passing.
- Status values: `Not started` · `In progress` · `Done` · `Blocked (reason)`.
- When a test finds a bug, add it to [Bugs found](#bugs-found) and link it from the class
    subsection.
- When a test surfaces behavior that might be wrong but needs a decision (not a clear bug),
    add it to [Open questions](#open-questions) instead of changing the code.
- At the end of a session, update [Progress summary](#progress-summary), refresh
    [Coverage](#coverage) if it changed, and add a line to [Session log](#session-log).
- Ideas for new cases go straight into the class checklist, unticked.

---

## Decisions (agreed 2026-12-05)

| Decision | Choice |
|---|---|
| Branch | `2027-unit-tests` since 2026-12-30 (WPILib 2027). `unit-tests` is kept as the WPILib 2026 version |
| Where sim objects live | `src/main/java/frc/lib/sim/`, so tests **and** `./gradlew run` can use them. WPILib only, no vendor imports (`ArchitectureTest` enforces this). |
| Changes to production code so it can be tested (a "seam") | Allowed, each in its own commit, before the tests that use it |
| Bug found by a test | Commit the failing test, then commit the fix separately |
| Coverage | JaCoCo, report only, no pass/fail threshold (see [Phase 0](#phase-0--tooling)) |
| Commits | One focused commit per test class or sim object |

---

## Progress summary

| Phase | Scope | Done / total | Status |
|---|---|---|---|
| 0 | Tooling | 3 / 3 | Done |
| 1 | Pure logic and edge cases | 12 / 18 | In progress |
| 2 | Mechanism and command logic (fakes) | 0 / 10 | Not started |
| 3A | Sim objects | 0 / 8 | Not started |
| 3B | Closed-loop sim tests | 0 / 7 | Not started |
| 4 | Integration | 0 / 4 | Not started |

**Baseline already in place (2026-12-05, `7447a62`):** 106 tests in 10 classes, all passing.

| Class | Test file | Tests |
|---|---|---|
| `SwerveModule` | `lib/swerve/SwerveModuleTest` | 44 |
| `MechanismUnit` | `lib/control/MechanismUnitTest` | 16 |
| `FF` | `lib/control/ff/FFTest` | 12 |
| `ShooterCalculator` | `lib/mechanisms/shooter/ShooterCalculatorTest` | 9 |
| `MechanismConfig` | `lib/control/MechanismConfigTest` | 7 |
| `Units` | `lib/util/UnitsTest` | 4 |
| `Dashboard` | `lib/util/DashboardTest` | 4 |
| package rules | `lib/ArchitectureTest` | 4 |
| `SwerveDrive` (gyro only) | `robot/subsystems/swerveDrive/SwerveDriveGyroTest` | 4 |
| `CTRECANcoderEncoder` angle math | `lib/hardware/encoder/EncoderMathTest` | 2 |

Existing test doubles in `src/test/java`: `FakeMotorIO`, `FakeAbsoluteEncoderIO`, `FakeGyroIO`.
They record what was commanded and return whatever a test writes into them. They do not move.

Shared test helpers in `src/test/java/frc/lib/testing/` (added in Phase 0):

- `HalExtension`: put `@ExtendWith(HalExtension.class)` on any test class that needs the HAL
- `TestAsserts.assertAngleDegEquals` / `assertRotationEquals`: wrap-aware angle compares
- `DashboardCapture`: reads back what `Dashboard.log` published under a key prefix

---

## Running the tests

```bash
export JAVA_HOME=~/wpilib/2027_alpha7/jdk
./gradlew test               # tests + HTML coverage report
./gradlew coverageSummary    # tests + per-class coverage table in the terminal, lowest first
```

`JAVA_HOME` is needed from a plain terminal.

- Test results: `build/reports/tests/test/index.html`
- Coverage: `build/reports/jacoco/test/html/index.html`

---

## Conventions

- One test class per production class: `FooTest`, same package, under `src/test/java`.
- Method names state the behavior: `seedAtExactlyHalfTurnStillPointsBackward()`, not `testSeed2()`.
- No `Thread.sleep()` or wall-clock time. Sim tests step a fixed `dt = 0.02 s`.
- Compare doubles with a named tolerance, e.g. `POSITION_TOL_DEG = 0.5`.
- Compare angles with `TestAsserts.assertAngleDegEquals`, never plain `assertEquals`.
- Tests that need the HAL use `@ExtendWith(HalExtension.class)`, not their own `HAL.initialize()`.
- Edge cases to consider for every class: zero, negative, NaN / ±Infinity, empty input,
    wraparound at ±180°, exactly at a limit, just inside and just outside a limit.

---

## Phase 0 — Tooling

### JaCoCo code coverage

**Status:** Done · `build.gradle` (`jacoco` plugin, `jacocoTestReport`, `coverageSummary`)

**What it is.** JaCoCo watches the code while `./gradlew test` runs and records which lines
and branches the tests actually executed. It writes an HTML report: green lines ran, red lines
never ran, yellow lines are branches (`if` / `switch`) where only some paths ran.

**How to read it.** Coverage shows what is *untested*, not what is *correct*. A red block
means no test touches it at all, so that's a good place for the next test. A yellow `if`
usually means a missing edge case (e.g. the `else` never ran). 100% green can still hide
bugs: the pose-buffer bug below would show as green, because the line ran, but no test checked
the 180° wrap.

- [x] Add the `jacoco` plugin to `build.gradle`, with the HTML report generated after `test`
- [x] Exclude template stubs (`ExampleCommand`, `ExampleSubsystem`, `Main`, `Constants`) from the report
- [x] `./gradlew coverageSummary` prints a per-class table in the terminal
- [x] Record the first numbers in [Coverage](#coverage)
- [x] Walk through one report together: find a red block, write the test, watch it turn green
    (`ThriftyAnalogEncoder`, 0% → 100%; found [B2](#bugs-found) along the way)

**Lessons from the walkthrough:**

- Pick cases from the class's *contract* (interface docs, comments), not from its lines. One
    call per method turns everything green and proves almost nothing.
- Green means "ran", not "checked". Line 41 of `ThriftyAnalogEncoder` was B2 and would have
    shown green under any test that called it.
- When a test fails, find out whether the test or the code is wrong before changing either.
    Read the library source (`~/wpilib/2027_alpha7/maven/**/*-sources.jar`) instead of guessing.

### Shared test setup

**Status:** Done · `src/test/java/frc/lib/testing/`

- [x] `HalExtension`: one HAL init per test JVM; `MechanismUnitTest`, `SwerveModuleTest`,
    `SwerveDriveGyroTest` moved onto it
- [x] `TestAsserts.assertAngleDegEquals` / `assertRotationEquals`, wrap-aware, fail on
    NaN / Infinity; tested by `TestAssertsTest` (5 tests)

### Documentation

**Status:** Done

- [x] New `README.md` with the `JAVA_HOME` note, build / test / coverage commands, and doc links

---

## Phase 1 — Pure logic and edge conditions

No hardware, no doubles. Cover the normal case first, then the edges.

### `frc.lib.util`

#### `Units` (extend `UnitsTest`)

**Status:** Done · 31 tests · Coverage 100% / 100%

- [x] `normalizeAngleDeg` at exactly −180, 180, 540, −540, 360·k
- [x] Always in (−180°, 180°] and the same direction, swept over ±1080° and at the closest
    doubles to ±180°
- [x] NaN and ±Infinity return NaN, no exception (it runs inside control loops)
- [x] Every `fromXToY` and its inverse round-trip
- [x] Factors match their exact definitions (mass, inertia, torque are rounded to 6 digits)

#### `ConfigVerifier` / `ConfigVerifyResult`

**Status:** Done · **Test:** `lib/util/ConfigVerifierTest` (7 tests),
`lib/util/ConfigVerifyResultTest` (4 tests) · **Open question:** [Q6](#open-questions)

- [x] Seam: package-private `verify(devices)`, because `runAll()` returns early in simulation
- [x] Results from several registered devices are combined
- [x] One failed device marks the whole run failed and names that device
- [x] A passing run clears faults left by an earlier one
- [x] `runAll()` is skipped in simulation
- [x] Each `verifyConfig()` is called exactly once per device, even after a failure
- [x] A result passes only if the apply worked and nothing mismatched; its text lists every problem

#### `RobotLogger`

**Status:** Done · **Test:** `lib/util/RobotLoggerTest` (3 tests)

- [x] Seam: `init(DataLog)` creates the entries on a supplied log, so tests that run
    `SwerveDrive.periodic()` use an in-memory `DataLogWriter` (`ea1e81d`)
- [x] Seam: package-private `createEntries(DataLog)`, because `init()` only works once per JVM
- [x] `init()` is safe to call twice: the first log is kept, the second gets no entries
- [x] Every public entry writes to its expected path and type (52 entries, found by reflection,
    so a new field needs a row in the test's table), and no two share a path

Not covered: `init()` starting `DataLogManager` (writes real files) and the USB / internal storage
message. Check both on the robot.

**WPILib gotcha:** a `for` loop over `DataLogReader` skips a last record shorter than 16 bytes;
`DataLogReader.forEach` reads them all.

### `frc.lib.hardware`

#### `MotorIOConfig`

**Status:** Done · **Test:** `lib/hardware/motor/MotorIOConfigTest`
(16 tests) · Coverage 100% / 100% · **Bug:** [B3](#bugs-found), fixed · [Q2](#open-questions) resolved

- [x] Builder rejects a null vendor
- [x] Builder rejects `gearRatio` of 0 and below, and NaN / infinity (B3); allows < 1 (overdrive)
- [x] Documented defaults (soft limits NaN, brake on, 40 / 60 A, 250 / 4 Hz, …)
- [x] One soft limit can be set alone
- [x] `withGains(double[])`: 5 values default kA to 0; 6 values; null / wrong length rejected
- [x] `hasMotionProfile()` only for positive cruise velocity
- [x] `toBuilder()` and `withCanId()` copy every field: checked by reflection, with a guard
    that the fixture sets every field (mutation-tested: deleting a `toBuilder` line fails both)
- [x] Reverse soft limit at or above forward rejected; a NaN side never compared (Q2; same check
    and tests added to `MechanismConfig`, in degrees)

#### `MotorModels`

**Status:** Done, apart from the manual Pulsar check · **Test:**
`lib/hardware/motor/MotorModelsTest` (12 tests) · **Bug:** [B11](#bugs-found), fixed

- [x] Stall torque, stall current, free speed, free current match published values (B11)
- [x] NEO is V1.1 with REV's measured values; NEO 2.0 is a separate `NEO_2` (Q7)
- [ ] Pulsar 775 checked against ThriftyBot's own page (it blocked the lookup; ReCalc agrees)
- [x] `kT`, `kE` and resistance follow from the specs
- [x] `kT` and `kE` agree within 25% for every motor (catches mistyped or mixed-up rows)

#### `ThriftyAnalogEncoder`

**Status:** Done · **Test:** `lib/hardware/encoder/ThriftyAnalogEncoderTest` (8 tests) ·
Coverage 0% → 100% · **Bug:** [B2](#bugs-found), fixed

The encoder is ratiometric to its supply rail: **3.3 V** on SystemCore (5 V on the 2026 roboRIO).

- [x] Reading at the offset is exactly 0 (B2)
- [x] Quarter turn past the offset is π/2
- [x] Just below the offset wraps to just under 2π
- [x] Inverted runs the other way
- [x] Inverted at the offset is 0, not 2π (B2)
- [x] Rail sag doesn't shift the angle
- [x] Raw rotations / volts ignore offset and inversion
- [x] `close()` releases the port (new method, added for testing)

#### `CTRECANcoderEncoder`, `REVThroughBoreEncoder`, `CTREPigeon2Gyro`

**Status:** Not started · Lower priority; vendor sim state needed (`CANcoderSimState`,
`Pigeon2SimState`, REV sim).

- [ ] Units at the interface boundary (radians, wrap range) match `IAbsoluteEncoderIO` / `IGyroIO`

### `frc.lib.swerve`

#### `DriveInput`

**Status:** Done · **Test:** `lib/swerve/DriveInputTest` (6 tests) · Coverage 100%

- [x] ft/s → m/s on construction, checked against 0.3048 m/ft (not `Units`)
- [x] `stopped()` and zero input
- [x] Omega passed through; center of rotation kept in meters; 3-argument constructor pivots at center
- [x] ft/s getters return the original input

#### `DriveOdometryState`

**Status:** Done · **Test:**
`robot/subsystems/swerveDrive/SwerveDriveOdometryStateTest` (18 tests). The
class only holds data; its values are computed in `SwerveDrive.computeOdometryState()`, so the
tests drive a `SwerveDrive` on fakes with sim time stepped exactly 20 ms per loop.
**Bugs:** [B6](#bugs-found), [B8](#bugs-found), [B9](#bugs-found), [B10](#bugs-found) fixed

- [x] Velocity and acceleration headings are field-relative, encoder and IMU, at yaw 0 and 90° (B6)
- [x] Acceleration magnitude is ≥ 0 and braking reads as backward acceleration (B8)
- [x] Zero state before the first loop; timestamp is the loop time
- [x] Encoder linear and IMU angular acceleration are the change over one loop
- [x] IMU velocity = last loop's encoder velocity + one loop of IMU acceleration (anchored, no drift)
- [x] CoR velocity and acceleration are its rates of change, in all three buckets
- [x] Blended speed weights the encoder by alpha
- [x] Blended direction is encoder-dominant like the speed (B9)
- [x] A source reporting zero acceleration doesn't bend the blended direction (B9)
- [x] Blended angular rates are IMU-dominant, as documented (B10)
- [x] Alpha 1 → encoder only (linear) and IMU only (angular); alpha 0 → the reverse. A change
    applies in the same loop (`33ce4ff`, fixed in `dd2dff2`; it was one loop late)

#### `SwerveHardware`

**Status:** Done · **Test:** `lib/swerve/SwerveHardwareTest` (40 cases) · Coverage 88% / 80%
(the rest is the CANcoder branch and unreachable `default:` branches)

- [x] Every `DriveMotorType` / `SteerMotorType` matches the vendor and current-limit tables in
    the Javadoc (`@EnumSource`: a new enum value without an expected row fails)
- [x] Caller's CAN ID, inversion, gear ratio, gains passed through; brake mode on
- [x] Drive ramps 0.1 / 0.02 s, none on Nova; steer wraps, no closed-loop ramp
- [x] Only Nova steer sets the Minion motor-type check
- [x] `THRIFTY_ANALOG` builds a `ThriftyAnalogEncoder`
- [x] Inversion rejected for CANcoder and Through Bore; Through Bore rejects a non-REV motor
- [ ] `CTRE_CANCODER` builds a `CTRECANcoderEncoder`: needs Phoenix sim (Phase 3 vendor checks)
- Unsupported types: not testable, every enum value has a `case`

### `frc.lib.mechanisms.shooter`

#### `ShotProfile`

**Status:** Done · **Test:** `lib/mechanisms/shooter/ShotProfileTest` (4 tests) · Coverage 100%

- [x] Null or empty table throws
- [x] Duplicate rows (same target, hood angle, distance) rejected; same distance across hood
    angles or targets allowed (B4)
- [x] The robot's real `ShooterConstants.PROFILE` builds (`robot/constants/ShooterConstantsTest`)
- [x] Table is copied, so later edits to the caller's array don't change it
- [x] Pivot geometry, speed warning, and every `LookupEntry` column kept
- Lookup cases (single row, unsorted rows, duplicate distances) moved to `ShooterCalculator`
    below: they test the lookup, not the profile

#### `ShooterCalculator` (extend `ShooterCalculatorTest`)

**Status:** Done · 31 tests · Coverage 100% / 84% · **Bugs:** [B4](#bugs-found), [B5](#bugs-found)
fixed; [B7](#bugs-found) fixed (pivot offset frame, pinned by a test) · [Q3](#open-questions), [Q5](#open-questions) resolved

Static shot and table lookup:

- [x] Rows out of distance order (the existing table is deliberately unsorted)
- [x] One-row table, and one row per hood group, hold the nearest row and warn out-of-range (B4)
- [x] Duplicate rows at the table edge: now rejected by `ShotProfile` (B4)
- [x] Hood-group choice: group nearest measured data wins, extrapolation ×2, ties → interpolating
    then lowest hood; out-of-range warning only when no group brackets (Q3, 5 tests). The
    robot's table gives identical shots 1–30 ft under the old and new rules
- [x] Extrapolating below the shortest row
- [x] Target directly over the pivot: finite output, out-of-range warning
- [x] `ShooterOutput.toString()`; static shot reports distance and ToF
- [x] Writes nothing to the console on either path (Q5)

Constructors:

- [x] Turret `MechanismConfig` constructor matches the full constructor
- [x] Turret with no soft limits, or a soft range ≥ 360°, allows every heading (B5)

On the move:

- [x] Stationary equals the static shot
- [x] Unknown target; speed warning (magnitude of vx, vy; exactly at the threshold allowed)
- [x] Sideways velocity aims at the virtual target (checked against the exact fixed point)
- [x] ToF non-convergence flagged; converges at 50 Hz
- [x] Spinning about the pivot doesn't change the aim (B5)
- [x] Spinning gives an off-center pivot its tangential velocity ω × r, checked against an
    independent solution without assuming the pivot offset convention (B5)
- Acceleration is no longer an input (the ball keeps only its release velocity)
### `frc.robot`

#### `SwerveDrive` pose history → new class `PoseHistory`

**Status:** Done · **Test:** `lib/swerve/PoseHistoryTest` (14 tests) · Coverage 100% / 100% ·
**Seam:** ring buffer moved from `SwerveDrive` to `lib/swerve/PoseHistory` (`fb745c6`) ·
**Bug:** [B1](#bugs-found), fixed · **Open:** [Q1](#open-questions)

- [x] Capacity below 2 rejected
- [x] Empty buffer returns empty (`SwerveDrive` then falls back to the current pose)
- [x] Single entry returned for any time
- [x] Exact timestamp match returns that entry
- [x] Between two entries interpolates x, y, and heading
- [x] Heading across +180° (179° → −179° gives 180°) and −180° (B1)
- [x] Before the oldest entry / after the newest returns the nearest entry
- [x] Oldest entries overwritten once full; interpolation still works across the wrap point
- [x] Duplicate timestamps don't produce NaN
- [x] 10 entries at 50 Hz still interpolate a frame 150 ms old (Q1)

#### `RobotPoseEstimate`

**Status:** Not started · **Test:** `robot/subsystems/vision/RobotPoseEstimateTest`

- [ ] `best()` with both invalid, one invalid, equal ambiguity
- [ ] `invalid()` never wins over a valid estimate

#### `AprilTagIgnore`, `FieldTargets`

**Status:** Not started

- [ ] `AprilTagIgnore.shouldIgnore()` true for listed IDs, false otherwise; `getSummary()` lists them all
- [ ] `FieldTargets.get()` with an unknown key throws `IllegalArgumentException`

#### `AprilTagFieldCal`

**Status:** Not started · **Test:** `robot/util/AprilTagFieldCalTest`

- [ ] No offsets → calibrated layout equals the baseline
- [ ] `setTagOffset` moves only that tag after `rebuildLayout()`
- [ ] `clearTagOffset` / `clearAllOffsets` restore the baseline
- [ ] Unknown tag ID: decide behavior, then test it
- [ ] Field length / width in feet match meters

#### `FlightStickInputs`, `XboxInputs`

**Status:** Not started · **Test:** `robot/controls/*Test` with `GenericHIDSim`

- [ ] Sign conventions: stick forward → +forward, stick left → +left, CCW → +rotate
- [ ] Deadband at, just under, and just over `INPUT_DEADBAND`
- [ ] Flight stick CoR axes; Xbox CoR is zero

#### Game-piece back-projection

**Status:** Not started · **Seam:** move the ray-cast math out of
`GamePieceVisionSubsystem.periodic()` into a static method

- [ ] Piece straight ahead at a known distance
- [ ] Piece off to the side (bearing adds camera yaw + target yaw)
- [ ] Piece at or above the horizon (`tan ≤ 0`) is skipped
- [ ] Robot rotated 90° and 180° on the field
- [ ] Clustering: two close pieces form one cluster, two far pieces form two

---

## Phase 2 — Mechanism and command logic (fakes)

These tests check what a class *decides*: which mode it commands, which state it moves to,
what it refuses to do. Feedback is set by hand on the fakes.

New fakes needed: `FakeAimDriveState`, `FakeAimDriveModes`, `FakeDriverInputs`.

### `ShooterMechanism`

**Status:** Not started · **Test:** `lib/mechanisms/shooter/ShooterMechanismTest`

- [ ] `SEEKING → READY` when all parts are at setpoint; back to `SEEKING` when one leaves
- [ ] `withReadyGate()` keeps it out of READY while the gate is false
- [ ] Flywheel only (no turret, no hood) builds and runs
- [ ] Builder errors (the `IllegalStateException` cases)

### `ElevatorMechanism`

**Status:** Not started · **Test:** `lib/mechanisms/elevator/ElevatorMechanismTest`

- [ ] Inches ↔ shaft rotations both ways, using pulley radius
- [ ] Each builder `IllegalStateException` / `IllegalArgumentException` case
- [ ] Gravity, inertia, and centripetal FF terms each correct, and they add up
- [ ] `SEEKING → READY` states

### `ShooterAimController`

**Status:** Not started · **Test:** `lib/mechanisms/shooter/ShooterAimControllerTest`

- [ ] `IN_BOUNDS → WAITING_AT_FORWARD_LIMIT` and `→ WAITING_AT_REVERSE_LIMIT`
- [ ] Waiting states return to `IN_BOUNDS` when heading comes back inside
- [ ] Flip between waiting states when overshoot passes `deadZone × flipThresholdPct`
- [ ] Bounds that cross ±180°
- [ ] Static shot, `PHYSICAL_TURRET`: heading bound until in bounds, then static-shot lock
- [ ] Static shot, `SWERVE_AS_TURRET`: point-at until pointed, then static-shot lock
- [ ] On-the-move sets heading bound every loop
- [ ] `clearAimMode()` always returns the drive to normal
- [ ] Logs the shot solution under `ShooterAim/` each loop, and `Mode = IDLE` when not aiming (Q5)
- [ ] Passes field-frame velocity to `calculateOnTheMove` (source fixed in [B6](#bugs-found))

### `TeleopDrive`

**Status:** Not started · **Test:** `robot/commands/TeleopDriveTest`

- [ ] Each `DriveMode` calls the matching `SwerveDrive` method
- [ ] `enable*` / `clearAimMode()` switch modes; `disablePointAt()` equals `clearAimMode()`
- [ ] Speed and rotation scales applied

### `XLockCommand`

**Status:** Not started

- [ ] All four modules at the X pattern with zero speed while running
- [ ] Ends cleanly when the button is released

### `VisionSubsystem` filtering

**Status:** Not started · **Seam:** separate the filter logic from PhotonVision result fetching

- [ ] Rejects: no targets / too few tags / ambiguity too high / pose jump too large
- [ ] Accepts when all filters pass; `getBestPose()` picks the better camera

### `VisionHealthMonitor`

**Status:** Not started · **Test:** `robot/subsystems/vision/VisionHealthMonitorTest`

- [ ] Healthy, one camera down, both down
- [ ] Expected start pose set: matching pose passes, far-off pose fails; cleared → not checked

### `PathfindCommand`

**Status:** Not started · **Seam:** inject the pathfinder (same as below)

- [ ] Stale vision at start raises the Alert but still runs
- [ ] Ends and restores `TeleopDrive` when interrupted

### `GamePieceHuntCommand`

**Status:** Not started · **Seam:** inject the pathfinder as `Function<Pose2d, Command>` instead
of calling `AutoBuilder` directly

- [ ] `FINDING → PATHFINDING → INTAKING → DONE` (single-target modes)
- [ ] Sequential modes loop back to `FINDING`
- [ ] No-piece timeout and intake timeout
- [ ] Arrival heading faces the intake toward the piece

### `RobotContainer` builders

**Status:** Not started (or move to Phase 4)

- [ ] `buildModule()` wires the right motor/encoder types from `SwerveConstants`

---

## Phase 3A — Sim objects (`src/main/java/frc/lib/sim/`)

Phase 2 can show the elevator *asked* for 30 inches. It can't show it *gets* there, holds
without sagging, or stops at the hard stop. These objects add real physics so tests can check
that.

Rules for all sim objects:

- **WPILib sim gotcha:** in simulation, `AnalogEncoder` (and likely other WPILib sensors with a
    `SimDevice`) ignores its input pin and returns a separate sim value, skipping offset and
    inversion. Tests that need the robot's code path turn the device off with
    `SimDeviceDataJNI.setSimDeviceEnabled("AnalogEncoder", false)` (see
    `ThriftyAnalogEncoderTest`). `SimAbsoluteEncoderIO` and the desktop simulation must account for this.

- Deterministic: fixed `dt`, seeded noise, no real time
- WPILib only, no vendor imports
- Physics constants from `MotorModels`, so the sim and the `FF` factories agree
- Each object gets its own test of its physics before any mechanism test uses it

### `SimMotorIO` — implements `IMotorIO`

**Status:** Not started · **Test:** `lib/sim/SimMotorIOTest`

Stands in for any vendor motor. It runs its own control loop on the commanded setpoint (PID +
kS / kV / kA + the `ffVolts` passed in), clamps to battery voltage, and feeds the voltage into
an attached plant.

- [ ] Duty cycle → voltage
- [ ] Velocity and position closed loop with gains from `applyGains()`
- [ ] Gear ratio from `MotorIOConfig` applied to position and velocity readback
- [ ] Soft limits stop output past the limit and set the `isXSoftLimitHit()` flags
- [ ] Current draw from the motor model (rises at stall)
- [ ] Mechanical follower copies the leader's output (opposed if set)
- [ ] `hasHardwareMotionProfile()` configurable, so both `MechanismUnit` paths get tested

### Plants

#### `SimFlywheel` (WPILib `FlywheelSim`)

**Status:** Not started

- [ ] Spin-up from 12 V matches free speed / time constant from the motor model
- [ ] Load step (a shot) drops speed by the expected amount

#### `SimElevator` (WPILib `ElevatorSim`)

**Status:** Not started

- [ ] Falls under gravity at 0 V; stops at the lower hard stop
- [ ] Hard stops at both ends hold position and raise motor current

#### `SimArm` (WPILib `SingleJointedArmSim`)

**Status:** Not started

- [ ] Swings down at 0 V; torque at horizontal matches `m·g·r`

#### `SimTurret` (WPILib `DCMotorSim` + optional spring torque)

**Status:** Not started

- [ ] Free rotation at 0 V with no spring
- [ ] Spring torque table returns the turret toward its spring zero

#### `SimSwerveModule`, `SimGyroIO`

**Status:** Not started

- [ ] Steer and drive plants per module; `SimGyroIO` integrates chassis omega
- [ ] Wheel slip off by default

### Sensors

#### `SimAbsoluteEncoderIO` — implements `IAbsoluteEncoderIO`

**Status:** Not started

- [ ] Reads a plant's angle with an offset, inversion, and optional seeded noise

### `SimHarness` (test helper)

**Status:** Not started

- [ ] `step(n)`: runs `periodic()` on registered subsystems, advances each plant by `dt`, advances
    sim time
- [ ] `runUntil(condition, timeoutSecs)` returns elapsed time or fails at timeout

---

## Phase 3B — Closed-loop sim tests

### FF validation (highest value)

**Status:** Not started

The first real check that the physics-based `FF` factories produce the right voltages.

- [ ] `rotatingArm`: with kP = 0, the arm holds horizontal within tolerance
- [ ] `multiStageElevator`: with kP = 0, the elevator holds mid-travel within tolerance
- [ ] `springTurret`: holds position across the calibrated range
- [ ] `gyroscopicTurret`: turret tracks while the flywheel spins

### `MechanismUnit` in sim

**Status:** Not started

- [ ] Homing: drive into the sim hard stop, current rises, encoder zeroes (today's test uses
    hand-set current values)
- [ ] Travel limit latches at the hard stop and clears when reversed
- [ ] Encoder-sync followers: extra friction on one side, correction keeps sides within deadband
- [ ] Software motion profile reaches the setpoint without overshoot

### `ElevatorMechanism` in sim

**Status:** Not started

- [ ] Reaches setpoint within N seconds, inside soft limits, settles without oscillating
- [ ] Carries a game piece (extra mass) and still holds

### `ShooterMechanism` in sim

**Status:** Not started

- [ ] Flywheel spin-up time to READY
- [ ] Recovery after a shot; `isReady()` drops and comes back
- [ ] Turret + hood + flywheel all reach READY together

### `SwerveModule` in sim

**Status:** Not started

- [ ] Steers to a new angle the short way (never more than 90°)
- [ ] Holds drive velocity under load

### `SwerveDrive` in sim

**Status:** Not started

- [ ] Drive a 10 ft square; odometry closes within tolerance
- [ ] Field-relative forward still drives away from the driver at 90° and 180° heading
- [ ] `driveWithHeadingBound` / `drivePointAt` converge on the target heading

### `ShooterAimController` in sim

**Status:** Not started

- [ ] On-the-move shot: robot drives past the target, turret stays inside its soft limits

---

## Phase 4 — Integration

**Status:** Not started

- [ ] `RobotContainer` builds in sim for each `DRIVER_CONTROLLER` setting
- [ ] Scheduler runs 500 loops (10 s) in teleop with no exceptions or loop overruns
- [ ] A test auto (from `TODOs.md`) runs to completion; final pose within tolerance of the path end
- [ ] Sim objects hooked into `Robot.simulationPeriodic()`, so `./gradlew run` shows moving
    mechanisms in AdvantageScope / Elastic

---

## Not planned

| Class | Why |
|---|---|
| `ExampleCommand`, `ExampleSubsystem`, `Autos` | Template stubs; test when they hold real logic |
| `Main`, `Constants` | No logic |
| `NovaMotor` | Now on ThriftyLib 2027, which simulates the Nova; not scheduled yet |
| `CTREMotor`, `REVMotor` | Optional, later: check their unit conversions with `TalonFXSimState` / `SparkSim` |
| `AprilTagFieldCalTab` | Dashboard UI; covered indirectly by `AprilTagFieldCal` tests |

---

## Bugs found

| ID | Class | Bug | Test | Fix |
|---|---|---|---|---|
| B1 | `SwerveDrive.getPoseAtTime()` (now `PoseHistory`) | Heading interpolated as raw radians: 179° → −179° gave 0° at the midpoint instead of 180°; −170° → 170° gave −85° at 25% instead of −175°. Game-piece back-projection put pieces behind the robot when it faced near 180°. | `7fa2e25` | `0325255` |
| B3 | `MotorIOConfig.withGearRatio()` | Checked `ratio <= 0`, which is false for NaN, so NaN and infinity were accepted; NaN turns every position and setpoint into NaN. The only gear ratio check (`MechanismConfig` passes values through). | `f12f01c` | `a7732eb` |
| B5 | `ShooterCalculator` | (1) On the move, the turret angle is taken relative to the heading the robot will have *after the flight*, not at release: −67.5° off when spinning at 90°/s with 0.75 s ToF. (2) Linear and angular acceleration are projected over the flight, but the ball keeps only its release velocity: ~10.6° off from rest at 10 ft/s². (3) A turret config without soft limits gives NaN heading bounds, which feed the drive heading controller. | `2017ff2`, `7ad81a3` | `6d02a7c` (heading bounds), `af9cf9b` (release-time model; signature 17 → 9 parameters) |
| B6 | `SwerveDrive.computeOdometryState()` | `DriveOdometryState` documents velocity and acceleration headings as field-relative, and `ShooterAimController`, `FF.pivotingElevator` and `ElevatorMechanism` read them that way, but they were computed in the robot frame (`toChassisSpeeds()`, Pigeon accelerations). On-the-move aim and the elevator inertia terms were wrong whenever the robot wasn't facing 0°. | `ae9cc88` (seam `ea1e81d`) | `122e46b` |
| B7 | `ShotProfile` / `ShooterConstants` pivot offset | Docs said +X = right, +Y = forward; the code uses the WPILib robot frame (+X = forward, +Y = left), and the constants followed the docs, placing the pivot 90° off. Decision: keep the code, change docs and constants (same physical point). | `ef650bf` (convention test) | `ef650bf` |
| B8 | `SwerveDrive.computeOdometryState()` | Encoder `linearAccelerationMagnitude` is the signed change in *speed* (negative when braking), but `linearAccelerationHeading` is the direction of the acceleration *vector*. Braking while driving forward gives a backward heading and a negative magnitude, so consumers (`mag × cos(heading − robotHeading)` in both elevator feed-forwards) read forward acceleration. The IMU bucket uses `hypot` (always ≥ 0), so the blend mixes the two conventions. Fixed: magnitude = `hypot(ax, ay)`. Found by reading. | `a2bdc51` | `bb28349` |
| B9 | `SwerveDrive.computeOdometryState()` blend | Blended magnitudes weight the encoder by alpha, but `blendAngle(enc, imu, alpha)` weights the *IMU* by alpha, so at 0.7 the speed is 70% encoder and its direction 70% IMU. Blending magnitude and direction separately also lets a zero vector's meaningless direction (`atan2(0, 0) = 0`) pull the result toward field +X. Fixed: blend the x/y components, then take magnitude and direction. | `bab8d6d` | `a50c775` |
| B10 | `SwerveDrive.computeOdometryState()` blend | `DriveOdometryState` and `SwerveConstants` document angular velocity/acceleration as IMU-dominant, but the code gives the IMU `1 − alpha` (30% at the default 0.7). Fixed: IMU weight alpha, encoder `1 − alpha`, as documented. | `bab8d6d` | `fe2b471` |
| B11 | `MotorModels` | Constants that match no published set. Minion stall torque 2.14 N·m instead of 3.17 (feed-forward 48% too high); Kraken X44 5.6 instead of 5.01 (11% too low); Kraken X60 mixed FOC torque with the non-FOC free speed (no effect today). No mechanism on the robot used them yet. | `484dc09` | `9efd7f7` |
| B4 | `ShooterCalculator` table lookup | A one-row table returns NaN rpm / hood / ToF for any other distance (groups with < 2 rows are skipped), and two rows at the same distance at the table edge give ±Infinity rpm when extrapolating (divide by zero). No warning either way. Likely early in a season. | `77b191e`, `be862d6` | `cdcb74c` (nearest-row fallback), `0284147` (`ShotProfile` rejects duplicate rows) |
| B2 | `ThriftyAnalogEncoder.getAbsoluteAngleRad()` | Returned 2π instead of 0 when the reading equals the offset (`MathUtil.inputModulus(x, 0, 1)` maps a whole turn to 1). Breaks the [0, 2π) contract; likely right after measuring offsets. Low severity: 2π and 0 point the same way. | `e85aa78` | `35ce09a` |

## Open questions

Behavior a test surfaced that needs a decision before changing.

| ID | Where | Question | Status |
|---|---|---|---|
| Q1 | `SwerveDrive.POSE_HISTORY_SIZE` | 4 entries at 50 Hz span **60 ms** (oldest to newest), not the "~80 ms" its comments and CLAUDE.md claim. CLAUDE.md quotes ML detection latency of 20–60 ms, so slow frames sit at the edge and fall back to the oldest pose without interpolating (about 8 cm of error per extra 20 ms at 4 m/s). Raise the capacity (e.g. 10 = 180 ms) and fix the comments? | **Resolved 2026-12-06:** raised to 10 entries (180 ms); comments, CLAUDE.md and ARCHITECTURE.md corrected. |
| Q2 | `MotorIOConfig.withSoftLimits()` (and `MechanismConfig`) | Soft limits are never checked against each other. Reverse above forward is accepted; on a TalonFX that blocks motion in both directions. Reject it when both sides are set? | **Resolved 2026-12-07:** rejected in `MotorIOConfig` and `MechanismConfig` when reverse ≥ forward (`cc40ad8`). |
| Q5 | `ShooterCalculator` console output | `calculateStaticShot` prints 4 lines and `calculateOnTheMove` 9 lines on every call, and `ShooterAimController.periodic()` calls them every 20 ms while aiming: 200–450 console lines/s on the roboRIO (a common cause of loop overruns), and none of it goes through `Dashboard`. Remove the prints and log the useful values (distance, ToF, converged) from `ShooterAimController` with `Dashboard.log`? | **Resolved 2026-12-07:** prints removed; `ShooterAimController` logs the solution under `ShooterAim/` (`b038bad`). |
| Q3 | `ShooterCalculator` hood-group choice | The group whose bracket midpoint is closest to the distance wins, even if that group has to *extrapolate* while another group *interpolates*. Example: hood 30° rows at 5 and 25 ft, hood 40° rows at 18 and 20 ft; at 21 ft the 40° group wins (midpoint 19, off by 2) over the 30° group (midpoint 15, off by 6), so it extrapolates and warns. Prefer any group that brackets the distance? | **Approved 2026-12-07.** User's point: a tight pair extrapolated 1 ft can beat a 20 ft-wide interpolation. Also found: the midpoint metric is backward for interpolation (the midpoint is where interpolation is *least* accurate), so it prefers wide brackets. Proposal: score each group by distance to its nearest row, ×2 when it must extrapolate; lowest score wins; warn out-of-range only when no group brackets the distance. **Resolved 2026-12-07:** implemented as proposed (tests `d67d181`, change `12f6559`). |
| Q4 | B4 fix | (a) One-row fallback: when no group has two rows, use the nearest row's values and warn out-of-range. (b) Duplicates: reject rows with the same target, hood angle, and distance when building the `ShotProfile` (which RPM is right is ambiguous). Recommended: both. | **Resolved 2026-12-07:** both applied (B4). |
| Q6 | `ConfigVerifier.verify()` | If one device's `verifyConfig()` throws (for example, inside a vendor library), the exception leaves `runAll()`, which runs in the `RobotContainer` constructor: the robot program stops at boot, and no other device is checked or reported. Catch it per device, report that device as failed, and continue? | Deferred 2026-12-30, tracked in `TODOs.md` (recommended: yes) |
| Q7 | `MotorModels.NEO` | 3.36 N·m / 166 A / 5880 RPM matches nothing REV publishes. NEO V1.1: 2.6 / 105 / 5676 (empirical, also WPILib's values) or 3.75 / 150 (theoretical). NEO 2.0: 3.75 / 150 / 5676 (theoretical). Which NEO does the team use, and which set? | **Resolved 2026-12-30:** `NEO` uses the V1.1 empirical values (test `99d1975`, fix `d6bf1ef`); `NEO_2` added with the theoretical ones (`fccf2b0`). |

---

## Coverage

Line % / branch %, from `./gradlew coverageSummary`. Add a row when a phase finishes or the numbers move a lot.

| Date | Commit | Tests | `frc.lib` | `frc.robot` | Overall |
|---|---|---|---|---|---|
| 2026-12-06 | `256ad61` | 111 | 48% / 37% | 7% / 1% | 32% / 25% |
| 2026-12-06 | `35ce09a` | 119 | 49% / 37% | 7% / 1% | 33% / 25% |
| 2026-12-06 | `0325255` | 132 | 49% / 38% | 7% / 1% | 33% / 27% |
| 2026-12-07 | `77b191e` | 199 (2 failing, B4) | 53% / 42% | 7% / 1% | 35% / 30% |
| 2026-12-07 | `12f6559` | 211 | 53% / 43% | 7% / 1% | 36% / 31% |
| 2026-12-07 | `2017ff2` | 223 (3 failing, B5) | 57% / 45% | 7% / 1% | 38% / 32% |
| 2026-12-07 | `b038bad` | 226 | 56% / 45% | 7% / 1% | 38% / 32% |
| 2026-12-07 | `ef650bf` | 232 | 59% / 46% | 14% / 4% | 42% / 33% |
| 2026-12-30 | `190a37d` (WPILib 2027) | 244 (3 failing, B9 and B10) | 59% / 45% | 13% / 4% | 42% / 33% |

---

## Session log

| Date | Work done |
|---|---|
| 2026-12-05 | Revived branch (fast-forward to master `7447a62`), renamed to `unit-tests`. Baseline 106 tests passing. Wrote this plan. Found B1 while reading for edge cases. |
| 2026-12-06 | Phase 0: JaCoCo + `coverageSummary` task, `HalExtension` and `TestAsserts` (3 classes migrated), `README.md`. 111 tests passing. Baseline coverage 32% lines / 25% branches. Left: JaCoCo walkthrough together. |
| 2026-12-06 | JaCoCo walkthrough on `ThriftyAnalogEncoder` (0% → 100%, 8 tests). Found and fixed B2. Phase 0 done. 119 tests passing. Next: B1 (`PoseHistory`). |
| 2026-12-06 | B1: extracted `PoseHistory` from `SwerveDrive`, 13 tests, fixed heading wrap. Raised Q1 (pose history window is 60 ms, not 80). 132 tests passing. |
| 2026-12-06 | Q1: pose history raised from 4 to 10 entries (180 ms window); docs corrected; window test added. 133 tests passing. |
| 2026-12-07 | Phase 1: `MotorIOConfig` (B3 found and fixed), `DriveInput`, `SwerveHardware`, `ShotProfile`; B4 tests committed failing. Raised Q2–Q4. 199 tests, 2 failing by design (B4). |
| 2026-12-07 | B4 fixed (nearest-row fallback + duplicate rows rejected), robot shot table test, Q2 fixed (soft limit order in both config builders). Q3 design proposed. 206 tests passing. |
| 2026-12-07 | Q3: hood group chosen by distance to measured data (extrapolation ×2); verified no change to the robot's current shots. 211 tests passing. |
| 2026-12-07 | `ShooterCalculator` finished to 100% line coverage: on-the-move path, constructors, edges. Found B5 (release-time physics, NaN heading bounds) and Q5 (console prints every loop). 223 tests, 3 failing by design (B5). |
| 2026-12-07 | B5 fixed (release-time on-the-move model, full-circle turret bounds), `ShooterOutput` distance + ToF, Q5 fixed (Dashboard logging). `ShooterCalculator` done. Found B6 (odometry velocity frame) and B7 (pivot offset frame). 226 tests passing. |
| 2026-12-07 | B6 fixed (odometry velocity/acceleration now field-relative; `RobotLogger.init(DataLog)` seam so `SwerveDrive.periodic()` runs in tests). B7 fixed (pivot offset documented in the WPILib frame, constants converted, convention test). Found B8 (acceleration magnitude sign). 232 tests passing. |
| 2026-12-07 | B8 fixed (acceleration magnitude is now the vector size; heading carries direction). 233 tests passing. |
| 2026-12-07 | `DriveOdometryState`: 11 new tests with exact sim timing (13 pass). Found B9 (blend direction weighting, polar blending) and B10 (angular blend not IMU-dominant); fixes proposed. Pigeon named in docs. |
| 2026-12-30 | Merged `unit-tests` into `2027-unit-tests` and ported the tests to WPILib 2027 (package names, 3.3 V encoder rail, CAN port in the config copy test, JaCoCo 0.8.14). 244 tests, 3 failing by design (B9, B10), the same as on `unit-tests`. |
| 2026-12-30 | B9 fixed (`a50c775`: blend x/y components) and B10 fixed (`fe2b471`: IMU weighted by alpha for rotation). 244 tests passing. |
| 2026-12-30 | `DriveOdometryState` done: blend weight limit tests, and a changed weight now applies in the same loop (`dd2dff2`). 246 tests passing. |
| 2026-12-30 | `Units` done: no bugs found. Non-finite angles documented as passing through as NaN. 273 tests passing. |
| 2026-12-30 | `ConfigVerifier` and `ConfigVerifyResult` done: no bugs found, raised Q6 (a throwing device stops the robot program). Added `DashboardCapture`. 284 tests passing. |
| 2026-12-30 | `RobotLogger` done: no bugs found; swapping two log paths on purpose fails the test. Q6 deferred to `TODOs.md`. 287 tests passing. |
| 2026-12-30 | `MotorModels`: found and fixed B11 (Minion, Kraken X44, Kraken X60 constants), raised Q7 (NEO). 297 tests passing. |
| 2026-12-30 | Q7 resolved: NEO V1.1 constants corrected, `NEO_2` added. `MotorModels` done. 299 tests passing. |

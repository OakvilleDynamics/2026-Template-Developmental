# FRC Team 8719 Robot Template

Swerve drive robot code for FRC Team 8719: WPILib 2027 alpha 7 (Java 25, SystemCore), Phoenix 6, PhotonVision,
PathPlannerLib.

## Build and test

Gradle needs a Java 25 JDK. The WPILib 2027 installer includes one; point `JAVA_HOME` at it when
running from a plain terminal.

```bash
export JAVA_HOME=~/wpilib/2027_alpha7/jdk     # Windows: C:\Users\Public\wpilib\2027_alpha7\jdk

./gradlew build              # compile + run all tests
./gradlew test               # run all tests (also writes the coverage report)
./gradlew coverageSummary    # tests + per-class line/branch coverage in the terminal
./gradlew run                # run the robot in desktop simulation
./gradlew deploy             # deploy to the robot
```

Reports:

- Test results: `build/reports/tests/test/index.html`
- Code coverage: `build/reports/jacoco/test/html/index.html`

## Docs

| File | What it covers |
|---|---|
| `CLAUDE.md` | Architecture, conventions, and subsystem reference |
| `docs/ARCHITECTURE.md` | Design details, including the motor abstraction |
| `docs/DRIVETRAIN_BRINGUP.md` | Step-by-step first power-on of the drivetrain |
| `docs/TESTING_PLAN.md` | Unit testing plan and progress tracker |

# Swerve project

A swerve drive on the Starforge library, taken from [Starforge Manta](https://github.com/Team-11785/starforge-manta), FRC 6328's
2025 robot rebuilt on the [Starforge](https://github.com/Team-11785/starforge) library. Its
mechanisms, scoring, vision and LEDs are removed.

**The numbers are 6328 Manta's**: 6.122:1 drive, 21.43:1 steer, 1.9413 in wheels, 22.75 in track,
62 kg (an estimate) and their CAN IDs. The encoder offsets are placeholders. Change
`generated/TunerConstants.java` and `Constants.java` before running this on another robot.

## Run it

Starforge must be in your local Maven repository first:

```bash
cd ../starforge && JAVA_HOME=~/wpilib/2026/jdk ./gradlew publishToMavenLocal
```

Then, here:

```bash
JAVA_HOME=~/wpilib/2026/jdk ./gradlew build          # format and compile
JAVA_HOME=~/wpilib/2026/jdk ./gradlew simulateJava   # interactive sim
tools/replay/check_replay.sh                         # scripted drive, replay, compare
```

In AdvantageScope, use the 2025 field and `RealOutputs/FieldSimulation/RobotPosition`, the robot's
true position. `RealOutputs/Odometry/Robot` is where the robot thinks it is.

## Controls

| Driver (port 0) | Does |
| --- | --- |
| Left stick | field-relative drive |
| Right stick | turn |
| A (hold) / X / B | face 0° / X-lock / re-zero heading |

## Where to look

| File | What |
| --- | --- |
| `generated/TunerConstants.java` | the drivetrain; drive gains per wheel rotation |
| `Constants.java` | mass, bumpers, motors, signal rates, start pose |
| `RobotContainer.java` | assembles the robot, button bindings, auto chooser |
| `di/DriveContainer.java`, `di/TunerModules.java` | Starforge's swerve from TunerConstants |
| `di/RealHardware.java`, `di/SimHardware.java`, `di/ReplayHardware.java` | the three ways to run |

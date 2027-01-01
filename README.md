# Swerve project

A swerve drive on the Starforge library, taken from [Starforge Manta](https://github.com/Team-11785/starforge-manta), FRC 6328's
2025 robot rebuilt on the [Starforge](https://github.com/Team-11785/starforge) library. Its
mechanisms, scoring, vision and LEDs are removed.

## The robot

SDS MK5n modules (R3, 5.27:1), Kraken X60 drive and X44 steer, 0.10 m wheels, wheels 0.59 m apart
front to back and 0.605 m left to right, everything on the roboRIO CAN bus. Heading comes from the Pigeon 2, then the T265, then the
wheel encoders. These numbers match
[swerve-drive-controler](https://github.com/Team-11785/swerve-drive-controler).

**Check before driving the real robot**, in this order:

1. CAN IDs in `generated/TunerConstants.java`
2. Motor directions
3. The four encoder offsets (all 0 now)
4. The drive pinion: 16 teeth is R3, 14 is R2, 12 is R1
5. How the Pigeon 2 is mounted
6. Weight and bumper size, marked `TODO-measure` in `Constants.java`

It drives like swerve-drive-controler: full stick is 20% of top speed (about 1.2 m/s) and turning is
30°/s, in the sim too. Change them live with `/Tuning/DriverSpeedLimit` and
`/Tuning/DriverTurnDegreesPerSecond`, or in `Constants.java`.

The **Safety** switch is on every time the real robot starts, and nothing moves until you turn it off
with Y or `SmartDashboard/Safety`.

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
| Right stick | face where the stick points |
| Left trigger (hold) | slow mode, 40% |
| Start | re-zero heading |
| X (hold) / B (hold) | wheels in an X / wheels straight |
| Y | Safety on or off |

## Where to look

| File | What |
| --- | --- |
| `generated/TunerConstants.java` | the drivetrain; drive gains per wheel rotation |
| `Constants.java` | mass, bumpers, motors, signal rates, start pose |
| `RobotContainer.java` | assembles the robot, button bindings, auto chooser |
| `di/DriveContainer.java`, `di/TunerModules.java` | Starforge's swerve from TunerConstants |
| `di/RealHardware.java`, `di/SimHardware.java`, `di/ReplayHardware.java` | the three ways to run |

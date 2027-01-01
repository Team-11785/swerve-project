# Architecture

The swerve drive, its physics sim, commands and tuning tests come from Starforge; this repo holds the
robot's numbers and wiring. Every class gets what it needs through its constructor, and
`RobotContainer` is the only place the robot is assembled.

```
RobotContainer            composition root: hardware for the mode, drive, auto chooser, bindings
  di/                     how the robot is put together
    RobotHardware         interface: creates IO objects
      RealHardware        Krakens + CANcoders + Pigeon 2 + T265
      SimHardware         maple-sim drivetrain on Arena2025Reefscape
      ReplayHardware      empty IO, AdvantageKit fills it from the log
    DriveContainer        module IOs + the gyros -> Starforge's SwerveDriveFactory
    SafeModuleIO          keeps a module off while Safety is on or its encoder is lost
    TunerModules          the only reader of generated/TunerConstants
  controls/               the driver's side, the same as swerve-drive-controler
    DriveWithJoysticks    the sticks; DriverFeel holds its numbers
    SafetySwitch          the dashboard's Safety switch
  generated/TunerConstants  the drivetrain; drive gains per wheel rotation
  diagnostics/LoopStage   the stages Robot times each loop
```

## Rules

1. **Hardware only behind an IO interface.** Logged inputs are the only way data enters the robot
   code, which is what makes log replay work.
2. **No globals in subsystems.** Only `RobotContainer` and `di/` read `TunerConstants` or
   `Constants`.
3. **Swap behavior with a strategy, not an `if`.** New hardware is a new `RobotHardware`.
4. **Library `@AutoLogOutput`s need `StarforgeAutoLogOutputs.allow()`** in the `Robot` constructor.
5. **One Phoenix refresh per loop**, in `RobotContainer.refreshSensors()`, before the scheduler.

The drive Talon measures wheel rotations, so Slot0 kP and kV are per wheel rotation: TunerConstants
multiplies the per-motor-rotation values by the drive ratio. Drive kS is still 0; measure it.

# swerve-project

Team 11785 swerve robot code (WPILib 2026), built on the
[Starforge](https://github.com/Team-11785/starforge) library.

## Setup

Starforge is not on a public Maven site yet. Publish it to your computer once, and again whenever
the library changes:

```bash
git clone https://github.com/Team-11785/starforge.git && cd starforge
JAVA_HOME=~/wpilib/2026/jdk ./gradlew publishToMavenLocal
```

Then build this project:

```bash
JAVA_HOME=~/wpilib/2026/jdk ./gradlew build
```

## After regenerating TunerConstants

Keep the `kDriveGearRatio` factor on the drive kP and kV. Tuner X writes them per motor rotation,
and Starforge uses them per wheel rotation.

package frc.robot.di;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.controls.SafetySwitch;
import java.util.List;
import java.util.concurrent.locks.Lock;
import org.team11785.starforge.swerve.Drive;
import org.team11785.starforge.swerve.DriveConfig;
import org.team11785.starforge.swerve.ModuleCorner;
import org.team11785.starforge.swerve.NamedGyro;
import org.team11785.starforge.swerve.SwerveDriveFactory;
import org.team11785.starforge.swerve.io.ModuleIO;
import org.team11785.starforge.swerve.tuner.TunerSwerve;

/**
 * Builds the drive from Starforge's swerve. The graph is the same for real, sim and replay; only
 * the {@link RobotHardware} passed in differs, which is what keeps replay faithful. Heading comes
 * from the first connected of the Pigeon 2, the T265 and the wheel encoders.
 */
public class DriveContainer {
  private static final String PIGEON_2_LOG_NAME = "Pigeon2";
  private static final String T265_LOG_NAME = "T265";

  private final TunerSwerve swerve = TunerModules.swerve();
  private final DriveConfig config = swerve.driveConfig();
  private final Drive drive;

  public DriveContainer(RobotHardware hardware, Lock odometryLock, SafetySwitch safety) {
    ModuleIO[] moduleIOs = createModuleIOs(hardware, safety);
    List<NamedGyro> gyros =
        List.of(
            new NamedGyro(hardware.createPigeon2IO(), PIGEON_2_LOG_NAME),
            new NamedGyro(hardware.createT265IO(), T265_LOG_NAME));
    hardware.start();
    drive = SwerveDriveFactory.create(moduleIOs, gyros, config, odometryLock);
  }

  public Drive getDrive() {
    return drive;
  }

  public DriveConfig getConfig() {
    return config;
  }

  /**
   * Logs the drive gains next to what the motor model and the robot's mass predict, and warns when
   * drive kS is 0 while the sim models drive friction or kV looks written per motor rotation.
   */
  public void reportDriveFeedforward(
      DCMotor driveMotor, double robotMassKilograms, double wheelInertiaKgMetersSquared) {
    swerve
        .driveFeedforwardCheck(
            swerve.driveMotorModel(driveMotor, robotMassKilograms, wheelInertiaKgMetersSquared))
        .report();
  }

  private static ModuleIO[] createModuleIOs(RobotHardware hardware, SafetySwitch safety) {
    ModuleCorner[] corners = ModuleCorner.values();
    ModuleIO[] moduleIOs = new ModuleIO[corners.length];
    for (int i = 0; i < corners.length; i++) {
      moduleIOs[i] = new SafeModuleIO(hardware.createModuleIO(corners[i]), safety);
    }
    return moduleIOs;
  }
}

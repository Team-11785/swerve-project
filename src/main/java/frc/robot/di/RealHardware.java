package frc.robot.di;

import org.team11785.starforge.hardware.phoenix.PhoenixContext;
import org.team11785.starforge.swerve.ModuleCorner;
import org.team11785.starforge.swerve.io.GyroIO;
import org.team11785.starforge.swerve.io.ModuleIO;
import org.team11785.starforge.swerve.io.phoenix.GyroMountPose;
import org.team11785.starforge.swerve.tuner.TunerSwerve;

/** The real robot: Kraken drive and steer motors with CANcoders, and a Pigeon 2. */
public class RealHardware implements RobotHardware {
  private final TunerSwerve swerve = TunerModules.swerve();
  private final PhoenixContext phoenix;
  private final GyroMountPose pigeonMountPose;

  public RealHardware(PhoenixContext phoenix, GyroMountPose pigeonMountPose) {
    this.phoenix = phoenix;
    this.pigeonMountPose = pigeonMountPose;
  }

  @Override
  public ModuleIO createModuleIO(ModuleCorner corner) {
    return swerve.talonFXModuleIO(corner.ordinal(), phoenix);
  }

  @Override
  public GyroIO createPigeon2IO() {
    return swerve.pigeon2(pigeonMountPose, phoenix);
  }

  @Override
  public void start() {
    phoenix.odometryThread().start();
  }
}

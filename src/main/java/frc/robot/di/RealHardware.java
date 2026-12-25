package frc.robot.di;

import edu.wpi.first.networktables.NetworkTableInstance;
import org.team11785.starforge.hardware.phoenix.PhoenixContext;
import org.team11785.starforge.swerve.ModuleCorner;
import org.team11785.starforge.swerve.io.GyroIO;
import org.team11785.starforge.swerve.io.ModuleIO;
import org.team11785.starforge.swerve.io.phoenix.GyroMountPose;
import org.team11785.starforge.swerve.io.t265.GyroIOT265;
import org.team11785.starforge.swerve.tuner.TunerSwerve;

/** The real robot: Talon FX + CANcoder swerve modules and a Pigeon 2 from TunerConstants. */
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
  public GyroIO createT265IO() {
    return new GyroIOT265(NetworkTableInstance.getDefault());
  }

  @Override
  public void start() {
    phoenix.odometryThread().start();
  }
}

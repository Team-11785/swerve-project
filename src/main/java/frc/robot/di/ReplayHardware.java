package frc.robot.di;

import org.team11785.starforge.swerve.ModuleCorner;
import org.team11785.starforge.swerve.io.GyroIO;
import org.team11785.starforge.swerve.io.GyroIONone;
import org.team11785.starforge.swerve.io.ModuleIO;
import org.team11785.starforge.swerve.io.ModuleIONone;

/** Log replay: no hardware at all. AdvantageKit fills every IO's inputs from the log file. */
public class ReplayHardware implements RobotHardware {
  @Override
  public ModuleIO createModuleIO(ModuleCorner corner) {
    return new ModuleIONone();
  }

  @Override
  public GyroIO createPigeon2IO() {
    return new GyroIONone();
  }

  @Override
  public GyroIO createT265IO() {
    return new GyroIONone();
  }
}

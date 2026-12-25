package frc.robot.di;

import org.team11785.starforge.swerve.ModuleCorner;
import org.team11785.starforge.swerve.io.GyroIO;
import org.team11785.starforge.swerve.io.ModuleIO;

/**
 * Creates the IO objects for one way of running the robot: {@link RealHardware}, {@link
 * SimHardware} or {@link ReplayHardware}. Everything above the IO layer is built the same way for
 * all three, which is what keeps replay faithful.
 */
public interface RobotHardware {
  ModuleIO createModuleIO(ModuleCorner corner);

  GyroIO createPigeon2IO();

  GyroIO createT265IO();

  /** Starts background work (like the odometry thread) once every IO object exists. */
  default void start() {}

  /** Advances the physics world by one robot loop. Only the sim has one. */
  default void simulationPeriodic() {}
}

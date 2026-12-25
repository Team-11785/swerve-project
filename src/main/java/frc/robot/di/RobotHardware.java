package frc.robot.di;

import org.team11785.starforge.swerve.ModuleCorner;
import org.team11785.starforge.swerve.io.GyroIO;
import org.team11785.starforge.swerve.io.ModuleIO;

/**
 * Creates the IO objects for one way of running the robot: real hardware, physics sim, or log
 * replay. Everything above the IO layer is built the same way for all three.
 */
public interface RobotHardware {
  ModuleIO createModuleIO(ModuleCorner corner);

  GyroIO createPigeon2IO();

  /** The backup gyro: a RealSense T265 read over NetworkTables from the t265-roborio bridge. */
  GyroIO createT265IO();

  /** Starts background work (like the odometry thread) once every IO object exists. */
  default void start() {}

  /** Advances the physics world by one robot loop. Only the sim has one. */
  default void simulationPeriodic() {}
}

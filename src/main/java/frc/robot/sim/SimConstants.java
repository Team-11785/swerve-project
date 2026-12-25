package frc.robot.sim;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

/** How the physics sim is set up. */
public final class SimConstants {
  private static final double START_X_METERS = 2.0;
  private static final double START_Y_METERS = 7.0;

  /** The field's bumps are made to be driven over, so the flat physics sim leaves them open. */
  public static final boolean RAMPS_ARE_WALLS = false;

  /** Where "Example Auto" starts. PathPlanner resets only the odometry, so the two must match. */
  public static final Pose2d START_POSE =
      new Pose2d(START_X_METERS, START_Y_METERS, Rotation2d.kZero);

  private SimConstants() {}
}

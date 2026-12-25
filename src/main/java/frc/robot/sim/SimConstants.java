package frc.robot.sim;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

/** How the physics sim is set up. */
public final class SimConstants {
  private static final double START_X_METERS = 2.0;
  private static final double START_Y_METERS = 7.0;

  /** False drives through everything. Set to true to test autos against the 2026 field. */
  public static final boolean FIELD_HAS_WALLS = false;

  /**
   * The robot stands on the blue side, so the sim opens on blue and forward leads onto the field.
   */
  public static final AllianceStationID START_ALLIANCE_STATION = AllianceStationID.Blue1;

  /**
   * Where "Example Auto" starts. PathPlanner resets only the odometry, so the two must match. The
   * odometry starts here in every mode, because replay cannot tell a sim log from a real one.
   */
  public static final Pose2d START_POSE =
      new Pose2d(START_X_METERS, START_Y_METERS, Rotation2d.kZero);

  private SimConstants() {}
}

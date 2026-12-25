package frc.robot.drive;

import edu.wpi.first.math.system.plant.DCMotor;
import org.team11785.starforge.swerve.io.phoenix.GyroMountPose;
import org.team11785.starforge.swerve.pathplanner.PathPlannerSettings;
import org.team11785.starforge.swerve.sim.ChassisPhysics;

/**
 * Everything about the drivetrain that Tuner X does not generate. The mass, moment of inertia,
 * wheel grip and bumper size match {@code deploy/pathplanner/settings.json}; measure the ones
 * marked TODO-measure on the robot.
 */
public final class DriveConstants {
  /**
   * TODO-measure: the CAD's weight with battery and an aluminum belly plate. The CAD has no bumpers
   * or wiring, so replace it with a scale reading.
   */
  private static final double ROBOT_MASS_KG = 23.3;

  private static final double BUMPER_LENGTH_METERS = 0.9;
  private static final double BUMPER_WIDTH_METERS = 0.9;

  /**
   * TODO-measure: SDS publishes no grip figure for spike grip; this is maple-sim's for neoprene.
   */
  private static final double SPIKE_GRIP_TREAD_COEFFICIENT_OF_FRICTION = 1.426;

  private static final double MAPLE_SIM_COTS_STEER_INERTIA_KG_METERS_SQUARED = 0.03;
  private static final double ROBOT_MOMENT_OF_INERTIA_KG_METERS_SQUARED = 2.5;
  private static final double PATHPLANNER_WHEEL_COEFFICIENT_OF_FRICTION = 1.2;
  private static final double PATH_TRANSLATION_KP = 5.0;
  private static final double PATH_ROTATION_KP = 5.0;
  private static final int ONE_MOTOR = 1;

  /**
   * TODO-measure: how the Pigeon 2 is mounted. Bolt it down, run Tuner X's mount calibration, and
   * copy the yaw, pitch and roll it reports. All zero means flat with its arrow pointing forward.
   * The Pigeon's CAN id comes from TunerConstants.
   */
  public static final GyroMountPose PIGEON_2_MOUNT_POSE = GyroMountPose.FLAT_FACING_FORWARD;

  /**
   * TODO-measure: the robot body for the physics sim. Weigh the robot with battery and bumpers, and
   * measure the bumpers outside to outside. The wheel grip is maple-sim's figure for neoprene tread
   * (Colsons 0.90, neoprene 1.43, blue nitrile 1.54). The steer inertia is maple-sim's figure for
   * every COTS module; Tuner X's 0.004 kg·m² is too small for maple-sim to integrate.
   */
  public static final ChassisPhysics CHASSIS_PHYSICS =
      new ChassisPhysics(
          ROBOT_MASS_KG,
          BUMPER_LENGTH_METERS,
          BUMPER_WIDTH_METERS,
          SPIKE_GRIP_TREAD_COEFFICIENT_OF_FRICTION,
          MAPLE_SIM_COTS_STEER_INERTIA_KG_METERS_SQUARED);

  /** Kraken X60s without FOC, matching {@code RobotConstants.USE_FOC}. */
  public static final DCMotor DRIVE_MOTOR = DCMotor.getKrakenX60(ONE_MOTOR);

  /** Kraken X44s without FOC. */
  public static final DCMotor STEER_MOTOR = DCMotor.getKrakenX44(ONE_MOTOR);

  /**
   * TODO-measure: the drive wheel, gears and rotor seen at the wheel, kg·m². The drive kA check
   * adds the robot's mass at each wheel to this; 0.025 is the AdvantageKit template's figure.
   */
  public static final double DRIVE_WHEEL_INERTIA_KG_METERS_SQUARED = 0.025;

  /**
   * TODO-measure: steer kA from the "Steer SysId" autos, volts per mechanism rot/s². The sim turns
   * it into the steer inertia; 0 means not measured yet and keeps {@link #CHASSIS_PHYSICS}'s.
   */
  public static final double STEER_KA_VOLTS_PER_ROT_PER_SEC_SQ = 0.0;

  /** Sim-only drive velocity loop kP; kV comes from the motor model. */
  public static final double SIM_DRIVE_KP = 0.05;

  public static final double SIM_DRIVE_KD = 0.0;

  /** TODO-measure: the robot as PathPlanner models it, and its path-following kP. */
  public static final PathPlannerSettings PATH_PLANNER =
      new PathPlannerSettings(
          ROBOT_MASS_KG,
          ROBOT_MOMENT_OF_INERTIA_KG_METERS_SQUARED,
          PATHPLANNER_WHEEL_COEFFICIENT_OF_FRICTION,
          DRIVE_MOTOR,
          PATH_TRANSLATION_KP,
          PATH_ROTATION_KP);

  private DriveConstants() {}
}

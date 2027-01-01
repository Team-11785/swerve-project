// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.CANBus;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.controls.DriverFeel;
import frc.robot.generated.TunerConstants;
import org.team11785.starforge.hardware.phoenix.PhoenixSettings;
import org.team11785.starforge.swerve.io.phoenix.GyroMountPose;
import org.team11785.starforge.swerve.pathplanner.PathPlannerSettings;
import org.team11785.starforge.swerve.sim.ChassisPhysics;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. On a computer it is "sim" (physics sim), or "replay" (log replay from a file) when
 * the ROBOT_SIM_MODE environment variable is REPLAY.
 */
public final class Constants {
  /** Environment variable that picks the desktop mode: unset or SIM, or REPLAY. */
  public static final String SIM_MODE_ENV_VAR = "ROBOT_SIM_MODE";

  public static final Mode simMode = simModeFromEnvironment();
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  /** The bus every drivetrain device lives on. Change the bus name in TunerConstants. */
  public static final CANBus CAN_BUS = TunerConstants.kCANBus;

  /** Field Oriented Control on every Phoenix control request. It needs a Phoenix Pro license. */
  public static final boolean USE_FOC = false;

  /** High-frequency odometry rate. CAN FD (CANivore) can carry 250 Hz; the roboRIO bus 100 Hz. */
  public static final double ODOMETRY_HZ = CAN_BUS.isNetworkFD() ? 250.0 : 100.0;

  /** Rate for signals the code reacts to: velocities, positions, applied volts. */
  public static final double CONTROL_SIGNAL_HZ = 100.0;

  /** Rate for signals only used to watch the robot's health, like motor currents. */
  public static final double HEALTH_SIGNAL_HZ = 50.0;

  /** The Phoenix settings the drive uses. */
  public static final PhoenixSettings PHOENIX_SETTINGS =
      new PhoenixSettings(USE_FOC, CONTROL_SIGNAL_HZ, HEALTH_SIGNAL_HZ);

  /**
   * TODO-measure: how the Pigeon 2 is mounted. Bolt it down, run Tuner X's mount calibration, and
   * copy the yaw, pitch and roll it reports. Its CAN ID comes from TunerConstants.
   */
  public static final GyroMountPose PIGEON_2_MOUNT_POSE = GyroMountPose.FLAT_FACING_FORWARD;

  /**
   * Where the simulated robot is placed: on the blue starting line, facing away from the driver.
   * The odometry starts here in every mode, because replay cannot tell a sim log from a real one.
   */
  public static final Pose2d START_POSE = new Pose2d(7.2, 4.19, Rotation2d.kZero);

  /**
   * TODO-measure: swerve-drive-controler's estimate with battery, without bumpers, added up from
   * the parts. Replace it with a scale reading. Keep it equal to {@code
   * deploy/pathplanner/settings.json}.
   */
  private static final double ROBOT_MASS_KG = 22.0;

  /** TODO-measure: an estimate from the CAD's part weights. */
  private static final double ROBOT_MOMENT_OF_INERTIA_KG_METERS_SQUARED = 2.5;

  /** TODO-measure: the bumpers, outside to outside. The CAD has none. */
  private static final double BUMPER_LENGTH_METERS = 0.9;

  private static final double BUMPER_WIDTH_METERS = 0.9;

  /**
   * TODO-measure: SDS publishes no grip figure for spike grip; this is maple-sim's for neoprene.
   */
  private static final double SPIKE_GRIP_TREAD_COEFFICIENT_OF_FRICTION = 1.426;

  /** maple-sim's figure for every COTS module; Tuner X's 0.004 is too small for it to integrate. */
  private static final double STEER_INERTIA_KG_METERS_SQUARED = 0.03;

  private static final double PATH_PLANNER_WHEEL_COEFFICIENT_OF_FRICTION = 1.2;
  private static final double PATH_TRANSLATION_KP = 5.0;
  private static final double PATH_ROTATION_KP = 5.0;
  private static final int ONE_MOTOR = 1;

  /** The robot body for the physics sim. */
  public static final ChassisPhysics CHASSIS_PHYSICS =
      new ChassisPhysics(
          ROBOT_MASS_KG,
          BUMPER_LENGTH_METERS,
          BUMPER_WIDTH_METERS,
          SPIKE_GRIP_TREAD_COEFFICIENT_OF_FRICTION,
          STEER_INERTIA_KG_METERS_SQUARED);

  /** Kraken X60s without FOC, matching {@link #USE_FOC}. */
  public static final DCMotor DRIVE_MOTOR = DCMotor.getKrakenX60(ONE_MOTOR);

  /** Kraken X44s without FOC. */
  public static final DCMotor STEER_MOTOR = DCMotor.getKrakenX44(ONE_MOTOR);

  /** Full stick as a fraction of top speed, before {@link #DRIVER_SPEED_LIMIT_KEY} changes it. */
  public static final double DEFAULT_DRIVER_SPEED_LIMIT = 0.2;

  /** Full-speed turning, before {@link #DRIVER_TURN_LIMIT_KEY} changes it. */
  public static final double DEFAULT_DRIVER_TURN_DEGREES_PER_SECOND = 30.0;

  /** Change the limits live here. They are logged inputs, so a replay uses the recorded values. */
  public static final String DRIVER_SPEED_LIMIT_KEY = "/Tuning/DriverSpeedLimit";

  public static final String DRIVER_TURN_LIMIT_KEY = "/Tuning/DriverTurnDegreesPerSecond";

  /** The driver's feel, the same as in swerve-drive-controler. */
  public static final DriverFeel DRIVER_FEEL =
      new DriverFeel(
          0.1, // stick deadband
          0.4, // slow mode scale
          6.0, // acceleration, m/s^2
          Math.toRadians(60.0), // turn acceleration, rad/s^2
          4.0, // heading kP, rad/s per radian
          Math.toRadians(1.5), // heading tolerance
          0.7, // right stick push before the robot follows it
          Math.toRadians(6.0)); // right stick wobble

  /** The safety switch starts on everywhere but the sim. While it is on, no swerve motor moves. */
  public static final boolean SAFETY_ON_AT_START = currentMode != Mode.SIM;

  /**
   * TODO-measure: the drive wheel, gears and rotor seen at the wheel, kg·m². The drive kA check
   * adds the robot's mass at each wheel to this; 0.025 is the AdvantageKit template's figure.
   */
  public static final double DRIVE_WHEEL_INERTIA_KG_METERS_SQUARED = 0.025;

  /**
   * TODO-measure: steer kA from the "Steer SysId" tests, volts per mechanism rot/s². The sim turns
   * it into the steer inertia ({@code SteerMotorModel}); 0 means not measured yet and keeps the
   * inertia in {@link #CHASSIS_PHYSICS}.
   */
  public static final double STEER_KA_VOLTS_PER_ROT_PER_SEC_SQ = 0.0;

  /** The robot as PathPlanner models it, and its path-following kP. */
  public static final PathPlannerSettings PATH_PLANNER =
      new PathPlannerSettings(
          ROBOT_MASS_KG,
          ROBOT_MOMENT_OF_INERTIA_KG_METERS_SQUARED,
          PATH_PLANNER_WHEEL_COEFFICIENT_OF_FRICTION,
          DRIVE_MOTOR,
          PATH_TRANSLATION_KP,
          PATH_ROTATION_KP);

  private static Mode simModeFromEnvironment() {
    return "REPLAY".equalsIgnoreCase(System.getenv(SIM_MODE_ENV_VAR)) ? Mode.REPLAY : Mode.SIM;
  }

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }
}

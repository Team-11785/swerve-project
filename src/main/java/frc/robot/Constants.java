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

  /** Field Oriented Control on every Phoenix control request: 6328 ran Manta on Phoenix Pro. */
  public static final boolean USE_FOC = true;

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
   * copy the yaw, pitch and roll it reports. Manta's only gyro is a Pigeon 2; its CAN ID comes from
   * TunerConstants.
   */
  public static final GyroMountPose PIGEON_2_MOUNT_POSE = GyroMountPose.FLAT_FACING_FORWARD;

  /**
   * Where the simulated robot is placed: on the blue starting line. The odometry starts here in
   * every mode, because replay cannot tell a sim log from a real one.
   */
  public static final Pose2d START_POSE = new Pose2d(7.2, 4.19, Rotation2d.kPi);

  /**
   * The robot body for the physics sim. Bumpers are 6328's {@code robotWidth} (28 in frame plus 2
   * in bumpers each side). TODO-measure: Manta's mass is not in 6328's code; 62 kg is an estimate
   * of a 125 lb robot with battery and bumpers. The wheel grip is maple-sim's figure for standard
   * neoprene tread (its table: Colsons 0.90, neoprene tread 1.43, blue nitrile tread 1.54). The
   * steer inertia is maple-sim's figure for every COTS module; TunerConstants' 0.004 kg·m² is a
   * placeholder that is too small for maple-sim to integrate.
   */
  public static final ChassisPhysics CHASSIS_PHYSICS =
      new ChassisPhysics(62.0, 0.8128, 0.8128, 1.426, 0.03);

  /** Kraken X60s with FOC, matching {@link #USE_FOC}; the drive and steer motors in the sim. */
  public static final DCMotor DRIVE_MOTOR = DCMotor.getKrakenX60Foc(1);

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

  /**
   * The robot as PathPlanner models it: {@link #CHASSIS_PHYSICS}'s 62 kg estimate, the AdvantageKit
   * template's moment of inertia and wheel grip, Kraken X60 FOC drive motors, and path-following kP
   * 5 for translation and rotation.
   */
  public static final PathPlannerSettings PATH_PLANNER =
      new PathPlannerSettings(CHASSIS_PHYSICS.massKilograms(), 6.883, 1.2, DRIVE_MOTOR, 5.0, 5.0);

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

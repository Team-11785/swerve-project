package frc.robot;

import com.ctre.phoenix6.CANBus;
import frc.robot.generated.TunerConstants;
import org.team11785.starforge.hardware.phoenix.PhoenixSettings;

/** Robot-wide settings: CAN, Phoenix signal rates and the controller port. */
public final class RobotConstants {
  private static final double CAN_FD_ODOMETRY_HZ = 250.0;
  private static final double CAN_2_ODOMETRY_HZ = 100.0;

  /** The bus every drivetrain device lives on. Change the bus name in TunerConstants. */
  public static final CANBus CAN_BUS = TunerConstants.kCANBus;

  /**
   * Field Oriented Control on every Phoenix control request. Needs a Phoenix Pro license; turn it
   * on once the motors are licensed, and switch the motor models to their FOC versions.
   */
  public static final boolean USE_FOC = false;

  /** High-frequency odometry rate. CAN FD (CANivore) can carry 250 Hz; the roboRIO bus 100 Hz. */
  public static final double ODOMETRY_HZ =
      CAN_BUS.isNetworkFD() ? CAN_FD_ODOMETRY_HZ : CAN_2_ODOMETRY_HZ;

  /** Rate for signals the code reacts to: positions, velocities, applied volts. */
  public static final double CONTROL_SIGNAL_HZ = 100.0;

  /** Rate for signals only used to watch the robot's health, like motor currents. */
  public static final double HEALTH_SIGNAL_HZ = 50.0;

  public static final PhoenixSettings PHOENIX_SETTINGS =
      new PhoenixSettings(USE_FOC, CONTROL_SIGNAL_HZ, HEALTH_SIGNAL_HZ);

  /**
   * Full stick sent to the drive. Starforge squares the stick after a 0.1 deadband, so 0.5 is about
   * 20% of top speed, the limit for the first tests. Set to 1.0 for full speed.
   */
  public static final double DRIVER_STICK_SCALE = 0.5;

  /** Full stick in the sim is 4.69 m/s, the top speed of the original swerve template. */
  public static final double SIM_DRIVER_STICK_SCALE = 0.892;

  /** Change the scale live here. It is a logged input, so a replay uses the recorded value. */
  public static final String DRIVER_STICK_SCALE_KEY = "/Tuning/DriverStickScale";

  public static final int DRIVER_CONTROLLER_PORT = 0;

  private RobotConstants() {}
}

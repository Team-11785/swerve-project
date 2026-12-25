package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.controls.DriverBindings;
import frc.robot.di.AutoContainer;
import frc.robot.di.DriveContainer;
import frc.robot.di.RealHardware;
import frc.robot.di.ReplayHardware;
import frc.robot.di.RobotHardware;
import frc.robot.di.SimHardware;
import frc.robot.drive.DriveConstants;
import frc.robot.sim.SimConstants;
import frc.robot.sim.SimFields;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;
import org.team11785.starforge.hardware.phoenix.PhoenixContext;
import org.team11785.starforge.hardware.phoenix.PhoenixOdometryThread;
import org.team11785.starforge.hardware.phoenix.PhoenixSignals;
import org.team11785.starforge.runtime.RobotMode;
import org.team11785.starforge.swerve.Drive;
import org.team11785.starforge.swerve.pathplanner.PathPlannerSetup;

/**
 * The composition root: the one place the robot is assembled. It picks the hardware for the mode,
 * builds the Starforge drive from it, then the autos and the controller bindings.
 */
public class RobotContainer {
  private final PhoenixSignals phoenixSignals = new PhoenixSignals();
  private final Lock odometryLock = new ReentrantLock();
  private final RobotHardware hardware;
  private final AutoContainer autos;

  public RobotContainer(RobotMode mode) {
    hardware = createHardware(mode);
    DriveContainer driveContainer = new DriveContainer(hardware, odometryLock);
    Drive drive = driveContainer.getDrive();
    drive.setPose(SimConstants.START_POSE);
    hardware.start();
    driveContainer.reportDriveFeedforward(
        DriveConstants.DRIVE_MOTOR,
        DriveConstants.CHASSIS_PHYSICS.massKilograms(),
        DriveConstants.DRIVE_WHEEL_INERTIA_KG_METERS_SQUARED);
    PathPlannerSetup.configure(drive, driveContainer.getConfig(), DriveConstants.PATH_PLANNER);
    autos = new AutoContainer(drive);
    DriverBindings.bind(
        new CommandXboxController(RobotConstants.DRIVER_CONTROLLER_PORT),
        drive,
        new LoggedNetworkNumber(
            RobotConstants.DRIVER_STICK_SCALE_KEY, defaultDriverStickScale(mode)));
  }

  /** Refreshes every Phoenix signal in one CAN call. Robot runs this before the scheduler. */
  public void refreshSensors() {
    phoenixSignals.refreshAll();
  }

  /** Steps the physics sim. Robot runs this after the scheduler. */
  public void simulationPeriodic() {
    hardware.simulationPeriodic();
  }

  public Command getAutonomousCommand() {
    return autos.selected();
  }

  private static double defaultDriverStickScale(RobotMode mode) {
    return mode == RobotMode.SIM
        ? RobotConstants.SIM_DRIVER_STICK_SCALE
        : RobotConstants.DRIVER_STICK_SCALE;
  }

  private RobotHardware createHardware(RobotMode mode) {
    return switch (mode) {
      case REAL -> new RealHardware(createPhoenixContext(), DriveConstants.PIGEON_2_MOUNT_POSE);
      case SIM -> new SimHardware(
          SimFields.create(SimConstants.FIELD_HAS_WALLS), SimConstants.START_POSE);
      case REPLAY -> new ReplayHardware();
    };
  }

  private PhoenixContext createPhoenixContext() {
    PhoenixOdometryThread odometryThread =
        new PhoenixOdometryThread(
            RobotConstants.CAN_BUS.isNetworkFD(), RobotConstants.ODOMETRY_HZ, odometryLock);
    return new PhoenixContext(RobotConstants.PHOENIX_SETTINGS, phoenixSignals, odometryThread);
  }
}

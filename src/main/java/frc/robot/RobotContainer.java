// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.controls.DriveWithJoysticks;
import frc.robot.controls.SafetySwitch;
import frc.robot.di.DriveContainer;
import frc.robot.di.RealHardware;
import frc.robot.di.ReplayHardware;
import frc.robot.di.RobotHardware;
import frc.robot.di.SimHardware;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;
import org.team11785.starforge.hardware.phoenix.PhoenixContext;
import org.team11785.starforge.hardware.phoenix.PhoenixOdometryThread;
import org.team11785.starforge.hardware.phoenix.PhoenixSignals;
import org.team11785.starforge.swerve.Drive;
import org.team11785.starforge.swerve.characterization.DriveSysId;
import org.team11785.starforge.swerve.characterization.FeedforwardCharacterization;
import org.team11785.starforge.swerve.characterization.SteerSysId;
import org.team11785.starforge.swerve.characterization.WheelRadiusSpinCharacterization;
import org.team11785.starforge.swerve.command.ResetHeading;
import org.team11785.starforge.swerve.pathplanner.PathPlannerSetup;
import org.team11785.starforge.swerve.tuning.SteerStepTest;
import org.team11785.starforge.swerve.tuning.TenSpinTest;
import org.team11785.starforge.swerve.tuning.WheelRadiusTapeTest;

/**
 * The composition root: the one place the robot is assembled. It picks the hardware for the current
 * mode, builds the subsystems from it, and binds the controllers.
 */
public class RobotContainer {
  private static final int DRIVER_CONTROLLER_PORT = 0;

  /** The drive registers its signals here; one refresh per loop. */
  private final PhoenixSignals phoenixSignals = new PhoenixSignals();

  private final Lock odometryLock = new ReentrantLock();
  private final CommandXboxController controller =
      new CommandXboxController(DRIVER_CONTROLLER_PORT);
  private final SafetySwitch safety = new SafetySwitch(Constants.SAFETY_ON_AT_START);
  private final RobotHardware hardware;
  private final Drive drive;
  private final LoggedDashboardChooser<Command> autoChooser;

  public RobotContainer() {
    hardware = createHardware(Constants.currentMode);
    DriveContainer driveContainer = new DriveContainer(hardware, odometryLock, safety);
    drive = driveContainer.getDrive();
    drive.setPose(Constants.START_POSE);
    driveContainer.reportDriveFeedforward(
        Constants.DRIVE_MOTOR,
        Constants.CHASSIS_PHYSICS.massKilograms(),
        Constants.DRIVE_WHEEL_INERTIA_KG_METERS_SQUARED);
    PathPlannerSetup.configure(drive, driveContainer.getConfig(), Constants.PATH_PLANNER);
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());
    addCharacterizationOptions(new DriveSysId(drive));
    addSteerCharacterizationOptions(new SteerSysId(drive));
    addTuningTestOptions();
    configureButtonBindings();
  }

  /** Refreshes every Phoenix signal in one CAN call. Robot runs this before the scheduler. */
  public void refreshSensors() {
    phoenixSignals.refreshAll();
    safety.updateAlert();
  }

  /**
   * Steps the physics sim. Robot runs this after the scheduler, so it acts on this loop's outputs.
   */
  public void simulationPeriodic() {
    hardware.simulationPeriodic();
  }

  public Command getAutonomousCommand() {
    return autoChooser.get();
  }

  private RobotHardware createHardware(Constants.Mode mode) {
    return switch (mode) {
      case REAL -> new RealHardware(createPhoenixContext(), Constants.PIGEON_2_MOUNT_POSE);
      case SIM -> new SimHardware(
          Constants.START_POSE,
          Constants.CHASSIS_PHYSICS,
          Constants.STEER_KA_VOLTS_PER_ROT_PER_SEC_SQ,
          Constants.DRIVE_MOTOR,
          Constants.STEER_MOTOR,
          Constants.DRIVE_WHEEL_INERTIA_KG_METERS_SQUARED);
      case REPLAY -> new ReplayHardware();
    };
  }

  private PhoenixContext createPhoenixContext() {
    PhoenixOdometryThread odometryThread =
        new PhoenixOdometryThread(
            Constants.CAN_BUS.isNetworkFD(), Constants.ODOMETRY_HZ, odometryLock);
    return new PhoenixContext(Constants.PHOENIX_SETTINGS, phoenixSignals, odometryThread);
  }

  private void addCharacterizationOptions(DriveSysId sysId) {
    autoChooser.addOption(
        "Drive Wheel Radius Characterization", new WheelRadiusSpinCharacterization(drive));
    autoChooser.addOption(
        "Drive Simple FF Characterization", new FeedforwardCharacterization(drive));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)", sysId.quasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)", sysId.quasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)", sysId.dynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)", sysId.dynamic(SysIdRoutine.Direction.kReverse));
  }

  private void addSteerCharacterizationOptions(SteerSysId sysId) {
    autoChooser.addOption(
        "Steer SysId (Quasistatic Forward)", sysId.quasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Steer SysId (Quasistatic Reverse)", sysId.quasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Steer SysId (Dynamic Forward)", sysId.dynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Steer SysId (Dynamic Reverse)", sysId.dynamic(SysIdRoutine.Direction.kReverse));
  }

  private void addTuningTestOptions() {
    autoChooser.addOption("Tuning T1: Steer Step Test", new SteerStepTest(drive));
    autoChooser.addOption("Tuning T3: Wheel Radius Tape Test", new WheelRadiusTapeTest(drive));
    autoChooser.addOption("Tuning T4: Ten Spin Test", new TenSpinTest(drive));
  }

  /** The same buttons as swerve-drive-controler. */
  private void configureButtonBindings() {
    drive.setDefaultCommand(
        new DriveWithJoysticks(
            drive,
            controller,
            Constants.DRIVER_FEEL,
            new LoggedNetworkNumber(
                Constants.DRIVER_SPEED_LIMIT_KEY, Constants.DEFAULT_DRIVER_SPEED_LIMIT),
            new LoggedNetworkNumber(
                Constants.DRIVER_TURN_LIMIT_KEY,
                Constants.DEFAULT_DRIVER_TURN_DEGREES_PER_SECOND)));

    controller.start().onTrue(new ResetHeading(drive));
    controller.x().whileTrue(Commands.run(drive::stopWithX, drive));
    controller.b().whileTrue(Commands.run(() -> drive.pointModules(Rotation2d.kZero), drive));
    controller.y().onTrue(Commands.runOnce(safety::toggle, drive).ignoringDisable(true));
  }
}

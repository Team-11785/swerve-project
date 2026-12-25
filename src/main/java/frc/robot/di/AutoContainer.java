package frc.robot.di;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import org.team11785.starforge.swerve.Drive;
import org.team11785.starforge.swerve.characterization.DriveSysId;
import org.team11785.starforge.swerve.characterization.FeedforwardCharacterization;
import org.team11785.starforge.swerve.characterization.SteerSysId;
import org.team11785.starforge.swerve.characterization.WheelRadiusSpinCharacterization;
import org.team11785.starforge.swerve.tuning.SteerStepTest;
import org.team11785.starforge.swerve.tuning.TenSpinTest;
import org.team11785.starforge.swerve.tuning.WheelRadiusTapeTest;

/**
 * The auto chooser: PathPlanner's autos from {@code deploy/pathplanner/autos}, and the drive tuning
 * tests and SysId routines. PathPlanner must be configured before this is built.
 */
public class AutoContainer {
  private static final String CHOOSER_KEY = "Auto Choices";

  private final LoggedDashboardChooser<Command> chooser =
      new LoggedDashboardChooser<>(CHOOSER_KEY, AutoBuilder.buildAutoChooser());
  private final Drive drive;

  public AutoContainer(Drive drive) {
    this.drive = drive;
    addTuningTests();
    addDriveCharacterization(new DriveSysId(drive));
    addSteerCharacterization(new SteerSysId(drive));
  }

  public Command selected() {
    return chooser.get();
  }

  private void addTuningTests() {
    chooser.addOption("Tuning T1: Steer Step Test", new SteerStepTest(drive));
    chooser.addOption("Tuning T3: Wheel Radius Tape Test", new WheelRadiusTapeTest(drive));
    chooser.addOption("Tuning T4: Ten Spin Test", new TenSpinTest(drive));
  }

  private void addDriveCharacterization(DriveSysId sysId) {
    chooser.addOption(
        "Drive Wheel Radius Characterization", new WheelRadiusSpinCharacterization(drive));
    chooser.addOption("Drive Simple FF Characterization", new FeedforwardCharacterization(drive));
    chooser.addOption(
        "Drive SysId (Quasistatic Forward)", sysId.quasistatic(SysIdRoutine.Direction.kForward));
    chooser.addOption(
        "Drive SysId (Quasistatic Reverse)", sysId.quasistatic(SysIdRoutine.Direction.kReverse));
    chooser.addOption(
        "Drive SysId (Dynamic Forward)", sysId.dynamic(SysIdRoutine.Direction.kForward));
    chooser.addOption(
        "Drive SysId (Dynamic Reverse)", sysId.dynamic(SysIdRoutine.Direction.kReverse));
  }

  private void addSteerCharacterization(SteerSysId sysId) {
    chooser.addOption(
        "Steer SysId (Quasistatic Forward)", sysId.quasistatic(SysIdRoutine.Direction.kForward));
    chooser.addOption(
        "Steer SysId (Quasistatic Reverse)", sysId.quasistatic(SysIdRoutine.Direction.kReverse));
    chooser.addOption(
        "Steer SysId (Dynamic Forward)", sysId.dynamic(SysIdRoutine.Direction.kForward));
    chooser.addOption(
        "Steer SysId (Dynamic Reverse)", sysId.dynamic(SysIdRoutine.Direction.kReverse));
  }
}

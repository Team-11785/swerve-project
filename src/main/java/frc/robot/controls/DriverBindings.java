package frc.robot.controls;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.RobotConstants;
import org.team11785.starforge.input.DriveInput;
import org.team11785.starforge.input.XboxDriveInput;
import org.team11785.starforge.swerve.Drive;
import org.team11785.starforge.swerve.command.DriveAtAngle;
import org.team11785.starforge.swerve.command.JoystickDrive;
import org.team11785.starforge.swerve.command.ResetHeading;
import org.team11785.starforge.swerve.command.StopWithX;

/**
 * The driver's Xbox pad. Sticks drive field-relative (flipped on red); A holds the robot at 0°, X
 * locks the wheels in an X, B re-zeroes field forward.
 */
public final class DriverBindings {
  private DriverBindings() {}

  public static void bind(CommandXboxController controller, Drive drive) {
    DriveInput sticks =
        new ScaledDriveInput(new XboxDriveInput(controller), RobotConstants.DRIVER_STICK_SCALE);
    drive.setDefaultCommand(new JoystickDrive(drive, sticks));
    controller.a().whileTrue(new DriveAtAngle(drive, sticks, Rotation2d.kZero));
    controller.x().onTrue(new StopWithX(drive));
    controller.b().onTrue(new ResetHeading(drive));
  }
}

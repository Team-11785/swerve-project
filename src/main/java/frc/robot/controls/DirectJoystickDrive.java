package frc.robot.controls;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import org.team11785.starforge.field.AllianceFlip;
import org.team11785.starforge.input.DriveInput;
import org.team11785.starforge.input.ShapedDriveInput;
import org.team11785.starforge.swerve.Drive;

/**
 * Field-relative driving with no acceleration ramp, like the original template: the robot gets the
 * stick's speed at once. Starforge's {@code JoystickDrive} is the same with a ramp.
 */
public class DirectJoystickDrive extends Command {
  private static final double DEADBAND = 0.1;

  private final Drive drive;
  private final DriveInput input;

  public DirectJoystickDrive(Drive drive, DriveInput rawInput) {
    this.drive = drive;
    input = new ShapedDriveInput(rawInput, DEADBAND);
    addRequirements(drive);
  }

  @Override
  public void execute() {
    drive.runVelocity(ChassisSpeeds.fromFieldRelativeSpeeds(requestedSpeeds(), driverForward()));
  }

  private ChassisSpeeds requestedSpeeds() {
    return new ChassisSpeeds(
        input.forward() * drive.getMaxLinearSpeedMetersPerSec(),
        input.left() * drive.getMaxLinearSpeedMetersPerSec(),
        input.counterClockwise() * drive.getMaxAngularSpeedRadPerSec());
  }

  /** The robot heading measured from the driver's "forward", which flips on the red alliance. */
  private Rotation2d driverForward() {
    return AllianceFlip.isRedAlliance()
        ? drive.getRotation().plus(Rotation2d.k180deg)
        : drive.getRotation();
  }
}

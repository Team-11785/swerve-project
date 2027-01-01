// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.controls;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import java.util.function.DoubleSupplier;
import org.team11785.starforge.field.AllianceFlip;
import org.team11785.starforge.swerve.Drive;

/**
 * Drives like swerve-drive-controler. Left stick: moves the robot on the field, up is away from the
 * driver. Right stick: the robot turns to face where it points, and stops when it is released. Left
 * trigger: slow mode.
 */
public class DriveWithJoysticks extends Command {
  private static final double LOOP_SECONDS = 0.02;
  private static final double SLOW_MODE_TRIGGER = 0.5;

  /** After turning, wait this many loops before holding the direction, so it doesn't jump back. */
  private static final int LOOPS_BEFORE_HOLDING = 12;

  private final Drive drive;
  private final CommandXboxController controller;
  private final DriverFeel feel;
  private final DoubleSupplier speedLimit;
  private final DoubleSupplier turnLimitDegreesPerSec;
  private final PIDController headingController;

  /** The direction to face, seen by the driver: 0 is away from the driver, 90 degrees is left. */
  private Rotation2d targetHeading = Rotation2d.kZero;

  private Translation2d velocity = Translation2d.kZero;
  private double turnSpeed = 0.0;
  private int loopsSinceTurning = LOOPS_BEFORE_HOLDING;

  /**
   * @param speedLimit full stick as a fraction of the drive's top speed
   */
  public DriveWithJoysticks(
      Drive drive,
      CommandXboxController controller,
      DriverFeel feel,
      DoubleSupplier speedLimit,
      DoubleSupplier turnLimitDegreesPerSec) {
    this.drive = drive;
    this.controller = controller;
    this.feel = feel;
    this.speedLimit = speedLimit;
    this.turnLimitDegreesPerSec = turnLimitDegreesPerSec;
    headingController = new PIDController(feel.headingKp(), 0.0, 0.0);
    headingController.enableContinuousInput(-Math.PI, Math.PI);
    headingController.setTolerance(feel.headingToleranceRad());
    addRequirements(drive);
  }

  /** Starts from standing still and keeps the current direction, so the robot doesn't jump. */
  @Override
  public void initialize() {
    headingController.reset();
    targetHeading = driverHeading();
    velocity = Translation2d.kZero;
    turnSpeed = 0.0;
    loopsSinceTurning = LOOPS_BEFORE_HOLDING;
  }

  @Override
  public void execute() {
    boolean slowMode = controller.getLeftTriggerAxis() > SLOW_MODE_TRIGGER;
    double scale = slowMode ? feel.slowModeScale() : 1.0;
    updateVelocity(drive.getMaxLinearSpeedMetersPerSec() * speedLimit.getAsDouble() * scale);
    updateTurnSpeed(turnTowardStick(Math.toRadians(turnLimitDegreesPerSec.getAsDouble()) * scale));
    drive.runVelocity(
        ChassisSpeeds.fromFieldRelativeSpeeds(
            velocity.getX(), velocity.getY(), turnSpeed, driverHeading()));
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
  }

  /** Moves the speed toward what the left stick asks for, without accelerating too fast. */
  private void updateVelocity(double maxSpeed) {
    Translation2d stick = new Translation2d(-controller.getLeftY(), -controller.getLeftX());
    Translation2d change = shapeStick(stick).times(maxSpeed).minus(velocity);
    double maxChange = feel.accelerationMetersPerSecSq() * LOOP_SECONDS;
    if (change.getNorm() > maxChange) {
      change = change.times(maxChange / change.getNorm());
    }
    velocity = velocity.plus(change);
  }

  /** Deadband, then squaring, in the stick's own direction. */
  private Translation2d shapeStick(Translation2d stick) {
    double push = MathUtil.applyDeadband(Math.min(stick.getNorm(), 1.0), feel.deadband());
    return push == 0.0 ? Translation2d.kZero : stick.times(push * push / stick.getNorm());
  }

  /** Starts turning gently. Slowing down and stopping are immediate, so the robot is accurate. */
  private void updateTurnSpeed(double target) {
    boolean sameDirection = target * turnSpeed > 0.0;
    double currentSpeed = sameDirection ? Math.abs(turnSpeed) : 0.0;
    double maxChange = feel.turnAccelerationRadPerSecSq() * LOOP_SECONDS;
    turnSpeed = Math.copySign(Math.min(Math.abs(target), currentSpeed + maxChange), target);
  }

  /** Turns to face the direction the right stick points. Stops turning when it is released. */
  private double turnTowardStick(double maxTurnSpeed) {
    double stickForward = -controller.getRightY();
    double stickLeft = -controller.getRightX();
    if (Math.hypot(stickForward, stickLeft) > feel.headingStickThreshold()) {
      Rotation2d stickDirection = new Rotation2d(stickForward, stickLeft);
      double change = Math.abs(stickDirection.minus(targetHeading).getRadians());
      if (change > feel.headingStickWobbleRad()) {
        targetHeading = stickDirection;
      }
      loopsSinceTurning = 0;
      return holdHeading(maxTurnSpeed);
    }

    loopsSinceTurning++;
    if (loopsSinceTurning < LOOPS_BEFORE_HOLDING) {
      targetHeading = driverHeading();
      return 0.0;
    }
    return holdHeading(maxTurnSpeed);
  }

  private double holdHeading(double maxTurnSpeed) {
    double speed =
        headingController.calculate(driverHeading().getRadians(), targetHeading.getRadians());
    return headingController.atSetpoint()
        ? 0.0
        : MathUtil.clamp(speed, -maxTurnSpeed, maxTurnSpeed);
  }

  /** The robot's direction seen by the driver. The red driver looks the other way. */
  private Rotation2d driverHeading() {
    return AllianceFlip.isRedAlliance()
        ? drive.getRotation().plus(Rotation2d.k180deg)
        : drive.getRotation();
  }
}

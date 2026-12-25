package frc.robot.controls;

import org.team11785.starforge.input.DriveInput;

/**
 * A {@link DriveInput} with every axis multiplied by a fixed scale, to limit the driver's speed.
 */
public class ScaledDriveInput implements DriveInput {
  private final DriveInput source;
  private final double scale;

  public ScaledDriveInput(DriveInput source, double scale) {
    this.source = source;
    this.scale = scale;
  }

  @Override
  public double forward() {
    return source.forward() * scale;
  }

  @Override
  public double left() {
    return source.left() * scale;
  }

  @Override
  public double counterClockwise() {
    return source.counterClockwise() * scale;
  }
}

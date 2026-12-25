package frc.robot.controls;

import java.util.function.DoubleSupplier;
import org.team11785.starforge.input.DriveInput;

/** A {@link DriveInput} with every axis multiplied by a scale, to limit the driver's speed. */
public class ScaledDriveInput implements DriveInput {
  private final DriveInput source;
  private final DoubleSupplier scale;

  public ScaledDriveInput(DriveInput source, DoubleSupplier scale) {
    this.source = source;
    this.scale = scale;
  }

  @Override
  public double forward() {
    return source.forward() * scale.getAsDouble();
  }

  @Override
  public double left() {
    return source.left() * scale.getAsDouble();
  }

  @Override
  public double counterClockwise() {
    return source.counterClockwise() * scale.getAsDouble();
  }
}

package frc.robot.controls;

import java.util.function.DoubleSupplier;
import org.team11785.starforge.input.DriveInput;

/**
 * A {@link DriveInput} with driving and turning each multiplied by a scale, to limit the driver.
 */
public class ScaledDriveInput implements DriveInput {
  private final DriveInput source;
  private final DoubleSupplier scale;
  private final DoubleSupplier turnScale;

  public ScaledDriveInput(DriveInput source, DoubleSupplier scale, DoubleSupplier turnScale) {
    this.source = source;
    this.scale = scale;
    this.turnScale = turnScale;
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
    return source.counterClockwise() * turnScale.getAsDouble();
  }
}

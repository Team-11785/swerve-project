package frc.robot.di;

import static edu.wpi.first.units.Units.MetersPerSecond;

import frc.robot.generated.TunerConstants;
import java.util.List;
import org.team11785.starforge.swerve.tuner.TunerSwerve;

/**
 * The only place that reads the Tuner X generated file. Regenerating TunerConstants can't leak into
 * the rest of the code past here.
 */
final class TunerModules {
  private TunerModules() {}

  /** The modules in {@code ModuleCorner} order: front left, front right, back left, back right. */
  static TunerSwerve swerve() {
    return new TunerSwerve(
        TunerConstants.kCANBus,
        TunerConstants.DrivetrainConstants,
        TunerConstants.kSpeedAt12Volts.in(MetersPerSecond),
        List.of(
            TunerConstants.FrontLeft,
            TunerConstants.FrontRight,
            TunerConstants.BackLeft,
            TunerConstants.BackRight));
  }
}

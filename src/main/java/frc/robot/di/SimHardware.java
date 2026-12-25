package frc.robot.di;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.seasonspecific.reefscape2025.Arena2025Reefscape;
import org.team11785.starforge.swerve.ModuleCorner;
import org.team11785.starforge.swerve.io.GyroIO;
import org.team11785.starforge.swerve.io.GyroIONone;
import org.team11785.starforge.swerve.io.ModuleIO;
import org.team11785.starforge.swerve.sim.ChassisPhysics;
import org.team11785.starforge.swerve.sim.GyroIOSim;
import org.team11785.starforge.swerve.sim.MapleDrivetrainFactory;
import org.team11785.starforge.swerve.sim.MapleDrivetrainSpec;
import org.team11785.starforge.swerve.sim.ModuleIOSim;
import org.team11785.starforge.swerve.sim.SimDriveGains;
import org.team11785.starforge.swerve.sim.SimulatedField;
import org.team11785.starforge.swerve.sim.SwerveModuleSimSpec;
import org.team11785.starforge.swerve.steer.SteerControlSpec;
import org.team11785.starforge.swerve.tuner.TunerSwerve;

/**
 * maple-sim physics: the robot is a body on the 2025 Reefscape field with wheel grip, slip and wall
 * collisions, and a simulated Pigeon 2.
 */
public class SimHardware implements RobotHardware {
  private static final double SIM_DRIVE_KP = 0.05;
  private static final double SIM_DRIVE_KD = 0.0;

  private final SwerveModuleSimSpec moduleSpec;
  private final SteerControlSpec steerControl;
  private final SimDriveGains driveGains;
  private final SwerveDriveSimulation drivetrain;
  private final SimulatedField field;

  /**
   * @param startPose where the simulated robot is placed on the field
   * @param steerKaVoltsPerRotPerSecSq measured steer kA that sets the sim steer inertia; zero or
   *     less keeps {@link ChassisPhysics#steerInertiaKgMetersSquared()}
   */
  public SimHardware(
      Pose2d startPose,
      ChassisPhysics chassis,
      double steerKaVoltsPerRotPerSecSq,
      DCMotor driveMotor,
      DCMotor steerMotor,
      double wheelInertiaKgMetersSquared) {
    TunerSwerve swerve = TunerModules.swerve();
    moduleSpec = swerve.moduleSimSpec(driveMotor, steerMotor);
    steerControl = swerve.steerControlSpec();
    driveGains =
        swerve.simDriveGains(
            driveMotor,
            chassis.massKilograms(),
            wheelInertiaKgMetersSquared,
            SIM_DRIVE_KP,
            SIM_DRIVE_KD);
    MapleDrivetrainSpec spec =
        new MapleDrivetrainSpec(
            swerve.driveConfig(),
            moduleSpec,
            steerControl,
            chassis,
            steerKaVoltsPerRotPerSecSq,
            COTS.ofPigeon2());
    drivetrain = MapleDrivetrainFactory.create(spec, startPose);
    field = new SimulatedField(new Arena2025Reefscape(), drivetrain);
  }

  @Override
  public ModuleIO createModuleIO(ModuleCorner corner) {
    return new ModuleIOSim(
        drivetrain.getModules()[corner.ordinal()], moduleSpec, driveGains, steerControl);
  }

  @Override
  public GyroIO createPigeon2IO() {
    return new GyroIOSim(drivetrain.getGyroSimulation());
  }

  @Override
  public GyroIO createT265IO() {
    return new GyroIONone();
  }

  /** The robot stands on the blue side, so the sim opens on blue. */
  @Override
  public void start() {
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.notifyNewData();
  }

  @Override
  public void simulationPeriodic() {
    field.step();
  }
}

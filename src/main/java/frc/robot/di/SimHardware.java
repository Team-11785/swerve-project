package frc.robot.di;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.drive.DriveConstants;
import frc.robot.sim.SimConstants;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.team11785.starforge.swerve.ModuleCorner;
import org.team11785.starforge.swerve.io.GyroIO;
import org.team11785.starforge.swerve.io.GyroIONone;
import org.team11785.starforge.swerve.io.ModuleIO;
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
 * maple-sim physics: the robot is a body on the arena passed in, with wheel grip, slip and wall
 * collisions, and a simulated Pigeon 2.
 */
public class SimHardware implements RobotHardware {
  private final SwerveModuleSimSpec moduleSpec;
  private final SteerControlSpec steerControl;
  private final SimDriveGains driveGains;
  private final SwerveDriveSimulation drivetrain;
  private final SimulatedField field;

  public SimHardware(SimulatedArena arena, Pose2d startPose) {
    TunerSwerve swerve = TunerModules.swerve();
    moduleSpec = swerve.moduleSimSpec(DriveConstants.DRIVE_MOTOR, DriveConstants.STEER_MOTOR);
    steerControl = swerve.steerControlSpec();
    driveGains = createDriveGains(swerve);
    drivetrain = MapleDrivetrainFactory.create(createDrivetrainSpec(swerve), startPose);
    field = new SimulatedField(arena, drivetrain);
  }

  private static SimDriveGains createDriveGains(TunerSwerve swerve) {
    return swerve.simDriveGains(
        DriveConstants.DRIVE_MOTOR,
        DriveConstants.CHASSIS_PHYSICS.massKilograms(),
        DriveConstants.DRIVE_WHEEL_INERTIA_KG_METERS_SQUARED,
        DriveConstants.SIM_DRIVE_KP,
        DriveConstants.SIM_DRIVE_KD);
  }

  private MapleDrivetrainSpec createDrivetrainSpec(TunerSwerve swerve) {
    return new MapleDrivetrainSpec(
        swerve.driveConfig(),
        moduleSpec,
        steerControl,
        DriveConstants.CHASSIS_PHYSICS,
        DriveConstants.STEER_KA_VOLTS_PER_ROT_PER_SEC_SQ,
        COTS.ofPigeon2());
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

  @Override
  public void start() {
    DriverStationSim.setAllianceStationId(SimConstants.START_ALLIANCE_STATION);
    DriverStationSim.notifyNewData();
  }

  @Override
  public void simulationPeriodic() {
    field.step();
  }
}

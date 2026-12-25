package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.team11785.starforge.diagnostics.StarforgeAutoLogOutputs;
import org.team11785.starforge.runtime.RobotMode;

/**
 * The robot's life cycle: logging, the loop order and the mode changes. Everything is assembled in
 * {@link RobotContainer}.
 */
public class Robot extends LoggedRobot {
  private static final String REPLAY_LOG_SUFFIX = "_sim";
  private static final int ALL_CHANGES_COMMITTED = 0;
  private static final int UNCOMMITTED_CHANGES = 1;

  private final RobotMode mode = RobotMode.current();
  private final RobotContainer robotContainer;
  private Command autonomousCommand;

  /**
   * {@link StarforgeAutoLogOutputs#allow()} must run before {@code Logger.start()} and before the
   * container is built, or the library's {@code @AutoLogOutput} keys (odometry) silently vanish.
   */
  public Robot() {
    StarforgeAutoLogOutputs.allow();
    recordBuildMetadata();
    addLogReceivers();
    Logger.start();
    robotContainer = new RobotContainer(mode);
  }

  private static void recordBuildMetadata() {
    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    Logger.recordMetadata("GitDirty", describeDirty(BuildConstants.DIRTY));
  }

  private static String describeDirty(int dirty) {
    return switch (dirty) {
      case ALL_CHANGES_COMMITTED -> "All changes committed";
      case UNCOMMITTED_CHANGES -> "Uncommitted changes";
      default -> "Unknown";
    };
  }

  /** Real and sim log to a file ("/U/logs" on the USB stick, "logs/" on a laptop) and to NT. */
  private void addLogReceivers() {
    if (mode == RobotMode.REPLAY) {
      addReplaySource();
      return;
    }
    Logger.addDataReceiver(new WPILOGWriter());
    Logger.addDataReceiver(new NT4Publisher());
  }

  /** Replay runs as fast as possible and writes a "_sim" copy next to the source log. */
  private void addReplaySource() {
    setUseTiming(false);
    String logPath = LogFileUtil.findReplayLog();
    Logger.setReplaySource(new WPILOGReader(logPath));
    Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, REPLAY_LOG_SUFFIX)));
  }

  /** Signals are refreshed once, before the scheduler, so every command sees this loop's values. */
  @Override
  public void robotPeriodic() {
    robotContainer.refreshSensors();
    CommandScheduler.getInstance().run();
  }

  /** Empty on purpose: overriding it silences WPILib's "Override me!" message. */
  @Override
  public void disabledPeriodic() {}

  @Override
  public void autonomousInit() {
    autonomousCommand = robotContainer.getAutonomousCommand();
    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    }
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopInit() {
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}

  /** Physics runs after the scheduler, so it acts on this loop's outputs. */
  @Override
  public void simulationPeriodic() {
    robotContainer.simulationPeriodic();
  }
}

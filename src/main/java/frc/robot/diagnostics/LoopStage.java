package frc.robot.diagnostics;

import org.team11785.starforge.diagnostics.TimedStage;

/** A timed part of the robot loop, with the log key its duration is written to. */
public enum LoopStage implements TimedStage {
  PHOENIX_REFRESH("LoopTime/PhoenixRefreshMs"),
  COMMANDS("LoopTime/CommandsMs"),
  TOTAL("LoopTime/TotalMs");

  private final String logKey;

  LoopStage(String logKey) {
    this.logKey = logKey;
  }

  @Override
  public String logKey() {
    return logKey;
  }
}

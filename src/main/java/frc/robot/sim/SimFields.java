package frc.robot.sim;

import java.util.List;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.Arena2026Rebuilt;
import org.team11785.starforge.simulation.arena.FieldPerimeter;
import org.team11785.starforge.simulation.arena.NewSeasonArena;

/** The fields the simulated robot can drive on. */
public final class SimFields {
  /** The field's bumps are made to be driven over, so the flat physics sim leaves them open. */
  private static final boolean RAMPS_ARE_WALLS = false;

  private SimFields() {}

  public static SimulatedArena create(boolean hasWalls) {
    return hasWalls ? new Arena2026Rebuilt(RAMPS_ARE_WALLS) : withoutWalls();
  }

  private static SimulatedArena withoutWalls() {
    return new NewSeasonArena(new FieldPerimeter(List.of()));
  }
}

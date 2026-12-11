package frc.robot.misc;

import java.util.Optional;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;

public class Hub {
  /**
   * Determines if the hub is active based on the current match time, alliance, and game data. This
   * is used to run certain code only when the hub is active, such as the shooter, which is only
   * effective when the hub is active.
   *
   * <p>How this specific section of code works, which is pulled from the WPILib documentation for
   * the 2026 game is as follows:
   *
   * <p>1. Check if we are in autonomous, if so, hub is set to active.
   *
   * <p>2. Check if we are in teleop, if not, hub is set to not active.
   *
   * <p>3. Check if we get game data from the FMS, if not, its active as we likely just entered
   * teleop and the FMS has not sent data yet.
   *
   * <p>4. Check the first character of the game data, if its R, then red won auto, if its B, then
   * blue won auto, if its anything else, assume hub is active as we have invalid data.
   *
   * @return true if the hub is active for your alliance, false otherwise
   */
  public boolean isHubActive() {
    Optional<Alliance> alliance = MatchState.getAlliance();
    // If we have no alliance, we cannot be enabled, therefore no hub.
    if (alliance.isEmpty()) {
      return false;
    }
    // Hub is always enabled in autonomous.
    if (RobotState.isAutonomousEnabled()) {
      return true;
    }
    // At this point, if we're not teleop enabled, there is no hub.
    if (!RobotState.isTeleopEnabled()) {
      return false;
    }

    // We're teleop enabled, compute.
    double matchTime = MatchState.getMatchTime();
    Optional<String> gameData = MatchState.getGameData();
    // If we have no game data, we cannot compute, assume hub is active, as its likely early in
    // teleop.
    if (gameData.isEmpty()) {
      return true;
    }

    boolean redInactiveFirst = false;
    switch (gameData.get().charAt(0)) {
      case 'R' -> redInactiveFirst = true;
      case 'B' -> redInactiveFirst = false;
      default -> {
        // If we have invalid game data, assume hub is active.
        return true;
      }
    }

    // Shift was is active for blue if red won auto, or red if blue won auto.
    boolean shift1Active =
        switch (alliance.get()) {
          case RED -> !redInactiveFirst;
          case BLUE -> redInactiveFirst;
        };

    if (matchTime > 130) {
      // Transition shift, hub is active.
      return true;
    } else if (matchTime > 105) {
      // Shift 1
      return shift1Active;
    } else if (matchTime > 80) {
      // Shift 2
      return !shift1Active;
    } else if (matchTime > 55) {
      // Shift 3
      return shift1Active;
    } else if (matchTime > 30) {
      // Shift 4
      return !shift1Active;
    } else {
      // End game, hub always active.
      return true;
    }
  }
}

// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.controls;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/** The "Safety" switch on the dashboard. While it is on, no swerve motor may move. */
public class SafetySwitch {
  private static final String DASHBOARD_KEY = "/SmartDashboard/Safety";

  private final LoggedNetworkBoolean dashboardSwitch;
  private final Alert onAlert =
      new Alert(
          "Safety is ON, so the robot can't drive. Check the CAN IDs, then press Y to turn it off.",
          AlertType.kWarning);

  public SafetySwitch(boolean onAtStart) {
    dashboardSwitch = new LoggedNetworkBoolean(DASHBOARD_KEY, onAtStart);
    dashboardSwitch.set(onAtStart);
  }

  public boolean isOn() {
    return dashboardSwitch.get();
  }

  /** Moves the dashboard's switch too. */
  public void toggle() {
    dashboardSwitch.set(!isOn());
  }

  /** Call once per loop. */
  public void updateAlert() {
    onAlert.set(isOn());
  }
}

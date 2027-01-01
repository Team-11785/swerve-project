// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.di;

import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.controls.SafetySwitch;
import org.team11785.starforge.swerve.io.ModuleIO;
import org.team11785.starforge.swerve.io.ModuleIOInputs;

/**
 * A module whose motors stay off while the safety switch is on or its encoder is disconnected:
 * without its angle, the wheel could spin around without stopping. Every command goes through it,
 * autonomous and tuning tests too.
 */
public class SafeModuleIO implements ModuleIO {
  private static final double OFF = 0.0;

  private final ModuleIO module;
  private final SafetySwitch safety;
  private boolean encoderConnected = false;

  public SafeModuleIO(ModuleIO module, SafetySwitch safety) {
    this.module = module;
    this.safety = safety;
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    module.updateInputs(inputs);
    encoderConnected = inputs.turnEncoderConnected;
    if (!canMove()) {
      turnOff();
    }
  }

  @Override
  public void setDriveOpenLoop(double output) {
    module.setDriveOpenLoop(canMove() ? output : OFF);
  }

  @Override
  public void setTurnOpenLoop(double output) {
    module.setTurnOpenLoop(canMove() ? output : OFF);
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    if (canMove()) {
      module.setDriveVelocity(velocityRadPerSec);
    } else {
      turnOff();
    }
  }

  @Override
  public void setTurnPosition(Rotation2d rotation) {
    if (canMove()) {
      module.setTurnPosition(rotation);
    } else {
      turnOff();
    }
  }

  private boolean canMove() {
    return encoderConnected && !safety.isOn();
  }

  private void turnOff() {
    module.setDriveOpenLoop(OFF);
    module.setTurnOpenLoop(OFF);
  }
}

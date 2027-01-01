// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.controls;

/**
 * How the robot answers the driver's sticks.
 *
 * @param deadband stick movement below this is ignored
 * @param slowModeScale fraction of the normal speed while the left trigger is held
 * @param headingStickThreshold how far the right stick is pushed before the robot follows it
 * @param headingStickWobbleRad right stick direction changes below this are ignored
 */
public record DriverFeel(
    double deadband,
    double slowModeScale,
    double accelerationMetersPerSecSq,
    double turnAccelerationRadPerSecSq,
    double headingKp,
    double headingToleranceRad,
    double headingStickThreshold,
    double headingStickWobbleRad) {}

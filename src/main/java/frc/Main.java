// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc;

import org.wpilib.framework.RobotBase;

/**
 * Entry point. Do not add static variables or any initialization here; change only the robot class
 * passed to {@code startRobot}.
 */
public final class Main {
    private Main() {}

    /** Starts the robot. Do not perform any initialization here. */
    public static void main(final String... args) {
        RobotBase.startRobot(frc.robot.Robot::new);
    }
}

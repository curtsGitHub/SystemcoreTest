// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

import first.robot.mechanisms.ExampleMechanism;

@Teleop
public class ExampleTeleop implements OpMode {
  public ExampleTeleop(Robot robot) {
    // robot.exampleController.rightStick().whileTrue(robot.exampleMechanism.exampleCommand());
    robot.exampleController.y().onTrue(robot.exampleMechanism.runMotorVoltage(0.5))
    .onFalse(robot.exampleMechanism.runMotorVoltage(0));
  }
}

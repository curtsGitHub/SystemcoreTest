// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Command;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

import first.robot.mechanisms.ExampleMechanism;
import first.robot.mechanisms.Intake.IntakeSubsystem.DeployState;

@Teleop
public class ExampleTeleop implements OpMode {
  public ExampleTeleop(Robot robot) {
    // robot.exampleController.rightStick().whileTrue(robot.exampleMechanism.exampleCommand());
    robot.exampleController.y().onTrue(robot.exampleMechanism.runMotorVoltage(0.5))
    .onFalse(robot.exampleMechanism.runMotorVoltage(0));
    robot.exampleController.x().onTrue(robot.exampleMechanism.runMotorPosition(0));
    robot.exampleController.b().onTrue(robot.exampleMechanism.runMotorPosition(5));
    robot.exampleController.rightTrigger().onTrue(robot.intakeSubsystem.setDeployCommand(DeployState.DEPLOY));
    robot.exampleController.leftTrigger().onTrue(robot.intakeSubsystem.setDeployCommand(DeployState.STORE));
  }
}

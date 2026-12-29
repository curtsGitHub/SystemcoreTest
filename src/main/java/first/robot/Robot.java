// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.framework.OpModeRobot;
import first.robot.constants.DriverConstants;
import first.robot.constants.RobotConstants;
import first.robot.mechanisms.ExampleMechanism;
import first.robot.mechanisms.Intake.IntakeSubsystem;
import first.robot.mechanisms.Intake.IntakeSubsystem.DeployState;

public class Robot extends LoggedOpModeRobot {
  final ExampleMechanism exampleMechanism = new ExampleMechanism();
  final IntakeSubsystem intakeSubsystem = new IntakeSubsystem();

  final CommandXboxController exampleController =
      new CommandXboxController(DriverConstants.DRIVER_CONTROLLER_PORT);

  public Robot() {
    Logger.recordMetadata("ProjectName", RobotConstants.LOG_ROOT);
    Logger.addDataReceiver(new NT4Publisher());
    Logger.start();
  }

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
    Scheduler.getDefault().schedule(intakeSubsystem.intakeStateMachine);
    Scheduler.getDefault().schedule(intakeSubsystem.deployStateMachine);
  }

  @Override 
  public void disabledEnd() {
  }
}

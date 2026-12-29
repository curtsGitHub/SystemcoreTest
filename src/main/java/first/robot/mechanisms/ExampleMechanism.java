// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.hardware.bus.CANPort;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import first.robot.constants.RobotConstants;

/** An example class demonstrating basic use of mechanisms and commands. */
public class ExampleMechanism implements Mechanism {
  public final Trigger exampleCondition = new Trigger(() -> false);
  private TalonFX motor = new TalonFX(29, RobotConstants.S2_CANBUS);
  private CANrange range = new CANrange(34, RobotConstants.S2_CANBUS);

  private TalonFXConfiguration motorConfig = new TalonFXConfiguration();
  private MotionMagicVoltage positionRequest = new MotionMagicVoltage(0);
  private VoltageOut voltageRequest = new VoltageOut(0);

  @AutoLogOutput(key = "ExampleMechanism/VoltageSetpoint")
  private double voltageSetpoint = 0;

  @AutoLogOutput (key = "ExampleMechanism/PositionSetpoint")
  private double positionSetpoint = 0;

  public ExampleMechanism() {
        configureMotors();
  }

  private void configureMotors() {
      motorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
      motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
      motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
      motorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
      motorConfig.CurrentLimits.StatorCurrentLimit = 60;
      motorConfig.CurrentLimits.SupplyCurrentLimit = 60;
      motorConfig.Slot0.kP = 5;
      motorConfig.Slot0.kI = 0;
      motorConfig.Slot0.kD = 0;
      motorConfig.Slot0.kV = 0;
      motorConfig.Slot0.kS = 0;
      motorConfig.Slot0.kG = 0;
      motorConfig.MotionMagic.MotionMagicAcceleration = 1;
      motorConfig.MotionMagic.MotionMagicCruiseVelocity = 1;

      motor.getConfigurator().apply(motorConfig);
      motor.setPosition(0);


  }

  @AutoLogOutput (key = "ExampleMechanism/Position")
  public double getPosition() {
    return motor.getPosition().getValueAsDouble();
  }

  public Command runMotorVoltage(double setpoint) {
    return runRepeatedly(() -> {
          voltageSetpoint = setpoint;
          motor.setControl(voltageRequest.withOutput(voltageSetpoint));
        })
        .named("runMotor");
  }
  
  public Command runMotorPosition(double setpoint) {
    return runRepeatedly(() -> {
          positionSetpoint = setpoint;
          motor.setControl(positionRequest.withPosition(positionSetpoint));
        })
        .named("runMotor");
  }

  /**
   * An example command that requires this mechanism. Only one command that requires this mechanism
   * may run at a time - if a command is already running, this command will interrupt it.
   *
   * <p>This example runs indefinitely and prints a message every time it executes.
   *
   * @return An example command.
   */
  public Command exampleCommand() {
    return run(coroutine -> {
          int runCount = 0;
          while (true) {
            runCount++;
            System.out.println("Example command run #" + runCount);
            coroutine.yield();
          }
        })
        .named("Example Command");
  }
}

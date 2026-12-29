// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms.Intake;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.epilogue.Logged;
import org.wpilib.system.Timer;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import first.robot.constants.RobotConstants;
import first.robot.mechanisms.Intake.IntakeSubsystem.IntakeState;
import first.robot.util.PIDVals;

/** An example class demonstrating basic use of mechanisms and commands. */
public class IntakeSubsystem implements Mechanism {
    public final TalonFX deployMotor = new TalonFX(IntakeConstants.DeviceIDs.kRackMotorID, RobotConstants.S0_CANBUS);
    public final TalonFX intakeLeftMotor = new TalonFX(IntakeConstants.DeviceIDs.kIntakeLeftMotorID, RobotConstants.S2_CANBUS);
    public final TalonFX intakeRightMotor = new TalonFX(IntakeConstants.DeviceIDs.kIntakeRightMotorID, RobotConstants.S2_CANBUS);

    @AutoLogOutput 
    private DeployState deployState = DeployState.ZEROING;
    @AutoLogOutput 
    private String currentDeployState = "Zeroing";

    @AutoLogOutput 
    private IntakeState intakeState = IntakeState.IDLE;

    private double speedIntakeIntake = 10; // Volts // TODO: Intake speed
    private double speedIntakeIdle = 0.5; // Volts
    private double speedIntakeOff = 0; // Volts

    private TalonFXConfiguration deployMotorConfig = new TalonFXConfiguration();
    private TalonFXConfiguration intakeMotorConfig = new TalonFXConfiguration();

    // TODO: Motion Magic tuning
    private TunableDouble logDeployAccel = Tunables.addDouble("/Intake/Deploy/Accel", 400);
    private TunableDouble logDeployVeloc = Tunables.addDouble("/Intake/Deploy/Veloc",200);

    private double mmAccel = logDeployAccel.get();
    private double mmVeloc = logDeployVeloc.get();

    private PIDVals deployPID = new PIDVals("/Tuning/Intake/Deploy/",0,0.1,0,60,0,0,0);

    private TunableDouble logDeploySetpoint = Tunables.addDouble("Intake/Deploy/Setpoint", 18);

    private double angleDeployStore = 5; // Motor revolutions // TODO: Store angle
    private double angleDeployIntake = logDeploySetpoint.get(); //17.798; // Motor revolutions // TODO: Intake angle

    private MotionMagicVoltage deployRequest = new MotionMagicVoltage(0).withSlot(0).withEnableFOC(RobotConstants.ENABLE_FOC);
    private VoltageOut intakeRequest = new VoltageOut(0).withEnableFOC(RobotConstants.ENABLE_FOC);

    private TunableBoolean logIntakeDebug = Tunables.addBoolean("Debugging Toggles/Intake", false);

    @AutoLogOutput 
    private double deploySetpoint = 0;

    @AutoLogOutput 
    private double deployPosition = 0;
    @AutoLogOutput 
    private double deployVelocity = 0;
    @AutoLogOutput 
    private double deployVoltage = 0;
    @AutoLogOutput 
    private double intakeSetpoint = 0;
    private double tuningDeploySetpoint = 0;
    private double setpointCounter = 0;
    @AutoLogOutput 
    private boolean isZeroingDone = false;
    @AutoLogOutput 
    private double zeroingVolts = 4;
    private double zeroingCount = 0;

    private double deployAgitationTolerance = 0.3;

    private Timer waitTimer = new Timer();
    private int agitationStage = 0;
    private double agitationStage0InSetpoint = 18;
    private double agitationStage1InSetpoint = 2;
    private double agitationStage1OutSetpoint = 6;
    private double agitationStage2InSetpoint = 2;

    // private double agitationStage2OutSetpoint = 10;
    public final StateMachine intakeStateMachine = new StateMachine("IntakeStateMachine");
    public final StateMachine deployStateMachine = new StateMachine("DeployStateMachine");


  public enum DeployState {
      ZEROING,
      DEPLOY,
      STORE,
      AGITATE_SLOW,
      AGITATE_FAST,
      TUNING
  }

  public enum IntakeState {
      INTAKE,
      IDLE,
      EJECT,
      OFF
  }


  public IntakeSubsystem() {
        configureDeployMotors();
        configureIntakeMotors();
        State deployOutState = deployStateMachine.addState(deployOutCommand());
        deployOutState.onEnter(() -> {
            currentDeployState = "Out";
        });
        State deployStoreState = deployStateMachine.addState(deployStoreCommand());
        deployStoreState.onEnter(() -> {
            currentDeployState = "Store";
        });
        State deployZeroingState = deployStateMachine.addState(zeroingDeploy());
        deployZeroingState.onEnter(() -> {
            currentDeployState = "Zeroing";
        });
        State deployAgitateFastState = deployStateMachine.addState(deployAgitateFastCommand());
        deployAgitateFastState.onEnter(() -> {
            currentDeployState = "AgitateFast";
        });
        State deployAgitateSlowState = deployStateMachine.addState(deployAgitateSlowCommand());
        deployAgitateSlowState.onEnter(() -> {
            currentDeployState = "AgitateSlow";
        });

        deployStateMachine.setInitialState(deployZeroingState);

        deployZeroingState.switchTo(deployOutState).when(() -> isZeroingDone == true);
        deployStateMachine.switchFromAny(deployAgitateSlowState, deployAgitateFastState, deployStoreState).to(deployOutState).when(() -> deployState == DeployState.DEPLOY);
        deployStateMachine.switchFromAny(deployAgitateSlowState, deployAgitateFastState, deployOutState).to(deployStoreState).when(() -> deployState == DeployState.STORE);
        deployStateMachine.switchFromAny(deployAgitateSlowState, deployOutState, deployStoreState).to(deployAgitateFastState).when(() -> deployState == DeployState.AGITATE_FAST);
        deployStateMachine.switchFromAny(deployAgitateFastState, deployOutState, deployStoreState).to(deployAgitateSlowState).when(() -> deployState == DeployState.AGITATE_SLOW);
        deployStateMachine.switchFromAny(deployAgitateFastState, deployAgitateSlowState, deployOutState, deployStoreState).to(deployZeroingState).when(() -> deployState == DeployState.ZEROING);
        deployAgitateFastState.onEnter(() -> {
            deployMotorConfig.MotionMagic.MotionMagicAcceleration = 400;
            deployMotorConfig.MotionMagic.MotionMagicCruiseVelocity = 200;
            deployMotor.getConfigurator().apply(deployMotorConfig);
        });
        deployAgitateFastState.onExit(() -> {
            deployMotorConfig.MotionMagic.MotionMagicAcceleration = 400;
            deployMotorConfig.MotionMagic.MotionMagicCruiseVelocity = 200;
            deployMotor.getConfigurator().apply(deployMotorConfig);
            agitationStage = 0;
        });
        deployAgitateSlowState.onEnter(() -> {
            waitTimer.restart();
            deployMotorConfig.MotionMagic.MotionMagicAcceleration = 100;
            deployMotorConfig.MotionMagic.MotionMagicCruiseVelocity = 12;
            deployMotor.getConfigurator().apply(deployMotorConfig);
        });
        deployAgitateSlowState.onExit(() -> {
            deployMotorConfig.MotionMagic.MotionMagicAcceleration = 400;
            deployMotorConfig.MotionMagic.MotionMagicCruiseVelocity = 200;
            deployMotor.getConfigurator().apply(deployMotorConfig);
            agitationStage = 0;
        });
        State intakeIdleState = intakeStateMachine.addState(intakeIdleCommand());
        State intakeOffState = intakeStateMachine.addState(intakeOffCommand());
        State intakeRunState = intakeStateMachine.addState(intakeRunCommand());
        State intakeEjectState = intakeStateMachine.addState(intakeEjectCommand());

        intakeStateMachine.setInitialState(intakeOffState);

        intakeOffState.switchTo(intakeIdleState).when(() -> isZeroingDone == true);
        intakeStateMachine.switchFromAny(intakeIdleState, intakeRunState).to(intakeEjectState).when(() -> intakeState == IntakeState.EJECT);
        intakeStateMachine.switchFromAny(intakeIdleState, intakeEjectState).to(intakeRunState).when(() -> intakeState == IntakeState.INTAKE);
        intakeStateMachine.switchFromAny(intakeEjectState, intakeRunState).to(intakeIdleState).when(() -> intakeState == IntakeState.IDLE);

        setpointCounter = 0;
        Scheduler.getDefault().addPeriodic(this::updateConstants);
        Scheduler.getDefault().addPeriodic(this::publishLogs);
  }

  public Command deployOutCommand() {
    return runRepeatedly(() -> {
          deploySetpoint = angleDeployIntake;
          sendSetpoint();
        })
        .named("DeployOutCommand");
  }

  public Command deployStoreCommand() {
    return runRepeatedly(() -> {
          deploySetpoint = angleDeployStore;
          sendSetpoint();
        })
        .named("DeployStoreCommand");
  }

//   public Command deployZeroingState() {
//     return run(coroutine -> {
//           coroutine.await(zeroingDeploy());
//         })
//         .named("DeployZeroingCommand");
//   }

  public Command zeroingDeploy() {
    return runRepeatedly(() -> {
        if(!isZeroingDone) {
            if(Math.abs(deployMotor.getVelocity().getValueAsDouble()) < 0.1 && Math.abs(zeroingVolts) > 1 && Math.abs(deployMotor.getMotorVoltage().getValueAsDouble()) > 0){
                zeroDeployMotor();
            }
            else {
                System.out.println("SETTING VOLTAGE");
                zeroingVolts = 4;
                deployMotor.setVoltage(-zeroingVolts);
            }
        }
    }).named("zeroingDeploy");
    // return run(coroutine -> {
    //     isZeroingDone = false;
    //     zeroingCount = 0;
    //     zeroingVolts = 0;
    //     while(!isZeroingDone) {
    //     // if(DriverStation.isAutonomousEnabled()) {
    //     //   zeroDeployMotor();
    //     // }
    //     // else 
    //         if(Math.abs(deployMotor.getVelocity().getValueAsDouble()) < 0.1 && Math.abs(zeroingVolts) > 1 && Math.abs(deployMotor.getMotorVoltage().getValueAsDouble()) > 0){
    //             zeroDeployMotor();
    //         }
    //         else {
    //             System.out.println("set voltage");
    //             zeroingVolts = 4;
    //             deployMotor.setVoltage(-zeroingVolts);
    //         }
    //         coroutine.yield();
    //     }
    // })
    //     .named("zeroingDeploy");
  }

  public Command deployAgitateFastCommand() {
    return runRepeatedly(() -> {
            if(agitationStage == 0) {
                deploySetpoint = agitationStage0InSetpoint;
            }
            else if(agitationStage == 1) {
                deploySetpoint = agitationStage1InSetpoint;
            }
            else if(agitationStage == 2) {
                deploySetpoint = agitationStage1OutSetpoint;
            }
            else if(agitationStage == 3) {
                deploySetpoint = agitationStage2InSetpoint;
            }

            double deployMotorPosition = deployMotor.getPosition().getValueAsDouble();
            if (Math.abs(deployMotorPosition - deploySetpoint) <= deployAgitationTolerance) {
                if(agitationStage == 3) {
                    agitationStage = 1;
                }
                agitationStage++;
            }
            deployMotor.setControl(deployRequest.withPosition(deploySetpoint));
        })
        .named("deployAgitateFastCommand");
  }

  public Command deployAgitateSlowCommand() {
    return runRepeatedly(() -> {
            deploySetpoint = 4;
            deployMotor.setControl(deployRequest.withPosition(deploySetpoint));
        })
        .named("deployAgitateSlowCommand");
  }

  public void zeroDeployMotor() {
    deployMotor.setPosition(0);
    deployMotor.setVoltage(0);
    zeroingVolts = 0;
    zeroingCount = 0;
    deployState = DeployState.DEPLOY;
    isZeroingDone = true;
  }

  public Command intakeIdleCommand() {
    return runRepeatedly(() -> {
          intakeSetpoint = speedIntakeIdle;
          intakeLeftMotor.setControl(intakeRequest.withOutput(intakeSetpoint));
        })
        .named("IntakeIdleCommand");
  }

  public Command intakeRunCommand() {
    return runRepeatedly(() -> {
          intakeSetpoint = speedIntakeIntake;
          intakeLeftMotor.setControl(intakeRequest.withOutput(intakeSetpoint));
        })
        .named("IntakeRunCommand");
  }

  public Command intakeEjectCommand() {
    return runRepeatedly(() -> {
          intakeSetpoint = -6;
          intakeLeftMotor.setControl(intakeRequest.withOutput(intakeSetpoint));
        })
        .named("IntakeEjectCommand");
  }

  public Command intakeOffCommand() {
    return runRepeatedly(() -> {
          intakeSetpoint = 0;
          intakeLeftMotor.setControl(intakeRequest.withOutput(intakeSetpoint));
        })
        .named("IntakeOffCommand");
  }

  private void configureDeployMotors() {
      deployMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
      deployMotorConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive; // Positive = Intake out, Negative = Intake in

      deployMotorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
      deployMotorConfig.CurrentLimits.StatorCurrentLimit = 40;
      deployMotorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
      deployMotorConfig.CurrentLimits.SupplyCurrentLimit = 40;
      deployMotorConfig.CurrentLimits.SupplyCurrentLowerTime = 1;
      deployMotorConfig.CurrentLimits.SupplyCurrentLowerLimit = 20;

      deployMotorConfig.MotionMagic.MotionMagicAcceleration = mmAccel;
      deployMotorConfig.MotionMagic.MotionMagicCruiseVelocity = mmVeloc;

      deployPID.setMotorPID0(deployMotorConfig);

      deployMotorConfig.Slot0.GravityType = GravityTypeValue.Elevator_Static;

      deployMotor.getConfigurator().apply(deployMotorConfig);
  }

  private void configureIntakeMotors() {
      intakeMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
      intakeMotorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive; // Positive = Intake, Negative = Outtake

      intakeMotorConfig.CurrentLimits.StatorCurrentLimitEnable = false;
      intakeMotorConfig.CurrentLimits.StatorCurrentLimit = 40;
      intakeMotorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
      intakeMotorConfig.CurrentLimits.SupplyCurrentLimit = 40;
      intakeMotorConfig.CurrentLimits.SupplyCurrentLowerTime = 1;
      intakeMotorConfig.CurrentLimits.SupplyCurrentLowerLimit = 40;

      intakeLeftMotor.getConfigurator().apply(intakeMotorConfig);
      intakeRightMotor.getConfigurator().apply(intakeMotorConfig);

      intakeRightMotor.setControl(new Follower(IntakeConstants.DeviceIDs.kIntakeLeftMotorID, MotorAlignmentValue.Opposed));
  }
  
  private void sendSetpoint() {
      double error = Math.abs(deploySetpoint - deployMotor.getPosition().getValueAsDouble());
      if(error > .2) {
          setpointCounter = 0;
      }
      if(error < IntakeConstants.DEPLOY_TOL) {
          setpointCounter += 1;
      }
      if(setpointCounter > 10 && deploySetpoint < 10){
          deployMotor.setVoltage(0);
      }
      else {
        System.out.println("running");
          deployMotor.setControl(deployRequest.withPosition(deploySetpoint));

      }

  }

  public void publishLogs() {
    deployPosition = deployMotor.getPosition().getValueAsDouble();
    deployVoltage = deployMotor.getMotorVoltage().getValueAsDouble();
    deployVelocity = deployMotor.getVelocity().getValueAsDouble();
    
  }

  public void updateConstants() {
      angleDeployIntake = logDeploySetpoint.get();
      if (deployPID.updateMotorPID(deployMotorConfig)) configureDeployMotors();
      if(mmAccel != logDeployAccel.get() || mmVeloc != logDeployVeloc.get()) {
        mmAccel = logDeployAccel.get();
        mmVeloc = logDeployVeloc.get();
        configureDeployMotors();
      }
  }

  public DeployState getDeployState() {
      return deployState;
  }


  public void setDeploySetpoint(double setpoint) {
      tuningDeploySetpoint = setpoint;
  }

  public void setDeployState(DeployState state) {
      if(deployState != state){
          setpointCounter = 0;
      }
      deployState = state;
  }

  public Command setDeployCommand(DeployState state) {
    return Command.noRequirements(coroutine -> {
        setDeployState(state);
    }).named("setDetployCommand");
  }

  public void setIntakeVolts(double volts) {
      speedIntakeIntake = volts;
  }

  public void setIntakeState(IntakeState state) {
      intakeState = state;
  }
  
}

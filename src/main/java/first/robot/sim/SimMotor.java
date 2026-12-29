package first.robot.sim;

import com.ctre.phoenix6.configs.TalonFXConfiguration;

import first.robot.util.base.Motor;
import first.robot.util.base.MotorConfig;
import first.robot.util.base.MotorSignals;

import org.wpilib.math.controller.PIDController;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.Timer;

/**
 * Motor Simulation adapts sim from 2910 to 2027 wpilib
 */
public class SimMotor extends Motor {

    protected DCMotorSim simMotor;
    private double lastUpdateTime = 0.0;
    private final double forwardSoftwareLimit;
    private final double reverseSoftwreLimit;
    private double targetRads = 0.0;
    private final PIDController pidController;

    protected SimMotor(MotorConfig motorConfig) {
        super(motorConfig);
        ratio = motorConfig.getConfig().Feedback.RotorToSensorRatio * motorConfig.getConfig().Feedback.SensorToMechanismRatio;
        forwardSoftwareLimit = motorConfig.getConfig().SoftwareLimitSwitch.ForwardSoftLimitThreshold;
        reverseSoftwreLimit = motorConfig.getConfig().SoftwareLimitSwitch.ReverseSoftLimitThreshold;
        pidController = new PIDController(motorConfig.getConfig().Slot0.kP, motorConfig.getConfig().Slot0.kI, motorConfig.getConfig().Slot0.kD);
        SimController.getInstance().addMotor(this);
    }

    private double restrictMechanismPosition(double mechanismPosition) {
        return Math.max(Math.min(mechanismPosition, forwardSoftwareLimit), reverseSoftwreLimit);
    }

    public double getSimMechanismPosition() {
        return (simMotor.getAngularPosition() / (2 * Math.PI)) * ratio;
    }

    @Override
    public void setMechanismPositionSetpoint(double mechanismPosition) {
        targetRads = restrictMechanismPosition(mechanismPosition) * ratio * 2 * Math.PI;
    }

    @Override
    public void setOpenLoopDutyCycle(double dutyCycle) {
        double defaultMatchBatteryVoltage = 12.0;
        setVoltageOutput(defaultMatchBatteryVoltage * dutyCycle);
    }

    @Override
    public void setVoltageOutput(double voltage) {
        TalonFXConfiguration motorConfiguration = config.getConfig();
        if (motorConfiguration.SoftwareLimitSwitch.ForwardSoftLimitEnable && voltage > 0 && getSimMechanismPosition() >= forwardSoftwareLimit) {
            setMechanismPositionSetpoint(forwardSoftwareLimit);
            voltage = 0.0;
        } else if (motorConfiguration.SoftwareLimitSwitch.ReverseSoftLimitEnable && voltage < 0 && getSimMechanismPosition() <= reverseSoftwreLimit) {
            setMechanismPositionSetpoint(reverseSoftwreLimit);
            voltage = 0.0;
        }
        simMotor.setInputVoltage(addFriction(voltage,config.getFrictionVoltage()));
    }

    public double addFriction(double voltage, double frictionVoltage) {
        if(Math.abs(voltage) < frictionVoltage) {
            return 0.0;
        } else {
            return (Math.abs(voltage) - frictionVoltage) * Math.signum(voltage);
        }
    }

    public void updateSim(double delta) {
        setVoltageOutput(Math.max(Math.min(pidController.calculate(simMotor.getAngularPosition(),targetRads), 12), -12));
        simMotor.update(delta);
    }

    public void updateInputs(MotorSignals signals) {
        double timestamp = Timer.getTimestamp();
        simMotor.update(timestamp - lastUpdateTime);
        lastUpdateTime = timestamp;
        signals.motorRawPositionRotations = simMotor.getAngularPosition() / (2 * Math.PI);
        signals.motorVelocityRPS = simMotor.getAngularVelocity() / (2 * Math.PI);
        signals.motorVoltage = simMotor.getInputVoltage();
        signals.motorSupplyCurrentAmps = simMotor.getMotorCurrent();
        signals.mechanismPositionInUnits = signals.motorRawPositionRotations / ratio;
        signals.mechanismVelocityInUnits = signals.motorVelocityRPS / ratio;
    }

}

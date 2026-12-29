package first.robot.util.base;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.StatusSignalCollection;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import org.wpilib.units.measure.*;

public class Motor implements MotorBase{

    protected final TalonFX talon;
    protected final MotorConfig config;

    private final DutyCycleOut dutyCycleControl = new DutyCycleOut(0.0).withEnableFOC(true);
    private final VelocityVoltage velocityVoltageControl = new VelocityVoltage(0.0).withEnableFOC(true);
    private final VoltageOut voltageControl = new VoltageOut(0.0).withEnableFOC(true);
    private final PositionVoltage positionVoltageControl = new PositionVoltage(0.0).withEnableFOC(true);
    private final MotionMagicVoltage motionMagicPositionControl = new MotionMagicVoltage(0.0).withEnableFOC(true);
    private final DynamicMotionMagicVoltage dynamicMotionMagicVoltage =
            new DynamicMotionMagicVoltage(0.0, 0.0, 0.0).withEnableFOC(true);
    private final Follower followerControl = new Follower(0, MotorAlignmentValue.Aligned);
    private final TorqueCurrentFOC torqueCurrentFOC = new TorqueCurrentFOC(0.0);

    private final StatusSignalCollection signals = new StatusSignalCollection();
    private final StatusSignal<Angle> rawRotorPositionSignal;
    private final StatusSignal<AngularVelocity> rotorVelocitySignal;
    private final StatusSignal<Current> currentStatorSignal;
    private final StatusSignal<Current> currentSupplySignal;
    private final StatusSignal<Voltage> voltageSignal;
    private final StatusSignal<Temperature> temperatureSignal;
    private final StatusSignal<Angle> rawMechanismPositionSignal;
    private final StatusSignal<AngularVelocity> mechanismVelocitySignal;
    private final StatusSignal<AngularAcceleration> mechanismAccelerationSignal;
    // These are needed for followers along with motor voltage
    private final StatusSignal<Double> dutyCycleVoltageSignal;
    private final StatusSignal<Current> torqueCurrentSignal;

    protected double ratio;

    public Motor(MotorConfig config) {
        this.config = config;
        talon = new TalonFX(
                config.getId(), config.getBus());

        talon.getConfigurator().apply(config.getConfig());
        rawRotorPositionSignal = talon.getRotorPosition();
        rotorVelocitySignal = talon.getRotorVelocity();
        voltageSignal = talon.getMotorVoltage();
        currentStatorSignal = talon.getStatorCurrent();
        currentSupplySignal = talon.getSupplyCurrent();
        temperatureSignal = talon.getDeviceTemp();
        rawMechanismPositionSignal = talon.getPosition();
        mechanismVelocitySignal = talon.getVelocity();
        mechanismAccelerationSignal = talon.getAcceleration();
        dutyCycleVoltageSignal = talon.getDutyCycle();
        torqueCurrentSignal = talon.getTorqueCurrent();
        //TODO: Add more based on constants.NetworkToggles (see 2910 CallbackManager)
        SignalRefresher.getInstance().addSignal(rotorVelocitySignal, rawMechanismPositionSignal, mechanismVelocitySignal);

        // Set a default update frequency for all signals

        // Add all signals to the collection for easy refreshing in refreshData()
        signals.addSignals(
                rawRotorPositionSignal,
                rotorVelocitySignal,
                voltageSignal,
                currentStatorSignal,
                currentSupplySignal,
                temperatureSignal,
                rawMechanismPositionSignal,
                mechanismVelocitySignal,
                mechanismAccelerationSignal,
                dutyCycleVoltageSignal,
                torqueCurrentSignal);
        signals.setUpdateFrequencyForAll(100.0); // 100 hz

        // Optimizes the device's bus utilization by reducing the update frequencies
        // of its status signals. This API defaults to an optimized update frequency
        // of 4 Hz to preserve log data.
        // All status signals that have not been explicitly given an update frequency
        // using BaseStatusSignal.setUpdateFrequency will be slowed down.
        talon.optimizeBusUtilization();

        this.ratio = config.getConfig().Feedback.RotorToSensorRatio
                * config.getConfig().Feedback.SensorToMechanismRatio;
    }

    //Based on 2910

    @Override
    public void updateInputs(MotorSignals inputs) {
        inputs.motorVelocityRPS = rotorVelocitySignal.getValueAsDouble();
        inputs.mechanismPositionInUnits = rawMechanismPositionSignal.getValueAsDouble();
        inputs.mechanismVelocityInUnits = mechanismVelocitySignal.getValueAsDouble();
        inputs.motorAccelerationMPS2 = inputs.mechanismAccelerationInUnits * ratio;
        inputs.connected = signals.isAllGood();
    }

    @Override
    public MotorConfig getConfig() {
        return this.config;
    }

    @Override
    public TalonFX getTalon() {
        return this.talon;
    }

    @Override
    public double getMotorRotationsToMechanismUnitsRatio() {
        return ratio;
    }

    @Override
    public void setOpenLoopDutyCycle(double dutyCycle) {
        talon.setControl(dutyCycleControl.withOutput(dutyCycle));
    }

    @Override
    public void setMechanismPositionSetpoint(double mechanismPosition) {
        setMechanismPositionSetpoint(mechanismPosition, 0);
    }

    @Override
    public void setMechanismPositionSetpoint(double mechanismPosition, int slot) {
        talon.setControl(positionVoltageControl.withPosition(mechanismPosition).withSlot(slot));
    }

    @Override
    public void setMotionMagicConfig(MotionMagicConfigs config) {
        this.config.getConfig().MotionMagic = config;
        talon.getConfigurator().apply(config);
    }

    @Override
    public void setMotionMagicSetpoint(double mechanismPosition, int slot) {
        talon.setControl(
                motionMagicPositionControl.withPosition(mechanismPosition).withSlot(slot));
    }

    @Override
    public void setMotionMagicSetpoint(
            double mechanismPosition,
            double velocity,
            double acceleration,
            double jerk,
            int slot,
            double feedForwards) {
        talon.setControl(dynamicMotionMagicVoltage
                .withPosition(mechanismPosition)
                .withAcceleration(acceleration)
                .withJerk(jerk)
                .withVelocity(velocity)
                .withSlot(slot)
                .withFeedForward(feedForwards));
    }

    @Override
    public void setNeutralMode(NeutralModeValue mode) {
        TalonFXConfiguration motorConfiguration = config.getConfig();

        if (motorConfiguration.MotorOutput.NeutralMode.value != mode.value) {
            motorConfiguration.MotorOutput.NeutralMode = mode;
            talon.configNeutralMode(motorConfiguration.MotorOutput.NeutralMode);
        }
    }

    @Override
    public void setEnableSoftLimits(boolean fwd, boolean rev) {
        TalonFXConfiguration motorConfiguration = config.getConfig();

        if (motorConfiguration.SoftwareLimitSwitch.ForwardSoftLimitEnable != fwd
                || motorConfiguration.SoftwareLimitSwitch.ReverseSoftLimitEnable != rev) {
            motorConfiguration.SoftwareLimitSwitch.ForwardSoftLimitEnable = fwd;
            motorConfiguration.SoftwareLimitSwitch.ReverseSoftLimitEnable = rev;
            talon.getConfigurator().apply(motorConfiguration.SoftwareLimitSwitch);
        }
    }

    @Override
    public void setEnableHardLimits(boolean fwd, boolean rev) {
        TalonFXConfiguration motorConfiguration = config.getConfig();

        if (motorConfiguration.HardwareLimitSwitch.ForwardLimitEnable != fwd
                || motorConfiguration.HardwareLimitSwitch.ReverseLimitEnable != rev) {
            motorConfiguration.HardwareLimitSwitch.ForwardLimitEnable = fwd;
            motorConfiguration.HardwareLimitSwitch.ReverseLimitEnable = rev;
            talon.getConfigurator().apply(motorConfiguration.HardwareLimitSwitch);
        }
    }

    @Override
    public void setEnableAutosetPositionValue(boolean fwd, boolean rev) {
        TalonFXConfiguration motorConfiguration = config.getConfig();

        if (motorConfiguration.HardwareLimitSwitch.ForwardLimitAutosetPositionEnable != fwd
                || motorConfiguration.HardwareLimitSwitch.ReverseLimitAutosetPositionEnable != rev) {
            motorConfiguration.HardwareLimitSwitch.ForwardLimitAutosetPositionEnable = fwd;
            motorConfiguration.HardwareLimitSwitch.ReverseLimitAutosetPositionEnable = rev;
            motorConfiguration.HardwareLimitSwitch.ForwardLimitEnable = fwd;
            motorConfiguration.HardwareLimitSwitch.ReverseLimitEnable = rev;
            talon.getConfigurator().apply(motorConfiguration.HardwareLimitSwitch);
        }
    }

    @Override
    public void setMechanismVelocityPerSecondSetpoint(double velocityPerSecond) {
        talon.setControl(velocityVoltageControl.withVelocity(velocityPerSecond).withSlot(0));
    }

    @Override
    public void setMechanismVelocityPerSecondSetpoint(double velocityPerSecond, int slot) {
        talon.setControl(velocityVoltageControl.withVelocity(velocityPerSecond).withSlot(slot));
    }

    @Override
    public void setEncoderPositionAsZero() {
        setEncoderPositionInMechanismUnits(0.0);
    }

    @Override
    public void setEncoderPositionInMechanismUnits(double mechanismPosition) {
        talon.setPosition(mechanismPosition);
    }

    @Override
    public void setVoltageOutput(double voltage) {
        talon.setControl(voltageControl.withOutput(voltage));
    }

    @Override
    public void follow(CANBus bus, int id, MotorAlignmentValue motorAlignment) {
        talon.setControl(
                followerControl.withLeaderID(id).withMotorAlignment(motorAlignment));
    }

    @Override
    public void setTorqueCurrentFOC(double current) {
        talon.setControl(torqueCurrentFOC.withOutput(current));
    }

    @Override
    public void setVoltageConfig(VoltageConfigs inputConfig) {
        talon.getConfigurator().apply(inputConfig, 0.01);
    }

}

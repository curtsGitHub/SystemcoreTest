package first.robot.util.base;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

//2910 MotorIO interface
public interface MotorBase {
    void updateInputs(MotorSignals inputs);

    MotorConfig getConfig();

    TalonFX getTalon();

    double getMotorRotationsToMechanismUnitsRatio();

    default void setNeutralMode(NeutralModeValue mode) {}

    default void setEnableSoftLimits(boolean forward, boolean reverse) {}

    default void setEnableHardLimits(boolean forward, boolean reverse) {}

    default void setEnableAutosetPositionValue(boolean forward, boolean reverse) {}

    default void setTorqueCurrentFOC(double current) {}

    default void setOpenLoopDutyCycle(double dutyCycle) {}

    default void setVoltageOutput(double voltage) {}

    default void follow(CANBus bus, int id, MotorAlignmentValue motorAlignment) {}

    default void setVoltageConfig(VoltageConfigs config) {}

    // Servo

    default void setMechanismPositionSetpoint(double mechanismPosition) {}

    default void setMechanismPositionSetpoint(double mechanismPosition, int slot) {}

    default void setEncoderPositionAsZero() {}

    default void setEncoderPositionInMechanismUnits(double mechanismPosition) {}

    // Roller
    default void setMechanismVelocityPerSecondSetpoint(double mechanismVelocity) {}

    default void setMechanismVelocityPerSecondSetpoint(double mechanismVelocity, int slot) {}

    // MotionMagic(servo) and other
    default void setMotionMagicSetpoint(double mechanismPosition, int slot) {}

    default void setMotionMagicSetpoint(double mechanismPosition, double velocity, double acceleration, double jerk) {
        setMotionMagicSetpoint(mechanismPosition, velocity, acceleration, jerk, 0);
    }

    default void setMotionMagicSetpoint(
            double mechanismPosition, double velocity, double acceleration, double jerk, int slot) {
        setMotionMagicSetpoint(mechanismPosition, velocity, acceleration, jerk, slot, 0.0);
    }

    default void setMotionMagicSetpoint(
            double mechanismPosition,
            double velocity,
            double acceleration,
            double jerk,
            int slot,
            double feedforward) {}

    default void setMotionMagicConfig(MotionMagicConfigs config) {}
}

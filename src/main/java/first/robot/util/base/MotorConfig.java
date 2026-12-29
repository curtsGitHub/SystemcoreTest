package first.robot.util.base;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;

public class MotorConfig {

    private final String name;
    private final CANBus bus;
    private final int id;

    private TalonFXConfiguration config;

    public MotorConfig(String name, CANBus bus, int id, TalonFXConfiguration config) {
        this.name = name;
        this.bus = bus;
        this.id = id;
        this.config = config;
    }

    //Sim configs (from team 2910 & 254)
    private double momentOfIntertia = 0.016;

    private double frictionVoltage = 0.25;

    private double positionStandardDeviation = 0.0;

    private double velocityStandardDeviation = 0.0;

    public String getName() {
        return name;
    }

    public CANBus getBus() {
        return bus;
    }

    public int getId() {
        return id;
    }

    public TalonFXConfiguration getConfig() {
        return config;
    }

    public double getMomentOfIntertia() {
        return momentOfIntertia;
    }

    public double getFrictionVoltage() {
        return frictionVoltage;
    }

    public double getPositionStandardDeviation() {
        return positionStandardDeviation;
    }

    public double getVelocityStandardDeviation() {
        return velocityStandardDeviation;
    }

}

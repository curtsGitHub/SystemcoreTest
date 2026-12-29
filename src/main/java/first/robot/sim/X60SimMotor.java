package first.robot.sim;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

import first.robot.util.base.MotorConfig;

public class X60SimMotor extends SimMotor {

    protected X60SimMotor(MotorConfig motorConfig) {
        super(motorConfig);
        this.simMotor = new DCMotorSim(
                Models.angularPositionFromPhysicalConstants(
                        DCMotor.getKrakenX60Foc(1), motorConfig.getMomentOfIntertia(),
                        ratio
                ),
                DCMotor.getKrakenX60Foc(1),
                motorConfig.getPositionStandardDeviation(),
                motorConfig.getVelocityStandardDeviation());
    }

}

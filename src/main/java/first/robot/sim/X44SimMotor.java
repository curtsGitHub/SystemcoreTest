package first.robot.sim;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

import first.robot.util.base.MotorConfig;

public class X44SimMotor extends SimMotor{

    //TODO: check in moment of intertia is correct for x44, (0.75lb vs 1.2lb rotor)
    protected X44SimMotor(MotorConfig motorConfig) {
        super(motorConfig);
        this.simMotor = new DCMotorSim(
                Models.angularPositionFromPhysicalConstants(
                        DCMotor.getKrakenX44Foc(1), motorConfig.getMomentOfIntertia(),
                        ratio
                ),
                DCMotor.getKrakenX44Foc(1),
                motorConfig.getPositionStandardDeviation(),
                motorConfig.getVelocityStandardDeviation());
    }

}

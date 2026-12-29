package first.robot.sim;

import org.wpilib.system.Timer;

import java.util.ArrayList;
import java.util.List;

public class SimController {

    private static SimController instance;

    private final List<SimMotor> motors;

    private double lastUpdateTime = 0.0;

    private SimController() {
        motors = new ArrayList<>();
    }

    public void addMotor(SimMotor motor) {
        motors.add(motor);
    }

    public void update() {
        double delta = Timer.getTimestamp() - lastUpdateTime;
        motors.forEach(motor -> motor.updateSim(delta));
        lastUpdateTime = Timer.getTimestamp();
    }

    public static SimController getInstance() {
        if(instance == null) {
            instance = new SimController();
        }
        return instance;
    }

}

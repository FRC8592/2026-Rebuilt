package frc.robot.helpers;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;

public interface MotorController {
    enum NeutralMode {
        BRAKE,
        COAST
    }

    void setVoltage(Voltage voltage);

    void setVelocity(AngularVelocity velocity);

    void setPosition(Angle position);

    void stop();

    void setNeutralMode(NeutralMode mode);

    boolean isConnected();
}

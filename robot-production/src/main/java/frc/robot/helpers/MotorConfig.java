package frc.robot.helpers;

import edu.wpi.first.units.measure.Current;

public record MotorConfig(
        int canId,
        boolean inverted,
        double gearRatio,
        Current supplyCurrentLimit,
        Current statorCurrentLimit) {}

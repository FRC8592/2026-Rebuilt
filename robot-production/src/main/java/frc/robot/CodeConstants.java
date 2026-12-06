package frc.robot;

import static edu.wpi.first.units.Units.*;

import frc.robot.subsystems.swerve.TunerConstants;

/**
 * Values computed from other values. The .conf files have no arithmetic, so anything derived
 * from config values (or from other code, like TunerConstants) lives here. Everything else,
 * including units, poses and colors, is generated into {@link Constants} from src/main/deploy/*.conf.
 */
public final class CodeConstants {
  public final class SWERVE {
    public static final double MAX_SPEED = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  }
}

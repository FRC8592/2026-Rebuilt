package frc.robot;

import edu.wpi.first.units.measure.LinearVelocity;
import frc.robot.subsystems.swerve.TunerConstants;

/**
 * Values computed from other values. The .conf files have no arithmetic, so anything derived
 * from config values (or from other code, like TunerConstants) lives here. Everything else,
 * including units, poses and colors, is generated into {@link Constants} from src/main/deploy/*.conf.
 */
public final class CodeConstants {
  public final class SWERVE {
    // The modules' real top speed. The driver's limit is Constants.SWERVE.JOYSTICK_MAX_SPEED.
    public static final LinearVelocity MAX_SPEED = TunerConstants.kSpeedAt12Volts;
  }
}

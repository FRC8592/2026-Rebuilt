package frc.robot.subsystems;

import com.ctre.phoenix6.signals.MotorAlignmentValue;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.CONVERSIONS;
import frc.robot.Constants.SCORING;
import frc.robot.Constants.SHOOTER;
import frc.robot.helpers.TalonFXControl;

import java.lang.Math;

import org.littletonrobotics.junction.Logger;

public class Shooter extends SubsystemBase {
    public enum ShooterState {
        STOPPED,
        SPINNING_UP,
        AT_SPEED
    }

    // Distance-based RPM calibration from Scoring's Shoot on the Move calculation.
    private static final double LAUNCH_RPM_FACTOR = 0.925;
    private static final double LAUNCH_RPM_FACTOR_PER_METER = 0.73;

    // Direction of Motors is relative to back of the shooter
    private TalonFXControl leftMotor;
    private TalonFXControl rightMotor;

    private double P_SET;
    private double I_SET;
    private double D_SET;
    private double V_SET;

    private double targetShooterRPM;
    private double shooterSpeedOffset = 0;
    private ShooterState state = ShooterState.STOPPED;


    /**
     * Constructor for the Shooter subsystem
     * Instantiate the motor with Initial PID values from the CONSTANTS Class
     * Display PID Values on SmartDashboard
     * Set the current limit of the shooter motor
     */
    public Shooter() {
        /**
         * Flywheel and Backwheel Motor initialization and their respective configurations
         */
        leftMotor = new TalonFXControl(SHOOTER.LEFT_MOTOR_CAN_ID, true, "leftShooterMotor");
        rightMotor = new TalonFXControl(SHOOTER.RIGHT_MOTOR_CAN_ID, true, "rightShooterMotor");

        /**
         * Shooter PID Tuning Configuration and Constants
         */
        
        leftMotor.createSlot0();
        leftMotor.createSlot1();
        leftMotor.createSlot2();

        leftMotor.setPID(SHOOTER.SHOOTER_P, SHOOTER.SHOOTER_I, SHOOTER.SHOOTER_D, SHOOTER.SHOOTER_S, SHOOTER.SHOOTER_V_SHORT, SHOOTER.SHOOTER_A, 0);
        leftMotor.setPID(SHOOTER.SHOOTER_P, SHOOTER.SHOOTER_I, SHOOTER.SHOOTER_D, SHOOTER.SHOOTER_S, SHOOTER.SHOOTER_V_MEDIUM, SHOOTER.SHOOTER_A, 1);
        leftMotor.setPID(SHOOTER.SHOOTER_P, SHOOTER.SHOOTER_I, SHOOTER.SHOOTER_D, SHOOTER.SHOOTER_S, SHOOTER.SHOOTER_V_LONG, SHOOTER.SHOOTER_A, 2);

        leftMotor.setCurrentLimit(SHOOTER.SHOOTER_CURRENT_LIMIT);
        leftMotor.applyConfig();
        rightMotor.setCurrentLimit(SHOOTER.SHOOTER_CURRENT_LIMIT);
        rightMotor.applyConfig();

        //Set the Shooter Right Motor to follow the Left Shooter Motor in the inverse direction
        rightMotor.setFollower(leftMotor, true);

        SmartDashboard.putNumber("sP", SHOOTER.SHOOTER_P);
        SmartDashboard.putNumber("sI", SHOOTER.SHOOTER_I);
        SmartDashboard.putNumber("sD", SHOOTER.SHOOTER_D);
        SmartDashboard.putNumber("sV", SHOOTER.SHOOTER_V_MEDIUM);
        SmartDashboard.putNumber("Shooter Voltage", 0);
        SmartDashboard.putNumber("shooterSpeedOffset", shooterSpeedOffset);

    }

    /**
     * Returns the ball launch speed in m/s for a stationary shot between positions in meters.
     * Returns zero if there is no finite forward shot at the configured launch angle.
     */
    public static double calculateLaunchSpeed(Translation3d releasePosition, Translation3d targetPosition) {
        Translation3d displacement = targetPosition.minus(releasePosition);
        double rangeMeters = Math.hypot(displacement.getX(), displacement.getY());
        double angleRadians = Math.toRadians(SCORING.TURRET_ANGLE);
        double cosAngle = Math.cos(angleRadians);
        double clearanceMeters = rangeMeters * Math.tan(angleRadians) - displacement.getZ();
        if (rangeMeters <= 0.0 || cosAngle <= 0.0 || clearanceMeters <= 0.0) {
            return 0.0;
        }

        // Substitute t = range / (speed * cos(angle)) into the vertical motion equation.
        double gravityMetersPerSecondSquared = SCORING.GRAVITY / CONVERSIONS.METERS_TO_FEET;
        double speed = rangeMeters / cosAngle
                * Math.sqrt(gravityMetersPerSecondSquared / (2.0 * clearanceMeters));
        return Double.isFinite(speed) ? speed : 0.0;
    }

    /**
     * Estimates the motor RPM needed to produce the calculated ball launch speed.
     * Both positions are in meters. Zero RPM indicates an unreachable target.
     */
    public static double calculateLaunchRpm(Translation3d releasePosition, Translation3d targetPosition) {
        double ballSpeedMetersPerSecond = calculateLaunchSpeed(releasePosition, targetPosition);
        if (ballSpeedMetersPerSecond == 0.0) {
            return 0.0;
        }

        double rangeMeters = Math.hypot(targetPosition.getX() - releasePosition.getX(),
                targetPosition.getY() - releasePosition.getY());
        double rpmFactor = rangeMeters < SCORING.SHORT_RANGE_SHOT
                ? SCORING.SHORT_RANGE_K
                : LAUNCH_RPM_FACTOR + LAUNCH_RPM_FACTOR_PER_METER * rangeMeters;
        return rpmFactor * flywheelSurfaceSpeedToMotorRpm(ballSpeedMetersPerSecond);
    }

    /**
     * Estimates motor RPM using a no-slip contact model and a known ball spin at release.
     * Positions and ball radius are in meters. Spin is in rad/s and is positive when it
     * moves the ball surface forward at the flywheel contact point, negative when backward.
     * Use the component of spin about the axis parallel to the flywheel axle.
     * Returns zero for an unreachable shot or an invalid forward flywheel speed.
     */
    public static double calculateLaunchRpm(Translation3d releasePosition, Translation3d targetPosition,
            double ballRadiusMeters, double ballSpinRadiansPerSecond) {
        if (!Double.isFinite(ballRadiusMeters) || ballRadiusMeters <= 0.0
                || !Double.isFinite(ballSpinRadiansPerSecond)) {
            return 0.0;
        }

        double ballSpeedMetersPerSecond = calculateLaunchSpeed(releasePosition, targetPosition);
        if (ballSpeedMetersPerSecond == 0.0) {
            return 0.0;
        }

        // With no slip, wheel speed matches the ball surface speed at contact.
        double surfaceSpeedMetersPerSecond =
                ballSpeedMetersPerSecond + ballRadiusMeters * ballSpinRadiansPerSecond;
        double motorRpm = flywheelSurfaceSpeedToMotorRpm(surfaceSpeedMetersPerSecond);
        return Double.isFinite(motorRpm) && motorRpm > 0.0 ? motorRpm : 0.0;
    }

    private static double flywheelSurfaceSpeedToMotorRpm(double surfaceSpeedMetersPerSecond) {
        double flywheelRadiusFeet = SCORING.FLYWHEEL_RADIUS / 12.0;
        double flywheelRadiansPerSecond =
                surfaceSpeedMetersPerSecond * CONVERSIONS.METERS_TO_FEET / flywheelRadiusFeet;
        return flywheelRadiansPerSecond * 60.0 / (2.0 * Math.PI) * SCORING.FLYWHEEL_GEARING;
    }

    /**
     * Spins up for a stationary shot between two positions in meters.
     * Stops the shooter if the target is unreachable at the configured angle.
     */
    public void runAtTarget(Translation3d releasePosition, Translation3d targetPosition, int slot) {
        runAtSpeed(calculateLaunchRpm(releasePosition, targetPosition), slot);
    }

    /**
     * Run the shooter motor at a set speed in RPM.
     *
     * @param desiredRPM The desired RPM we want the shooter motor to achieve.
     */
    public void runAtSpeed(double desiredRPM, int slot) {
        if (!Double.isFinite(desiredRPM) || desiredRPM <= 0.0) {
            stop();
            return;
        }

        double shooterMotorVelocity = desiredRPM / 60.0;
        targetShooterRPM = desiredRPM;
        updateState();
        Logger.recordOutput("shooterMotorRPS", shooterMotorVelocity);
        // Configure the motors to run at this velocity utilizing the VelocityVoltage control modes
        leftMotor.setVelocityControl(desiredRPM, slot);
        Logger.recordOutput("Shooter Motor Velocity Voltage Info", leftMotor.getVelocityVoltageString());
    }


    public ShooterState getState() {
        return state;
    }

    public boolean isWithin() {
        return state == ShooterState.AT_SPEED;
    }

    private void updateState() {
        if (targetShooterRPM == 0.0) {
            state = ShooterState.STOPPED;
            return;
        }

        double measuredRpm = getLeftVelocityShooter() * 60.0;
        state = Math.abs(targetShooterRPM - measuredRpm) < SHOOTER.SHOOTER_TOLERANCE
                ? ShooterState.AT_SPEED
                : ShooterState.SPINNING_UP;
    }

    /**
     * Uses exponential regression to calculate speed to shoot at
     * 
     * @param distance direct distance from target
     * @return speed to shoot at 
     */
    public double shootSpeed(double distance) {
        if (distance <= 2.0){
            return 156d * distance + 1019d;
        }  else {
            return Math.pow((156d * distance + 1019d), SCORING.RANGE_EXPO);
        }
    } 
    
    public double getShooterSpeedOffset(){
        return shooterSpeedOffset;
    }

    public void increaseRPM() {
        shooterSpeedOffset += SCORING.RPM; // Orginally 10 
        SmartDashboard.putNumber("shooterSpeedOffset", shooterSpeedOffset);
    }

    /**
     * @return Command to increase RPM offset by 50
     */
    public Command increaseRPMCommand() {
        return this.runOnce(() -> increaseRPM());
    }

    public void decreaseRPM() {
        shooterSpeedOffset -= SCORING.RPM; //Orginally 10
        SmartDashboard.putNumber("shooterSpeedOffset", shooterSpeedOffset);
    }

    /**
     * @return Command to decrease RPM offset by 50
     */
    public Command decreaseRPMCommand() {
        return this.runOnce(() -> decreaseRPM());
    }

    public void stop() {
        targetShooterRPM = 0.0;
        state = ShooterState.STOPPED;
        leftMotor.setVoltage(0d);
    }

    public Command stopCommand() {
        return this.runOnce(() -> stop());
    }

    public double getLeftVelocityShooter() {
        return leftMotor.getVelocity();
    }

    public double getRightVelocityShooter() {
        return rightMotor.getVelocity();
    }

    public double getLeftMotorVoltage() {
        return leftMotor.getVoltage();
    }

    public double getRightMotorVoltage() {
        return -1 * rightMotor.getVoltage();
    }

    public double getLeftMotorCurrent() {
        return leftMotor.getCurrent();
    }

    public double getRightMotorCurrent() {
        return rightMotor.getCurrent();
    }

    /**
     * Update the PID values for the shooter motor. The NEO Motors do not allow their PID Profile to
     * be updated while running, so this must only be called while disabled.
     * 
     * Thus, this method is called in disabledPeriodic() within Robot.java.
     */
    public void updatePID() {
        double SP_NEW = SmartDashboard.getNumber("sP", SHOOTER.SHOOTER_P);
        double SI_NEW = SmartDashboard.getNumber("sI", SHOOTER.SHOOTER_I);
        double SD_NEW = SmartDashboard.getNumber("sD", SHOOTER.SHOOTER_D);
        double SV_NEW = SmartDashboard.getNumber("sV", SHOOTER.SHOOTER_V_MEDIUM);

        boolean FDiff = (P_SET != SP_NEW || I_SET != SI_NEW || D_SET != SD_NEW || V_SET != SV_NEW);

        if (FDiff) {
            leftMotor.setPID(SP_NEW, SI_NEW, SD_NEW, SV_NEW, 1);
            
            leftMotor.applyConfig();

            P_SET = SP_NEW;
            I_SET = SI_NEW;
            D_SET = SD_NEW;
            V_SET = SV_NEW;
        }
    }

    @Override
    public void periodic() {
        updateState();
        Logger.recordOutput(SHOOTER.LOG_PATH + "State", state.name());
        Logger.recordOutput(Constants.SHOOTER.LOG_PATH + "Shooter Set Vel", targetShooterRPM);
        Logger.recordOutput(Constants.SHOOTER.LOG_PATH + "Shooter Left Real Vel RPM",
                leftMotor.getVelocity() * 60d);
        Logger.recordOutput(Constants.SHOOTER.LOG_PATH + "Shooter Right Real Vel RPM",
                rightMotor.getVelocity() * 60d);
        Logger.recordOutput(Constants.SHOOTER.LOG_PATH + "Left Flywheel Motor Current",
                leftMotor.getCurrent());
        Logger.recordOutput(Constants.SHOOTER.LOG_PATH + "Right Flywheel Motor Current",
                rightMotor.getCurrent());
        Logger.recordOutput(Constants.SHOOTER.LOG_PATH + "Shooter Tolerance", isWithin());
        leftMotor.motorLogging(Constants.SHOOTER.LOG_PATH);
        rightMotor.motorLogging(Constants.SHOOTER.LOG_PATH);
    }

}

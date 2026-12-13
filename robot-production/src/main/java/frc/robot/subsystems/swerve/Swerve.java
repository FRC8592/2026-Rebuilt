// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.robot.subsystems.swerve;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.CodeConstants;
import frc.robot.Constants;
import frc.robot.Constants.SWERVE;
import frc.robot.Robot;
import frc.robot.helpers.SmoothingFilter;
import frc.utils.stormconfig.PidGains;

public class Swerve extends SubsystemBase {

    private PIDController snapToController;

    private boolean isSnailMode;
    private boolean isLessSlowMode;
    private boolean alignedHeading = false;
    private boolean isRobotRelative = false;

    private SmoothingFilter smoothingFilter;

    private CommandSwerveDrivetrain swerve;
    private final SwerveRequest.FieldCentric fieldCentric =
            new SwerveRequest.FieldCentric().withDeadband(CodeConstants.SWERVE.MAX_SPEED.times(0.01))
                    .withRotationalDeadband(Constants.SWERVE.JOYSTICK_MAX_ROTATION.times(0.01)) // Add a 1%
                                                                            // deadband
                    .withDriveRequestType(DriveRequestType.Velocity); // Use closed-loop control for
                                                                      // drive motors

    private final SwerveRequest.RobotCentric robotCentric =
            new SwerveRequest.RobotCentric().withDeadband(CodeConstants.SWERVE.MAX_SPEED.times(0.01))
                    .withRotationalDeadband(Constants.SWERVE.JOYSTICK_MAX_ROTATION.times(0.01))
                    .withDriveRequestType(DriveRequestType.Velocity);

    private SwerveRequest.SwerveDriveBrake X_Mode =
            new SwerveRequest.SwerveDriveBrake().withDriveRequestType(DriveRequestType.Velocity);

    public static ChassisSpeeds speedZero = new ChassisSpeeds();

    public Swerve(CommandSwerveDrivetrain drivetrain) {
        smoothingFilter = new SmoothingFilter(SWERVE.TRANSLATION_SMOOTHING_AMOUNT,
                SWERVE.TRANSLATION_SMOOTHING_AMOUNT, SWERVE.ROTATION_SMOOTHING_AMOUNT);

        // Turns the robot to a set heading. The gains are set by applySnapToGains().
        snapToController = new PIDController(0.0, 0.0, 0.0);
        applySnapToGains();
        snapToController.enableContinuousInput(-Math.PI, Math.PI); // makes -pi and pi friendly
                                                                   // neighbors :)
        snapToController.setTolerance(SWERVE.SNAP_TO_TOLERANCE.in(Radians)); // prevent chatter and oscillation
        SmartDashboard.putNumber("Heading Lock (deg)", 0.0);

        
        swerve = drivetrain;

        publishSwerveDriveWidget();
    }

    /**
     * Publishes the drivetrain as a "SwerveDrive" widget (Elastic, Shuffleboard) under
     * SmartDashboard/Swerve Drive. Needs {@link #swerve} set, since the getters read its state
     * whenever NetworkTables updates.
     */
    private void publishSwerveDriveWidget() {
        // Same order as the modules passed to TunerConstants.createDrivetrain()
        String[] moduleNames = {"Front Left", "Front Right", "Back Left", "Back Right"};

        SmartDashboard.putData("Swerve Drive", builder -> {
            builder.setSmartDashboardType("SwerveDrive");
            builder.addDoubleProperty("Robot Angle", () -> getYaw().getRadians(), null);
            for (int i = 0; i < moduleNames.length; i++) {
                final int idx = i;
                builder.addDoubleProperty(moduleNames[idx] + " Angle",
                        () -> swerve.getState().ModuleStates[idx].angle.getRadians(), null);
                builder.addDoubleProperty(moduleNames[idx] + " Velocity",
                        () -> swerve.getState().ModuleStates[idx].speedMetersPerSecond, null);
            }
        });
    }

    /**
     * Copies the config's heading-snap gains into the controller. It's its own method so it can
     * be re-run when the gains change.
     */
    private void applySnapToGains() {
        PidGains gains = SWERVE.SNAP_TO_GAINS;
        snapToController.setPID(gains.kP(), gains.kI(), gains.kD());
    }

    /**
     * Gets robot relative speeds commanded to the robot (NOT the calculated robot relative speeds)
     * 
     * @return current ChassisSpeeds
     */
    public ChassisSpeeds getRobotRelativeSpeeds() {
        return swerve.getState().Speeds;
    }


    /**
     * Runs the SysId Quasistatic test in the given direction for the routine specified in the
     * parameters
     * 
     * @param direction Direction of the Quasistatic routine
     * @return Command to run
     */
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return swerve.sysIdQuasistatic(direction);
    }

    /**
     * Runs the SysId Dynamic test in the given direction for the routine specified in the
     * parameters
     * 
     * @param direction Direction of the Dynamic routine
     * @return Command to run
     */
    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return swerve.sysIdDynamic(direction);
    }

    @Override
    public void periodic() {
        SwerveDriveState state = swerve.getState();

        Logger.recordOutput(Constants.SWERVE.LOG_PATH + "Current Pose", getCurrentOdometryPosition());
        Logger.recordOutput(Constants.SWERVE.LOG_PATH + "Current 3D Pose", get3DCurrentOdometryPosition());
        Logger.recordOutput(Constants.SWERVE.LOG_PATH + "ChassisSpeeds", getRobotRelativeSpeeds());
        Logger.recordOutput(Constants.SWERVE.LOG_PATH + "ModuleStates", state.ModuleStates);
        Logger.recordOutput(Constants.SWERVE.LOG_PATH + "ModulePositions", state.ModulePositions);
        Logger.recordOutput(Constants.SWERVE.LOG_PATH + "ModuleTargets", state.ModuleTargets);

        for (int i = 0; i < state.ModuleStates.length; i++) {
            Logger.recordOutput(Constants.SWERVE.LOG_PATH + "Module" + i + "/TargetSpeed",
                    state.ModuleTargets[i].speedMetersPerSecond);
            Logger.recordOutput(Constants.SWERVE.LOG_PATH + "Module" + i + "/RealSpeed",
                    state.ModuleStates[i].speedMetersPerSecond);
        }

        // CommandSwerveDrivetrain implements Subsystem and is registered with the scheduler,
        // so its periodic() already runs once per loop. Don't call it again here.
    }

    @Override
    public void simulationPeriodic() {
        Robot.FIELD.setRobotPose(getCurrentOdometryPosition());
    }

    /**
     * Send a {@code ChassisSpeeds} to the drivetrain, field-relative
     *
     * @param speeds robot-relative ChassisSpeeds speed to run the drivetrain at
     */
    public void drive(ChassisSpeeds speeds) {
        Logger.recordOutput(Constants.SWERVE.LOG_PATH + "TargetSpeeds", speeds);

        if (isRobotRelative) {
            double translationMultiplier = SWERVE.TRANSLATE_POWER_FAST;
            double rotationMultiplier = 1.0;

            if (isSnailMode) {
                translationMultiplier = SWERVE.TRANSLATE_POWER_SNAIL;
                rotationMultiplier = SWERVE.ROTATE_POWER_SNAIL;
            } else if (isLessSlowMode) {
                translationMultiplier = SWERVE.TRANSLATE_POWER_LESS_SLOW;
                rotationMultiplier = SWERVE.ROTATE_POWER_LESS_SLOW;
            }

            swerve.setControl(robotCentric
                    .withVelocityX(speeds.vxMetersPerSecond * translationMultiplier)
                    .withVelocityY(speeds.vyMetersPerSecond * translationMultiplier)
                    .withRotationalRate(speeds.omegaRadiansPerSecond * rotationMultiplier));
            return;
        }

        if (alignedHeading && !speeds.equals(speedZero)) {
            double targetHeadingRadians =
                    Math.atan2(speeds.vyMetersPerSecond, speeds.vxMetersPerSecond);
            Rotation2d targetHeading = new Rotation2d(targetHeadingRadians);
            double omega = snapToAngle(targetHeading);

            swerve.setControl(fieldCentric.withVelocityX(speeds.vxMetersPerSecond)
                    .withVelocityY(speeds.vyMetersPerSecond).withRotationalRate(omega));
        } else if (isSnailMode) {
            swerve.setControl(fieldCentric
                    .withVelocityX(speeds.vxMetersPerSecond * SWERVE.TRANSLATE_POWER_SNAIL)
                    .withVelocityY(speeds.vyMetersPerSecond * SWERVE.TRANSLATE_POWER_SNAIL)
                    .withRotationalRate(speeds.omegaRadiansPerSecond * SWERVE.ROTATE_POWER_SNAIL));
        } else if (isLessSlowMode) {
            swerve.setControl(fieldCentric
                    .withVelocityX(speeds.vxMetersPerSecond * SWERVE.TRANSLATE_POWER_LESS_SLOW)
                    .withVelocityY(speeds.vyMetersPerSecond * SWERVE.TRANSLATE_POWER_LESS_SLOW)
                    .withRotationalRate(speeds.omegaRadiansPerSecond * SWERVE.ROTATE_POWER_LESS_SLOW));
        } else {
            swerve.setControl(fieldCentric.withVelocityX(speeds.vxMetersPerSecond)
                    .withVelocityY(speeds.vyMetersPerSecond)
                    .withRotationalRate(speeds.omegaRadiansPerSecond));
        }

    }

    /**
     * Sends a robot-relative ChassisSpeeds to the drivetrain
     * 
     * @param speeds robot-relative ChassisSpeeds to run the drivetrain at
     */
    public void driveRobotRelative(ChassisSpeeds speeds) {
        swerve.setControl(robotCentric.withVelocityX(speeds.vxMetersPerSecond)
                .withVelocityY(speeds.vyMetersPerSecond)
                .withRotationalRate(speeds.omegaRadiansPerSecond));
    }
    
public void driveAtHeading(ChassisSpeeds speeds) {
    double targetDegrees =
            SmartDashboard.getNumber("Heading Lock (deg)", 0.0);

    Rotation2d targetHeading =
            Rotation2d.fromDegrees(targetDegrees);

    double omega = snapToAngle(targetHeading);

    swerve.setControl(fieldCentric
            .withVelocityX(speeds.vxMetersPerSecond)
            .withVelocityY(speeds.vyMetersPerSecond)
            .withRotationalRate(omega));

    double currentDegrees = getYaw().getDegrees();
    double errorDegrees =
            targetHeading.minus(getYaw()).getDegrees();

    Logger.recordOutput(
            Constants.SWERVE.LOG_PATH + "HeadingLock/TargetDegrees",
            targetDegrees);

    Logger.recordOutput(
            Constants.SWERVE.LOG_PATH + "HeadingLock/CurrentDegrees",
            currentDegrees);

    Logger.recordOutput(
            Constants.SWERVE.LOG_PATH + "HeadingLock/ErrorDegrees",
            errorDegrees);
}

    /**
     * Define whatever direction the robot is facing as forward
     */
    public void resetHeading() {
        swerve.seedFieldCentric();
    }

    public void alignedHeading() {
        alignedHeading = !alignedHeading;
    }

    /**
     * Stop the swerve (feed zeros for all target velocities)
     */
    public void stop() {
        drive(speedZero);
    }

    /**
     * Commands the swerve to stop
     * 
     * @return a command to stop the drivetrain
     */
    public Command stopCommand() {
        return swerve.runOnce(() -> stop());
    }

    /**
     * Turn all wheels into an "X" position so that the chassis effectively can't move
     */
    public void brake() {
        swerve.setControl(X_Mode);
    }

    /**
     * Get the rotation of the current robot pose
     * 
     * @return Rotation2d robot rotation
     */
    public Rotation2d getYaw() {
        return swerve.getState().Pose.getRotation();
    };

    /**
     * Get the current pose of the robot
     * 
     * @return Pose2d robot pose
     */
    public Pose2d getCurrentOdometryPosition() {
        return swerve.getState().Pose;
    }

    // This does not take into account z-height
    public Pose3d get3DCurrentOdometryPosition() {
        return new Pose3d(new Translation3d(swerve.getState().Pose.getTranslation()),
                swerve.getRotation3d());
    }

    public void setKnownOdometryPose(Pose2d currentPose) {
        swerve.resetPose(currentPose);

        Logger.recordOutput(Constants.SWERVE.LOG_PATH + "Console",
                ("X: " + currentPose.getX() + "; Y: " + currentPose.getY() + "; Rotation: "
                        + currentPose.getRotation().getDegrees() + "°."));
    }

    /**
     * Sets whether or not the robot runs at a slower speed
     * 
     * @param slowMode whether to slow the drivetrain
     */
    public void setSnailMode() {
        isSnailMode = !isSnailMode;
    }

    public void setLessSlowMode() {
        isLessSlowMode = !isLessSlowMode;
    }

    public void setRobotRelative(boolean robotRelative) {
        isRobotRelative = robotRelative;
    }

    /**
     * Use PID to snap the robot to a targeted rotational heading
     *
     * @param targetHeading the heading to snap to
     * @return the rotational velocity setpoint as a Rotation2d
     */
    public double snapToAngle(Rotation2d targetHeading) {
        double currYaw = getYaw().getRadians();

        return snapToController.calculate(currYaw, targetHeading.getRadians());
    }

    /**
     * Process joystick inputs for swerve control
     *
     * @param processX the raw X input from a joystick. Should be -1 to 1 (HORIZONTAL motion)
     * @param rawY the raw Y input from a joystick. Should be -1 to 1 (FORWARD motion)
     * @param rawRot the raw rotation input from a joystick. Should be -1 to 1
     *
     * @return robot-relative ChassisSpeeds
     */
    public ChassisSpeeds processJoystickInputs(double rawX, double rawY, double rawRot) {

        double driveTranslateX = (rawX >= 0 ? (Math.pow(Math.abs(rawX), SWERVE.JOYSTICK_EXPONENT))
                : -(Math.pow(Math.abs(rawX), SWERVE.JOYSTICK_EXPONENT)));

        double driveTranslateY = (rawY >= 0 ? (Math.pow(Math.abs(rawY), SWERVE.JOYSTICK_EXPONENT))
                : -(Math.pow(Math.abs(rawY), SWERVE.JOYSTICK_EXPONENT)));

        double driveRotate = (rawRot >= 0 ? (Math.pow(Math.abs(rawRot), SWERVE.JOYSTICK_EXPONENT))
                : -(Math.pow(Math.abs(rawRot), SWERVE.JOYSTICK_EXPONENT)));


        driveTranslateX *= SWERVE.TRANSLATE_POWER_FAST * SWERVE.JOYSTICK_MAX_SPEED.in(MetersPerSecond);
        driveTranslateY *= SWERVE.TRANSLATE_POWER_FAST * SWERVE.JOYSTICK_MAX_SPEED.in(MetersPerSecond);
        driveRotate *= SWERVE.ROTATE_POWER_FAST * SWERVE.JOYSTICK_MAX_ROTATION.in(RadiansPerSecond);

        Logger.recordOutput(Constants.SWERVE.LOG_PATH + "TranslateY", driveTranslateY);
        Logger.recordOutput(Constants.SWERVE.LOG_PATH + "TranslateX", driveTranslateX);
        Logger.recordOutput(Constants.SWERVE.LOG_PATH + "driveRotate", driveRotate);

        // returns a robot-relative ChassisSpeeds object
        // ChassisSpeeds constructor requires: (FORWARD, HORIZONTAL, ROTATION) ->
        // (translateY, translateX, rotate)
        return smoothingFilter
                .smooth(new ChassisSpeeds(driveTranslateY, driveTranslateX, driveRotate));
    }

    /**
     * Corrects the robot odometry using vision
     * 
     * @param visionRobotPoseMeters The robot pose using vision measuremnets
     * @param timestampSeconds Timestamp of the vision measurement in seconds
     */
    public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds) {
        swerve.addVisionMeasurement(visionRobotPoseMeters, timestampSeconds);
    }
}

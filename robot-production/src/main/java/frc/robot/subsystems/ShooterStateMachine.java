package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.SCORING;
import frc.robot.Constants.SHOOTER;
import frc.robot.helpers.TalonFXControl;

public class ShooterStateMachine extends SubsystemBase {    
    TalonFXControl leftMotor;
    TalonFXControl rightMotor;
    private ShooterState wantedState;
    private ShooterState currentState;
    private Pose2d currentRobotPose;
    private Pose2d currentTargetPose;
    private double targetDistance;
    private double shooterSpeed;
    private double targetShooterRPM;

    public ShooterStateMachine() {
        leftMotor = new TalonFXControl(SHOOTER.LEFT_MOTOR_CAN_ID, true, "leftShooterMotor");
        rightMotor = new TalonFXControl(SHOOTER.RIGHT_MOTOR_CAN_ID, true, "rightShooterMotor");
        currentRobotPose = new Pose2d();
        currentTargetPose = new Pose2d();
        targetDistance = currentRobotPose.getTranslation().getDistance(currentTargetPose.getTranslation());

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

        wantedState = ShooterState.STOPPED;
        currentState = ShooterState.STOPPED;

        SmartDashboard.putString("Shooter/CurrentState", currentState.toString());
    }

    public enum ShooterState {
        SPINNING_UP,
        RUNNING,
        STOPPED
    }

    public void setWantedState(ShooterState wantedState) {
        this.wantedState = wantedState;
    }

    private ShooterState handleStateTransition() {
        return switch (wantedState) {
            case SPINNING_UP -> ShooterState.SPINNING_UP;
            case RUNNING -> ShooterState.RUNNING;
            case STOPPED -> ShooterState.STOPPED;
        };
    }

    /**
     * Implements speed on motor slot depending on targeted RPM
     * 
     * @param desiredRPM
     * @param slot
     */
    private void runAtSpeed(double desiredRPM, int slot){
        double shooterMotorVelocity = desiredRPM / 60d; // Convert from RPM to RPS for the motor controller
        targetShooterRPM = desiredRPM;
        Logger.recordOutput("shooterMotorRPS", shooterMotorVelocity);
        // Configure the motors to run at this velocity utilizing the VelocityVoltage control modes
        leftMotor.setVelocityControl(desiredRPM, slot);
        Logger.recordOutput("Shooter Motor Velocity Voltage Info", leftMotor.getVelocityVoltageString());
    }

    /**
     * Uses exponential regression to calculate speed to shoot at
     * 
     * @param distance direct distance from target
     * @return speed to shoot at 
     */
    private double shootSpeed(double distance) {
        if (distance <= 2.0){
            shooterSpeed = 156d * distance + 1019d;
            return shooterSpeed;
        }  else {
            shooterSpeed = Math.pow((156d * distance + 1019d), SCORING.RANGE_EXPO);
            return shooterSpeed;
        }
    } 

    private void applyState() {
        switch(currentState) {
            case SPINNING_UP:
                leftMotor.setVoltage(12); //12 voltage is arbitrary
                rightMotor.setVoltage(12);//12 voltage is arbitrary
            break;
            
            case RUNNING:
                if (targetDistance <= 2.0){
                    runAtSpeed(shootSpeed(targetShooterRPM),0);
                } else if (2.0 < targetDistance && targetDistance <= 4.0) {
                    runAtSpeed(shootSpeed(targetShooterRPM), 1);
                } else {
                    runAtSpeed(shootSpeed(targetShooterRPM), 2);
                }
            break;

            case STOPPED:
                leftMotor.setVoltage(0);
                rightMotor.setVoltage(0);
            break;
        }
    }

    public ShooterState getCurrentState() {
        return currentState;
    }

    public Command setWantedStateCommand(ShooterState wantedState) {
        return Commands.runOnce(() -> setWantedState(wantedState));
    }

    public String toString() {
        return "ShooterStateMachine [wantedState=" + wantedState + ", currentState=" + currentState + "]";
    }

    @Override
    public void periodic() {
        currentState = handleStateTransition();
        Logger.recordOutput("Shooter/WantedState", wantedState.toString());
        Logger.recordOutput("Shooter/CurrentState", currentState.toString());
        applyState();
    }
}
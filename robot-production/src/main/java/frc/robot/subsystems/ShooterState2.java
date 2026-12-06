package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.SPI;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.SHOOTER;;

public class ShooterState2 extends SubsystemBase {
    private ShooterState wantedState;
    private ShooterState currentState;

    public ShooterState2() {

        wantedState = ShooterState.STOPPED;
    }

    public enum ShooterState {
        SPINNING_UP,
        RUNNING,
        STOPPED,
    }

    public void setWantedState(ShooterState wantedState) {
        this.wantedState = wantedState;
    }

    private ShooterState handleStateTransition() {
        return switch (wantedState) {
            case SPINNING_UP -> ShooterState.SPINNING_UP;
            case RUNNING -> ShooterState.RUNNING;
            case STOPPED -> ShooterState.STOPPED;
        }
    }

    private void applyState() {
        switch(currentState) {
            case SPINNING_UP:

            break;
            
            case RUNNING:
            
            break;

            case STOPPED:

            break;
        }
    }

    public ShooterState getCurrentState() {
        return currentState;
    }

    public Command setWantedStateCommand(ShooterState wantedState) {
        return Commands.runOnce(() -> setWantedState(wantedState));
    }

    @Override
    public void periodic() {
        currentState = handleStateTransition();
        Logger.recordOutput("Shooter/WantedState", wantedState.toString());
        Logger.recordOutput("Shooter/CurrentState", currentState.toString());
        applyState();
    }
}
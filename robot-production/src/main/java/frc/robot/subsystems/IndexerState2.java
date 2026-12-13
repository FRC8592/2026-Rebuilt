package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.INDEXER;
import frc.robot.helpers.SparkFlexControl;

public class IndexerState2 extends SubsystemBase{

    SparkFlexControl spinMotor;
    private IndexerState wantedState;
    private IndexerState currentState;


    public IndexerState2(){
        spinMotor = new SparkFlexControl(INDEXER.SPINNER_CAN_ID, true, "spinMotor");
        spinMotor.setInverted();
        spinMotor.setCurrentLimit(INDEXER.SPIN_CURRENT_LIMIT);

        spinMotor.setPIDF(INDEXER.SPIN_P, 
        INDEXER.SPIN_I, 
        INDEXER.SPIN_D, 
        INDEXER.SPIN_S, 
        INDEXER.SPIN_V, 
        INDEXER.SPIN_A, 
        INDEXER.SPIN_G, 
        INDEXER.SPIN_ALLOWED_ERROR);

        wantedState = IndexerState.STOP;
    }

    public enum IndexerState{
        RUNNING,
        REVERSE_RUNNING,
        STOP
    }

    public void setWantedState(IndexerState wantedState){
        this.wantedState = wantedState;
    }

    private IndexerState handleStateTransition(){
        return switch(wantedState){
            case RUNNING -> IndexerState.RUNNING;
            case REVERSE_RUNNING -> IndexerState.REVERSE_RUNNING;
            case STOP -> IndexerState.STOP;
        };
    }

    private void applyState(){
        switch(currentState){
            case RUNNING:
                spinMotor.setVoltage(11);
                break;

            case REVERSE_RUNNING:
                spinMotor.setVoltage(-11);
                break;

            case STOP:
                spinMotor.setVoltage(0);
                break;
        }
    }

    public Command setWantedStateCommand(IndexerState wantedState){
        return Commands.runOnce(() -> setWantedState(wantedState));
    }

    @Override
    public void periodic(){
        currentState = handleStateTransition();
        Logger.recordOutput("Indexer/WantedState", wantedState.toString());
        Logger.recordOutput("Indexer/CurrentState", currentState.toString());
        applyState();
    }

    public boolean isJamming() {
        if(spinMotor.getCurrent() > 50){
            return true;
        } else {
            return false;
        }
    }

    public boolean isRunning(){
        return spinMotor.getVelocity() > 0;
    }

    public boolean isReverseRunning(){
        return spinMotor.getVelocity() < 0;
    }
}



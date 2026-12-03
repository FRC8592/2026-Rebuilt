package frc.robot.helpers;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.ParentConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.Slot2Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import com.ctre.phoenix6.controls.*;

public class TalonFXControl {
    private TalonFX motor;
    private TalonFXConfiguration motorConfig;
    private CurrentLimitsConfigs motorCurrentLimit;
    private Slot0Configs motorPIDSlot0Configs;
    private Slot1Configs motorPIDSlot1Configs;
    private Slot2Configs motorPIDSlot2Configs;
    private int CAN_ID;
    private VelocityVoltage velocityVoltage;
    private PositionVoltage positionRequest;
    private String motorName;

    /**
     * @param canId
     * @param coastMode
     * Constructor for TalonFX motors
     * Instantiates motor config, encoder, current limit, velocity voltage.
     */
    public TalonFXControl(int canId, boolean coastMode, String name){
        motor = new TalonFX(canId);
        CAN_ID = canId;
        motorConfig = new TalonFXConfiguration();
        if (coastMode) {
            motorConfig.MotorOutput.withNeutralMode(NeutralModeValue.Coast);
        } else {
            motorConfig.MotorOutput.withNeutralMode(NeutralModeValue.Brake);
        }

        motor.getConfigurator().apply(motorConfig);

        motorPIDSlot0Configs = new Slot0Configs();
        motorPIDSlot1Configs = new Slot1Configs();
        motorPIDSlot2Configs = new Slot2Configs();
        
        motorCurrentLimit = new CurrentLimitsConfigs();

        motor.set(0);

        velocityVoltage = new VelocityVoltage(0);

        motorName = name;

    }

    /**
     * Sets motor position using rotations
     * @param rotations
     */

    public void setPosition(double rotations){
        PositionVoltage positionVoltage = new PositionVoltage(rotations);
        motor.setControl(positionVoltage.withPosition(rotations));
        motor.setPosition(rotations);
        positionRequest = new PositionVoltage(0);
    }

    /**
     * Sets motor voltage
     * 
     * @param voltage
     */
    public void setVoltage(double voltage) {
        motor.setVoltage(voltage);
    }

    /**
     * Sets motor percent output
     * 
     * @param power
     */
    public void setPercentOutput(double power) {
        motor.set(power);
    }

    public void stop() {
        motor.set(0);
    }

    public double getVelocity() {
        return motor.getVelocity().getValueAsDouble();
    }

    public double getVoltage() {
        return motor.getMotorVoltage().getValueAsDouble();
    }

    public double getPosition() {
        return motor.getPosition().getValueAsDouble();
    }

    public double getTicks() {
        return motor.getPosition().getValueAsDouble() * 4096;
    }

    public double getCurrent() {
        return motor.getStatorCurrent().getValueAsDouble();
    }

    public String getVelocityVoltageString() {
        return velocityVoltage.toString();
    }

    public void setFollower(TalonFXControl followerMotor, MotorAlignmentValue alignmentValue) {
        motor.setControl(new Follower(followerMotor.CAN_ID, alignmentValue));
    }

    public void setForwardSoftLimit(double forwardRotations) {
        motorConfig.SoftwareLimitSwitch
                .withForwardSoftLimitThreshold(forwardRotations)
                .withForwardSoftLimitEnable(true);
    }

    public void setReverseSoftLimit(double reverseRotations) {
        motorConfig.SoftwareLimitSwitch
                .withReverseSoftLimitThreshold(reverseRotations)
                .withReverseSoftLimitEnable(true);
    }

    public void setCurrentLimit(double currentLimit) {
        motorCurrentLimit.withStatorCurrentLimit(currentLimit).withStatorCurrentLimitEnable(true);
        motorConfig.withCurrentLimits(motorCurrentLimit);
    }

    /**
     * Set motor PID configurations using many possible values
     * 
     * @param kP
     * @param kI
     * @param kD
     * @param kS
     * @param kV
     * @param kA
     * @param slot
     */
    public void setPID(double kP, double kI, double kD, double kS, double kV, double kA, int slot){
        try{        
            Object slotObj = motorConfig.getClass().getField("Slot" + slot).get(motorConfig);
            var classa = slotObj.getClass();
            classa.getField("kP").setDouble(slotObj, kP);
            classa.getField("kI").setDouble(slotObj, kI);
            classa.getField("kD").setDouble(slotObj, kD);
            classa.getField("kS").setDouble(slotObj, kS);
            classa.getField("kV").setDouble(slotObj, kV);
            classa.getField("kA").setDouble(slotObj, kA);
        }catch(ReflectiveOperationException e){
            System.out.println("No such slot");
        }
    }

    /**
     * Set motor PID values using only P, I, D, V
     * 
     * @param kP
     * @param kI
     * @param kD
     * @param kV
     * @param slot
     */
    public void setPID(double kP, double kI, double kD, double kV, int slot){
        try{
            Object slotObj = motorConfig.getClass().getField("Slot" + slot).get(motorConfig);
            var classa = slotObj.getClass();
            classa.getField("kP").setDouble(slotObj, kP);
            classa.getField("kI").setDouble(slotObj, kI);
            classa.getField("kD").setDouble(slotObj, kD);
            classa.getField("kV").setDouble(slotObj, kV);
        }catch(ReflectiveOperationException e){
            System.out.println("No such slot");
        }
    }

    public void tuningPID(int slot){
        try{
            Object slotObj = motorConfig.getClass().getField("Slot" + slot).get(motorConfig);
            var classa = slotObj.getClass();
            SmartDashboard.putNumber(motorName + "P" , classa.getField("kP").getDouble(classa));
            SmartDashboard.putNumber(motorName + "I" , classa.getField("kI").getDouble(classa));
            SmartDashboard.putNumber(motorName + "D" , classa.getField("kD").getDouble(classa));
            SmartDashboard.putNumber(motorName + "S" , classa.getField("kS").getDouble(classa));
            SmartDashboard.putNumber(motorName + "V" , classa.getField("kV").getDouble(classa));
            SmartDashboard.putNumber(motorName + "A" , classa.getField("kA").getDouble(classa));
        }catch(ReflectiveOperationException e){
            System.out.println("No such slot");
        }
    }

    /**
     * Sets motor velocity using RPS
     * 
     * @param desiredRPM
     * @param slot
     */
    public void setVelocityControl(double desiredRPM, int slot) {
        motor.setControl(velocityVoltage.withSlot(slot).withVelocity(desiredRPM / 60.0));
    }

    /**
     * Sets motor position using rotations
     * 
     * @param rotations
     * @param slot
     */

    public void setPositionControl(double rotations, int slot) {
        motor.setControl(positionRequest.withSlot(slot).withPosition(rotations));
    }

    /**
     * Configures the motors themselves with the configuration we have done.
     */
    public void applyConfig() {
        motor.getConfigurator().apply(motorConfig);
    }

    /**
     * When set to true, forces motor to utilize brake mode behaviour during a
     * neutral state.
     */
    public void overrideBrakeDurNeutral(boolean override) {
        positionRequest.withOverrideBrakeDurNeutral(override);
    }

    /**
     * Configures whether the motor spins clockwise or counterclockwise for positive
     * control demands
     */
    public void inverted(InvertedValue direction) {
        motorConfig.MotorOutput.withInverted(direction);
    }

    /**
     * Restricts the maximum electrical current allowed to flow through a motor's
     * stator windings
     */
    public void statorCurrentLimit(double currentLimit) {
        motorConfig.CurrentLimits.withStatorCurrentLimit(currentLimit).withStatorCurrentLimitEnable(true);
        motor.getConfigurator().apply(motorConfig);
    }

    public void motorLogging(String logPath){
        Logger.recordOutput(logPath + motorName + "/" +  "RPM", getVelocity());
        Logger.recordOutput(logPath +  motorName + "/" +  "Rotations", getPosition());
        Logger.recordOutput(logPath +  motorName + "/" +  "Ticks", getTicks());
        Logger.recordOutput(logPath +  motorName + "/" +  "Voltage", getVoltage());
        Logger.recordOutput(logPath +  motorName + "/" +  "Current", getCurrent());
    }
}

package frc.robot.subsystems;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;

public class Climber extends SubsystemBase implements BaseLinearMechanism{

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
    private final NeutralOut stopRequest = new NeutralOut();
    public static final class Constants{

        public static final class SUBSYSTEM_CONSTANTS{

            public static final double CURRENT_LIMIT = 0.0;
            public static final double KS = 0.0;
            public static final double KG = 0.0;
            public static final double KV = 0.0;
            public static final double KA = 0.0;
            public static final double KP = 0.0;
            public static final double KI = 0.0;
            public static final double KD = 0.0;
           //plz help


        }


        public static final class LEFT_MOTOR{

            public static final int CAN_ID = 1;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
            public static final double MAX_VELOCITY_ROTATIONS_PER_SECOND  = 0.0;
            public static final double MAX_ACCELERATION_ROTATIONS_PER_SECOND_SQUARED = 0.0;
            
        }
        
        public static final class RIGHT_MOTOR{

            public static final int CAN_ID = 2;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
            public static final double MAX_VELOCITY_ROTATIONS_PER_SECOND  = 0.0;
            public static final double MAX_ACCELERATION_ROTATIONS_PER_SECOND_SQUARED = 0.0;
            
        }




    }




    private final TalonFX leftMotor = new TalonFX(Constants.LEFT_MOTOR.CAN_ID);
    private final TalonFX rightMotor = new TalonFX(Constants.RIGHT_MOTOR.CAN_ID);

    private final TalonFXConfiguration leftConfig = new TalonFXConfiguration();
    private final TalonFXConfiguration rightConfig = new TalonFXConfiguration();

    public Climber() {

        leftConfig.MotorOutput.withInverted(Constants.LEFT_MOTOR.INVERTED).withNeutralMode(NeutralModeValue.Brake);
        leftConfig.CurrentLimits.withStatorCurrentLimit(Constants.SUBSYSTEM_CONSTANTS.CURRENT_LIMIT).withStatorCurrentLimitEnable(true);
        leftMotor.getConfigurator().apply(leftConfig);

        rightConfig.MotorOutput.withInverted(Constants.RIGHT_MOTOR.INVERTED).withNeutralMode(NeutralModeValue.Brake);
        rightConfig.CurrentLimits.withStatorCurrentLimit(Constants.SUBSYSTEM_CONSTANTS.CURRENT_LIMIT).withStatorCurrentLimitEnable(true);
        rightMotor.getConfigurator().apply(rightConfig);

        leftConfig.Slot0.kS = Constants.SUBSYSTEM_CONSTANTS.KS;
        leftConfig.Slot0.kG = Constants.SUBSYSTEM_CONSTANTS.KG;
        leftConfig.Slot0.kV = Constants.SUBSYSTEM_CONSTANTS.KV;
        leftConfig.Slot0.kA = Constants.SUBSYSTEM_CONSTANTS.KA;
        leftConfig.Slot0.kP = Constants.SUBSYSTEM_CONSTANTS.KP;
        leftConfig.Slot0.kI = Constants.SUBSYSTEM_CONSTANTS.KI;
        leftConfig.Slot0.kD = Constants.SUBSYSTEM_CONSTANTS.KD;
        leftConfig.Slot0.GravityType = GravityTypeValue.Elevator_Static; //NO IDEA WHAT THIS DOES AND IF ITS CORRECT
        leftConfig.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

        rightConfig.Slot0.kS = Constants.SUBSYSTEM_CONSTANTS.KS;
        rightConfig.Slot0.kG = Constants.SUBSYSTEM_CONSTANTS.KG;
        rightConfig.Slot0.kV = Constants.SUBSYSTEM_CONSTANTS.KV;
        rightConfig.Slot0.kA = Constants.SUBSYSTEM_CONSTANTS.KA;
        rightConfig.Slot0.kP = Constants.SUBSYSTEM_CONSTANTS.KP;
        rightConfig.Slot0.kI = Constants.SUBSYSTEM_CONSTANTS.KI;
        rightConfig.Slot0.kD = Constants.SUBSYSTEM_CONSTANTS.KD;
        rightConfig.Slot0.GravityType = GravityTypeValue.Elevator_Static;
        rightConfig.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;
        //PLZ HAVE JONNY LOOK AT ABOVE TO SEE WHAT WE SHOULD USE INSTED OF ELAVETER STATIC

        leftConfig.MotionMagic.MotionMagicCruiseVelocity = Constants.LEFT_MOTOR.MAX_VELOCITY_ROTATIONS_PER_SECOND;
        leftConfig.MotionMagic.MotionMagicAcceleration = Constants.LEFT_MOTOR.MAX_ACCELERATION_ROTATIONS_PER_SECOND_SQUARED;

        rightConfig.MotionMagic.MotionMagicCruiseVelocity = Constants.RIGHT_MOTOR.MAX_VELOCITY_ROTATIONS_PER_SECOND;
        rightConfig.MotionMagic.MotionMagicAcceleration = Constants.RIGHT_MOTOR.MAX_ACCELERATION_ROTATIONS_PER_SECOND_SQUARED;
    }


    @Override
    public double getPosition(){
        //Average the individual positions to get a more accurate position
        return (leftMotor.getPosition().getValueAsDouble()+rightMotor.getPosition().getValueAsDouble())/2;
    }
    
    @Override
    public void resetPosition() {
        leftMotor.setPosition(0);
    }

    @Override
    public void setVoltage(double voltage) {
        // TODO Auto-generated method stub
        leftMotor.setControl(voltageRequest.withOutput(voltage));
        rightMotor.setControl(voltageRequest.withOutput(voltage));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'moveToCurrentGoalCommand'");
    }

    @Override
    public Command moveToPositionCommand(Supplier goalPositionSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'moveToPositionCommand'");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier goalPositionSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'moveToArbitraryPositionCommand'");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier delta) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'movePositionDeltaCommand'");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'holdCurrentPositionCommand'");
    }

    @Override
    public Command resetPositionCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'resetPositionCommand'");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier speed) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setOverridenSpeedCommand'");
    }

    @Override
    public Command coastMotorsCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'coastMotorsCommand'");
    }

}

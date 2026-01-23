package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.PositionTracker;
import com.techhounds.houndutil.houndlog.SignalManager;

public class Climber extends SubsystemBase implements BaseLinearMechanism{

    public static final class Constants{

        public static final class SUBSYSTEM_CONSTANTS{

            public static final double CURRENT_LIMIT = 0.0;

        }


        public static final class LEFT_MOTOR{

            public static final int CAN_ID = 1;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;

            
        }
        
        public static final class RIGHT_MOTOR{

            public static final int CAN_ID = 2;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
            
            
        }




    }




    private final TalonFX leftMotor = new TalonFX(Constants.LEFT_MOTOR.CAN_ID);
    private final TalonFX rightMotor = new TalonFX(Constants.RIGHT_MOTOR.CAN_ID);

    private final TalonFXConfiguration leftConfig = new TalonFXConfiguration();
    private final TalonFXConfiguration rightConfig = new TalonFXConfiguration();

    public Climber(PositionTracker positionTracker) {

        leftConfig.MotorOutput.withInverted(Constants.LEFT_MOTOR.INVERTED).withNeutralMode(NeutralModeValue.Brake);
        leftConfig.CurrentLimits.withStatorCurrentLimit(Constants.SUBSYSTEM_CONSTANTS.CURRENT_LIMIT).withStatorCurrentLimitEnable(true);
        leftMotor.getConfigurator().apply(leftConfig);

        rightConfig.MotorOutput.withInverted(Constants.RIGHT_MOTOR.INVERTED).withNeutralMode(NeutralModeValue.Brake);
        rightConfig.CurrentLimits.withStatorCurrentLimit(Constants.SUBSYSTEM_CONSTANTS.CURRENT_LIMIT).withStatorCurrentLimitEnable(true);
        rightMotor.getConfigurator().apply(rightConfig);
    }


    @Override
    public double getPosition(){
        return 0.5*leftMotor.getPosition().getValueAsDouble()+0.5*rightMotor.getPosition().getValueAsDouble();
    }
    
    @Override
    public void resetPosition() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'resetPosition'");
    }

    @Override
    public void setVoltage(double voltage) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setVoltage'");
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

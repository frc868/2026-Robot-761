package frc.robot.subsystems;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseShooter;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.subsystems.Shooter.Constants.*;

//Gets rid of yellow lines  
// @SuppressWarnings("unused")

public class Shooter extends SubsystemBase implements BaseShooter{

    public static final class Constants {

            public static final int CAN_ID = 1;
            public static final double CURRENT_LIMIT = 30;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;

        public static final class MOTION_MAGIC {
            private static final double kS = 0.0;
            private static final double kV = 0.0; 
            private static final double kG = 0.0;
            private static final double kA = 0.0; 

            private static final double kP = 0.0;
            private static final double kI = 0.0;
            private static final double kD = 0.0;

            private static final double MAX_ACCELERATION = 0.0;
            private static final double MAX_VELOCITY = 0.0;
            private static final double JERK = 0.0;
        }
        public static final class MOTOR_CONFIG {
            private static final double WHEEL_CIRCUMFERENCE = 0.0; //Meters
            private static final double GEAR_RATIO = 1.0;
            
        }
    }

    private TalonFX motor = new TalonFX(Constants.CAN_ID);
    private TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    public Shooter() {
        motorConfig.MotorOutput
            .withInverted(Constants.INVERTED)
            .withNeutralMode(NeutralModeValue.Brake);   
        motorConfig.CurrentLimits
            .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
            .withStatorCurrentLimitEnable(true);
        
        //motorConfig.Feedback
            //.withSensorToMechanismRatio(WHEEL_CIRCUMFERENCE /GEAR_RATIO);

        motorConfig.Slot0.kS = Constants.MOTION_MAGIC.kS;
        motorConfig.Slot0.kG = Constants.MOTION_MAGIC.kG;
        motorConfig.Slot0.kV = Constants.MOTION_MAGIC.kV;
        motorConfig.Slot0.kA = Constants.MOTION_MAGIC.kA;    
        motorConfig.Slot0.kP = Constants.MOTION_MAGIC.kP; 
        motorConfig.Slot0.kI = Constants.MOTION_MAGIC.kI;
        motorConfig.Slot0.kD = Constants.MOTION_MAGIC.kD;
        //motor1Config.Slot0.GravityType = GravityTypeValue.Elevator_Static;

        motorConfig.MotionMagic.MotionMagicAcceleration = Constants.MOTION_MAGIC.MAX_ACCELERATION;
        motorConfig.MotionMagic.MotionMagicCruiseVelocity  = Constants.MOTION_MAGIC.MAX_VELOCITY ;
        motorConfig.MotionMagic.MotionMagicJerk = Constants.MOTION_MAGIC.JERK;

        motor.getConfigurator().apply(motorConfig);
    }

    @Override
    public double getVelocity() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getVelocity'");
    }

    @Override
    public void setVoltage(double voltage) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setVoltage'");
    }

    @Override
    public Command spinAtVelocityCommand(Supplier<Double> goalVelocitySupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'spinAtVelocityCommand'");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setOverridenSpeedCommand'");
    }

    @Override
    public Command coastMotorsCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'coastMotorsCommand'");
    }





}
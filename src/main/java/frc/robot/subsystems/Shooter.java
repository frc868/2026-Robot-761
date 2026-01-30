package frc.robot.subsystems;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.units.Units.Second;

import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;

import com.techhounds.houndutil.houndlib.subsystems.BaseFlywheel;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Acceleration;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.subsystems.Shooter.Constants.LEFT_MOTOR;
import frc.robot.subsystems.Shooter.Constants.MOTION_MAGIC;
import frc.robot.subsystems.Shooter.Constants.MOTOR_CONFIG;
import frc.robot.subsystems.Shooter.Constants.RIGHT_MOTOR;

import static frc.robot.subsystems.Shooter.Constants.*;

//Gets rid of yellow lines  
 //@SuppressWarnings("unused")

public class Shooter extends SubsystemBase implements BaseFlywheel {

    public static final class Constants {

        public static final double CURRENT_LIMIT = 40.0;

        public static final class LEFT_MOTOR {
            public static final int CAN_ID = 1;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
        }
        public static final class RIGHT_MOTOR {
            public static final int CAN_ID = 2;
            public static final InvertedValue INVERTED = InvertedValue.CounterClockwise_Positive;
        }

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

        public static enum Position {
            LOW(7.0),
            MEDIUM(9.0),
            HIGH(12.0),
            REVERSE(-5.0);

            public final double value;

            private Position(double value) {
                this.value = value;
            }
        }
    }

    private final StatusSignal<Angle> leftPositionSignal;
    private final StatusSignal<AngularVelocity> leftVelocitySignal;
    private final StatusSignal<Voltage> leftVoltageSignal;

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withEnableFOC(true);


    private TalonFX leftMotor = new TalonFX(LEFT_MOTOR.CAN_ID);
    private TalonFX rightMotor = new TalonFX(RIGHT_MOTOR.CAN_ID);

    private TalonFXConfiguration leftConfig = new TalonFXConfiguration();
    private TalonFXConfiguration rightConfig = new TalonFXConfiguration();



    public Shooter() {
        leftConfig.MotorOutput
            .withInverted(LEFT_MOTOR.INVERTED)
            .withNeutralMode(NeutralModeValue.Brake);
        leftConfig.CurrentLimits
            .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
            .withStatorCurrentLimitEnable(true);

        leftConfig.Slot0.kS = MOTION_MAGIC.kS;
        leftConfig.Slot0.kG = MOTION_MAGIC.kG;
        leftConfig.Slot0.kV = MOTION_MAGIC.kV;
        leftConfig.Slot0.kA = MOTION_MAGIC.kA;    
        leftConfig.Slot0.kP = MOTION_MAGIC.kP; 
        leftConfig.Slot0.kI = MOTION_MAGIC.kI;
        leftConfig.Slot0.kD = MOTION_MAGIC.kD;

        leftConfig.MotionMagic.MotionMagicAcceleration = MOTION_MAGIC.MAX_ACCELERATION;
        leftConfig.MotionMagic.MotionMagicCruiseVelocity  = MOTION_MAGIC.MAX_VELOCITY ;
        leftConfig.MotionMagic.MotionMagicJerk = MOTION_MAGIC.JERK;

        rightConfig.MotorOutput
            .withInverted(LEFT_MOTOR.INVERTED)
            .withNeutralMode(NeutralModeValue.Brake);   
        rightConfig.CurrentLimits
            .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
            .withStatorCurrentLimitEnable(true);

        rightConfig.Slot0.kS = MOTION_MAGIC.kS;
        rightConfig.Slot0.kG = MOTION_MAGIC.kG;
        rightConfig.Slot0.kV = MOTION_MAGIC.kV;
        rightConfig.Slot0.kA = MOTION_MAGIC.kA;    
        rightConfig.Slot0.kP = MOTION_MAGIC.kP; 
        rightConfig.Slot0.kI = MOTION_MAGIC.kI;
        rightConfig.Slot0.kD = MOTION_MAGIC.kD;
        rightConfig.MotionMagic.MotionMagicAcceleration = MOTION_MAGIC.MAX_ACCELERATION;
        rightConfig.MotionMagic.MotionMagicCruiseVelocity  = MOTION_MAGIC.MAX_VELOCITY ;
        rightConfig.MotionMagic.MotionMagicJerk = MOTION_MAGIC.JERK;

        leftConfig.Feedback
            .withSensorToMechanismRatio(MOTOR_CONFIG.WHEEL_CIRCUMFERENCE / MOTOR_CONFIG.GEAR_RATIO);


        leftMotor.getConfigurator().apply(leftConfig);
        rightMotor.getConfigurator().apply(rightConfig);

        leftPositionSignal = leftMotor.getPosition();
        leftVelocitySignal = leftMotor.getVelocity();
        leftVoltageSignal = leftMotor.getMotorVoltage();
    }
    public void stop() {
        leftMotor.setVoltage(0);
        rightMotor.setVoltage(0);
    }
    
    @Override
    public void setVoltage(Voltage voltage) {
        double volts = MathUtil.clamp(voltage.in(Volts), -12.0, 12.0);
        rightMotor.setControl(voltageRequest.withOutput(volts));
    }


    @Override
    public AngularVelocity getVelocity() {
        return RotationsPerSecond.of(leftVelocitySignal.getValue().in(RotationsPerSecond));
    }
    
    @Override
    public Command spinAtVelocityCommand(Supplier<AngularVelocity> goalVelocitySupplier) {
       return run(() -> {
            leftMotor.setControl(velocityRequest.withVelocity(goalVelocitySupplier.get()));
        }).withName("shooter.spinAtVelocity");
    }                           
    
    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(
            () -> setVoltage(Volts.of(12.0 * speed.get())),
            () -> setVoltage(Volts.of(0.0))
        ).withName("shooter.setOverriddenSpeed");
}

    @Override
    public Command coastMotorsCommand() {
        return runOnce(() -> stop ())
            .andThen(()->{
                leftMotor.setNeutralMode(NeutralModeValue.Coast);
                rightMotor.setNeutralMode(NeutralModeValue.Coast);
            }).finallyDo((d)->{
                leftMotor.setNeutralMode(NeutralModeValue.Brake);
                rightMotor.setNeutralMode(NeutralModeValue.Brake);
                //interuption behavior doesnt let the subsystem move if another command wants it to
            }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
            .withName("elevator.coastMotors");
    }




    //ADDED JONNY SYSID FOR SHOOTER

    /** This is the SysID routine for the intake
     * It uses the SysIdRoutine class from WPILib to run the SysID routines
     **/
    private SysIdRoutine sysIdRoutine = new SysIdRoutine(
        new SysIdRoutine.Config(
             null,
            Volts.of(4),
            Second.of(5),
            (state) -> SignalLogger.writeString("state", state.toString())
        ),
        new SysIdRoutine.Mechanism(
            voltage -> setVoltage(voltage),
            null,
            this
        )
    );

    /** This Command runs the quasistatic SysID routine
     * @param direction: The direction to run the routine in (forward or reverse)
     * @return Command to run the quasistatic SysID routine
     **/
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction);
     }

    /** This Command runs the dynamic SysID routine
     * @param direction: The direction to run the routine in (forward or reverse)
     * @return Command to run the dynamic SysID routine
     */
    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction);
     }






}
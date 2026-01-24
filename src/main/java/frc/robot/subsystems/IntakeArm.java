package frc.robot.subsystems;

import static edu.wpi.first.units.Units.RotationsPerSecond;

import java.util.function.Supplier;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;
import com.techhounds.houndutil.houndlib.PositionTracker;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.subsystems.IntakeArm.Constants.*;

public class IntakeArm extends SubsystemBase implements BasePivot<Position> {
    public static class Constants {     

        public static final double CURRENT_LIMIT = 30;

        public static final class LEFT_MOTOR {
            public static final int CAN_ID = 1;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
        }

        public static final class RIGHT_MOTOR {
            public static final int CAN_ID = 1;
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
            IN((0.0)),
            OUT((0));

            public final double value;

            private Position(double value) {
                this.value = value;
            }
        }
    }


    private TalonFX leftMotor = new TalonFX(LEFT_MOTOR.CAN_ID);
    private TalonFX rightMotor = new TalonFX(RIGHT_MOTOR.CAN_ID);

    private TalonFXConfiguration leftConfig = new TalonFXConfiguration();
    private TalonFXConfiguration rightConfig = new TalonFXConfiguration();

    private final StatusSignal<Angle> positionSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
    private final NeutralOut stopRequest = new NeutralOut();

    private double goalPosition;

    public IntakeArm(PositionTracker positionTracker) {
        leftConfig.MotorOutput
            .withInverted(LEFT_MOTOR.INVERTED)
            .withNeutralMode(NeutralModeValue.Brake);
        leftConfig.CurrentLimits
            .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
            .withStatorCurrentLimitEnable(true);
        leftConfig.Feedback
            .withSensorToMechanismRatio(MOTOR_CONFIG.WHEEL_CIRCUMFERENCE / MOTOR_CONFIG.GEAR_RATIO);

        leftConfig.Slot0.kS = Constants.MOTION_MAGIC.kS;
        leftConfig.Slot0.kG = Constants.MOTION_MAGIC.kG;
        leftConfig.Slot0.kV = Constants.MOTION_MAGIC.kV;
        leftConfig.Slot0.kA = Constants.MOTION_MAGIC.kA;    
        leftConfig.Slot0.kP = Constants.MOTION_MAGIC.kP; 
        leftConfig.Slot0.kI = Constants.MOTION_MAGIC.kI;
        leftConfig.Slot0.kD = Constants.MOTION_MAGIC.kD;

        leftConfig.MotionMagic.MotionMagicAcceleration = MOTION_MAGIC.MAX_ACCELERATION;
        leftConfig.MotionMagic.MotionMagicCruiseVelocity  = MOTION_MAGIC.MAX_VELOCITY ;
        leftConfig.MotionMagic.MotionMagicJerk = MOTION_MAGIC.JERK;

        rightConfig.MotorOutput
            .withInverted(LEFT_MOTOR.INVERTED)
            .withNeutralMode(NeutralModeValue.Brake);   
        rightConfig.CurrentLimits
            .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
            .withStatorCurrentLimitEnable(true);
        rightConfig.Feedback
            .withSensorToMechanismRatio(MOTOR_CONFIG.WHEEL_CIRCUMFERENCE / MOTOR_CONFIG.GEAR_RATIO);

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


        leftMotor.getConfigurator().apply(leftConfig);
        rightMotor.getConfigurator().apply(rightConfig);

        positionSignal = leftMotor.getPosition();
        velocitySignal = leftMotor.getVelocity();
    }
    

    @Override
    public double getPosition() {
        return velocitySignal.getValue().in(RotationsPerSecond);
    }

    @Override
    public void resetPosition() {
        leftMotor.setPosition(Position.IN.value);
        rightMotor.setPosition(Position.IN.value);
    }

    @Override
    public void setVoltage(double voltage) {
        leftMotor.setControl(voltageRequest.withOutput(voltage));
        rightMotor.setControl(voltageRequest.withOutput(voltage));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        leftMotor.setControl(positionRequest.withPosition(goalPosition));
        throw new UnsupportedOperationException("Unimplemented method 'moveTOcurrentGoalCommand'");
    }

    @Override
    public Command moveToPositionCommand(Supplier<Position> goalPositionSupplier) {
        return Commands.sequence(
            Commands.runOnce(() -> goalPosition = goalPositionSupplier.get().value),
            moveToCurrentGoalCommand().repeatedly()
        ).withTimeout(1.0);
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Double> goalPositionSupplier) {
        return Commands.parallel(
            Commands.run(() -> goalPosition = goalPositionSupplier.get()),
            moveToCurrentGoalCommand()).withName("IntakeArm.moveToArbitraryPosition");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Double> delta) {
        return moveToArbitraryPositionCommand(() -> goalPosition + delta.get())
        .withName("shooterHood.movePositionDelta");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> goalPosition = positionSignal.getValueAsDouble()).andThen(moveToCurrentGoalCommand())
                .withName("IntakeArm.holdCurrentPosition");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(this::resetPosition).withName("IntakeArm.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
       return runEnd(() -> setVoltage(12.0 * speed.get()), () -> setVoltage(0))
                .withName("IntakeArm.setOverriddenSpeed");   
    }

    @Override
    public Command coastMotorsCommand() {
        return runOnce(() -> setVoltage(0))
                .andThen(() -> {
                    leftMotor.setNeutralMode(NeutralModeValue.Coast);
                    rightMotor.setNeutralMode(NeutralModeValue.Coast);
                })
                .finallyDo(() -> {
                    leftMotor.setNeutralMode(NeutralModeValue.Brake);
                    rightMotor.setNeutralMode(NeutralModeValue.Brake);
                })
                .withName("IntakeArm.coastMotorsCommand");    }
    
}

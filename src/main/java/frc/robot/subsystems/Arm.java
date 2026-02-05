package frc.robot.subsystems;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.PositionTracker;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import static frc.robot.subsystems.Arm.Constants.*;

import frc.robot.subsystems.Arm.Constants.FEEDFORWARD;
import frc.robot.subsystems.Arm.Constants.MM;
import frc.robot.subsystems.Arm.Constants.MOTIONMAGIC;
import frc.robot.subsystems.Arm.Constants.Position;
import edu.wpi.first.units.Units;

public class Arm extends SubsystemBase implements BasePivot<Position> {

    public static final class Constants {
        public static final class ARM {
            /**Acceptable range for goal position (used for atGoal command) */
            public static final double GOAL_POSITION_RANGE = 0.0; // TODO find good value

            public static final double GEAR_RATIO = 23.0;

            public static final double STOW_POSITION = 139.46;

            public static final double PLOY_POSITION = 28.0;
        }

        public static final class LEFT_MOTOR {
            /**Inversion for pivot motor */
            public static final InvertedValue INVERTED_VALUE = InvertedValue.Clockwise_Positive;

            /**CAN_ID for pivot motor */
            public static final int CAN_ID = 10;

            /**Current limit for pivot */
            public static final double CURRENT_LIMIT = 40; // TODO find good value
        }

        public static final class RIGHT_MOTOR {
            /**Inversion for pivot motor */
            public static final InvertedValue INVERTED_VALUE = InvertedValue.CounterClockwise_Positive;

            /**CAN_ID for pivot motor */
            public static final int CAN_ID = 11;

            /**Current limit for pivot */
            public static final double CURRENT_LIMIT = 40; // TODO find good value
        }

        /**Enum for pivot positions */
        public static enum Position {
        L1(0.0), // TODO find good value
        L2(0.0), // TODO find good value
        HARD_STOP(0.0); // TODO find good value
        public final double position;

            private Position(final double position) {
                this.position = position;
            }
        }
    
     public static final class FEEDFORWARD {
            /** Voltage required to overcome gravity. */
            public static final double kG = 0; // TODO find good value
            /** Voltage required to overcome motor's static friction. */
            public static final double kS = 0; // TODO find good value
            /** Voltage required to maintain constant velocity on motor. */
            public static final double kV = 0; // TODO find good value
            /** Voltage required to induce a given acceleration on motor. */
            public static final double kA = 0; // TODO find good value
        }

     public static final class MM {
            /** Proportional term constant which drives error to zero proportionally. */
            public static final double kP = 0; // TODO find good value
            /**
             * Integral term constant which overcomes steady-state error. Should be used
             * with caution due to integral windup.
             */
            public static final double kI = 0; // TODO find good value
            /** Derivative term constant which dampens rate of error correction. */
            public static final double kD = 0; // TODO find good value
        }

    public static final class MOTIONMAGIC {
            /** Target cruise velocity along course of motion. */
            public static final double CRUISE_VELOCITY = 0; // TODO find good value
            /** Target acceleration of beginning and end of course of motion. */
            public static final double ACCELERATION = 0; // TODO find good value
            /** Target jerk along course of motion. */
            public static final double JERK = 0; // TODO find good value
        }
    }

    /** Object for left pivot motor */
    private final TalonFX leftMotor = new TalonFX(LEFT_MOTOR.CAN_ID);

    /** Object for right pivot motor */
    private final TalonFX rightMotor = new TalonFX(RIGHT_MOTOR.CAN_ID);

    private final TalonFXConfiguration leftMotorConfigs = new TalonFXConfiguration();
    private final TalonFXConfiguration rightMotorConfigs = new TalonFXConfiguration();

     /**
     * Request object for motor voltage according to Motion Magic motion profile.
     */
    private final MotionMagicVoltage motionMagicVoltageRequest = new MotionMagicVoltage(Position.L1.position);
    /** Request object for setting elevator motors' voltage directly. */
    private final VoltageOut voltageRequest = new VoltageOut(0); // TODO find good value
    /** Request object for stopping the motor. */
    private final NeutralOut stopRequest = new NeutralOut();

    /** Tracks whether the pivot has been initialized (for example, if position has been reset). */
    private boolean initialized = false;

    /** Method for applying configs to pivot motor  */
    public Arm(PositionTracker positionTracker) {
        leftMotorConfigs.MotorOutput.Inverted = LEFT_MOTOR.INVERTED_VALUE;
        rightMotorConfigs.MotorOutput.Inverted = RIGHT_MOTOR.INVERTED_VALUE;
        
        leftMotorConfigs.CurrentLimits.SupplyCurrentLimit = LEFT_MOTOR.CURRENT_LIMIT;
        rightMotorConfigs.CurrentLimits.SupplyCurrentLimit = RIGHT_MOTOR.CURRENT_LIMIT;

        leftMotorConfigs.Slot0.kS = FEEDFORWARD.kS;
        leftMotorConfigs.Slot0.kG = FEEDFORWARD.kG;
        leftMotorConfigs.Slot0.kV = FEEDFORWARD.kV;
        leftMotorConfigs.Slot0.kA = FEEDFORWARD.kA;
        leftMotorConfigs.Slot0.kP = MM.kP;
        leftMotorConfigs.Slot0.kI = MM.kI;
        leftMotorConfigs.Slot0.kD = MM.kD;

        rightMotorConfigs.Slot0.kS = FEEDFORWARD.kS;
        rightMotorConfigs.Slot0.kG = FEEDFORWARD.kG;
        rightMotorConfigs.Slot0.kV = FEEDFORWARD.kV;
        rightMotorConfigs.Slot0.kA = FEEDFORWARD.kA;
        rightMotorConfigs.Slot0.kP = MM.kP;
        rightMotorConfigs.Slot0.kI = MM.kI;
        rightMotorConfigs.Slot0.kD = MM.kD;
        
        leftMotorConfigs.MotionMagic.MotionMagicCruiseVelocity = MOTIONMAGIC.CRUISE_VELOCITY;
        leftMotorConfigs.MotionMagic.MotionMagicAcceleration = MOTIONMAGIC.ACCELERATION;
        leftMotorConfigs.MotionMagic.MotionMagicJerk = MOTIONMAGIC.JERK;
        
        rightMotorConfigs.MotionMagic.MotionMagicCruiseVelocity = MOTIONMAGIC.CRUISE_VELOCITY;
        rightMotorConfigs.MotionMagic.MotionMagicAcceleration = MOTIONMAGIC.ACCELERATION;
        rightMotorConfigs.MotionMagic.MotionMagicJerk = MOTIONMAGIC.JERK;

        leftMotor.getConfigurator().apply(leftMotorConfigs);
        rightMotor.getConfigurator().apply(rightMotorConfigs);

        leftMotor.setNeutralMode(NeutralModeValue.Coast);
        rightMotor.setNeutralMode(NeutralModeValue.Coast);
    }

    /** Safety check for running commands */
    public ControlRequest outputRequestWithSafeties(ControlRequest controlRequest) {
        if (!initialized) {
            return stopRequest;
        }
        return controlRequest;
    }

    /** Calculates if the pivot is at its goal position. */
    public boolean atGoal() {
        return Math.abs(getPosition().in(Units.Rotations) - motionMagicVoltageRequest.Position) < ARM.GOAL_POSITION_RANGE;
    }

    @Override
    public Angle getPosition() {        
        Units.Rotations.of(leftMotor.getPosition().getValueAsDouble());
        Units.Rotations.of(rightMotor.getPosition().getValueAsDouble());
        return Units.Rotations.of((leftMotor.getPosition().getValueAsDouble() + rightMotor.getPosition().getValueAsDouble()) / 2.0);
    }

    @Override
    public void resetPosition() {
        leftMotor.setPosition(Position.L1.position);
        rightMotor.setPosition(Position.L1.position);
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> leftMotor.setControl(outputRequestWithSafeties(
                motionMagicVoltageRequest.withPosition(motionMagicVoltageRequest.Position).withEnableFOC(true))))
                .until(this::atGoal).withName("Arm.moveToCurrentGoalCommand");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> delta) {
        return moveToArbitraryPositionCommand(() -> Units.Rotations.of(getPosition().in(Units.Rotations) + delta.get().in(Units.Rotations)))
                .withName("Arm.movePositionDeltaCommand");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> {
            Angle currentPosition = getPosition();

            if (currentPosition.in(Units.Rotations) >= Position.HARD_STOP.position) {
                leftMotor.setControl(stopRequest);
                rightMotor.setControl(stopRequest);
            } else {
                leftMotor.setControl(outputRequestWithSafeties(
                        motionMagicVoltageRequest.withPosition(currentPosition).withEnableFOC(true)));
                rightMotor.setControl(outputRequestWithSafeties(
                        motionMagicVoltageRequest.withPosition(currentPosition).withEnableFOC(true)));
            }
        }).withName("Arm.holdCurrentPositionCommand");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(() -> {
            resetPosition();
            initialized = true;
        }).withName("Arm.resetPositionCommand");
    }

    @Override
    public Command setOverridenSpeedCommand(final Supplier<Double> speed) {
        return runEnd(() -> setVoltage(Units.Volts.of(speed.get())), () -> setVoltage(Units.Volts.of(0.0))).withName("Arm.setOverriddenSpeedCommand");
    }

    public void stopMotor() {
        leftMotor.setControl(stopRequest);
        rightMotor.setControl(stopRequest);
    }

    @Override
    public Command coastMotorsCommand() {
        return runOnce(this::stopMotor).andThen(()-> {
            leftMotor.setNeutralMode(NeutralModeValue.Coast);
            rightMotor.setNeutralMode(NeutralModeValue.Coast);
        }).finallyDo(()->{
            leftMotor.setNeutralMode(NeutralModeValue.Brake);
            rightMotor.setNeutralMode(NeutralModeValue.Brake);
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("Arm.coastMotorsCommand");
    }

    @Override
    public Command moveToPositionCommand(Supplier<Position> goalPositionSupplier) {
        return moveToArbitraryPositionCommand(() -> Units.Rotations.of(goalPositionSupplier.get().position))
                .withName("Arm.moveToPositionCommand");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        return Commands.parallel(
                runOnce(() -> leftMotor.setControl(outputRequestWithSafeties(motionMagicVoltageRequest
                        .withPosition(goalPositionSupplier.get().in(Units.Rotations)).withEnableFOC(true)))),
                runOnce(() -> rightMotor.setControl(outputRequestWithSafeties(motionMagicVoltageRequest
                        .withPosition(goalPositionSupplier.get().in(Units.Rotations)).withEnableFOC(true)))),
                moveToCurrentGoalCommand()).withName("Arm.moveToArbitraryPositionCommand");
    }

    @Override
    public void setVoltage(Voltage voltage) {
        leftMotor.setControl(outputRequestWithSafeties(voltageRequest.withOutput(voltage.in(Units.Volts))));
        rightMotor.setControl(outputRequestWithSafeties(voltageRequest.withOutput(voltage.in(Units.Volts))));
    }
}
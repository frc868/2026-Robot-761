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
import static frc.robot.subsystems.Pivot.Constants.*;

import frc.robot.subsystems.Pivot.Constants.FEEDFORWARD;
import frc.robot.subsystems.Pivot.Constants.MM;
import frc.robot.subsystems.Pivot.Constants.MOTIONMAGIC;
import frc.robot.subsystems.Pivot.Constants.Position;
import edu.wpi.first.units.Units;

public class Pivot extends SubsystemBase implements BasePivot<Position> {

    public static final class Constants {
        public static final InvertedValue INVERTED_VALUE = InvertedValue.Clockwise_Positive;

        /**Current limit for pivot */
        public static final double CURRENT_LIMIT = 40; // TODO find good value

        /**Acceptable range for goal position (used for atGoal command) */
        public static final double GOAL_POSITION_RANGE = 0.0; // TODO find good value

        /**CAN_ID for pivot motor */
        public static final int CAN_ID = 14;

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

    private final TalonFX motor = new TalonFX(CAN_ID);
    private final TalonFXConfiguration motorConfigs = new TalonFXConfiguration();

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
    public Pivot(PositionTracker positionTracker) {
        motorConfigs.MotorOutput.Inverted = INVERTED_VALUE;
        motorConfigs.CurrentLimits.SupplyCurrentLimit = CURRENT_LIMIT;

        motorConfigs.Slot0.kS = FEEDFORWARD.kS;
        motorConfigs.Slot0.kG = FEEDFORWARD.kG;
        motorConfigs.Slot0.kV = FEEDFORWARD.kV;
        motorConfigs.Slot0.kA = FEEDFORWARD.kA;
        motorConfigs.Slot0.kP = MM.kP;
        motorConfigs.Slot0.kI = MM.kI;
        motorConfigs.Slot0.kD = MM.kD;

        motorConfigs.MotionMagic.MotionMagicCruiseVelocity = MOTIONMAGIC.CRUISE_VELOCITY;
        motorConfigs.MotionMagic.MotionMagicAcceleration = MOTIONMAGIC.ACCELERATION;
        motorConfigs.MotionMagic.MotionMagicJerk = MOTIONMAGIC.JERK;

        motor.getConfigurator().apply(motorConfigs);

        motor.setNeutralMode(NeutralModeValue.Brake);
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
        return Math.abs(getPosition().in(Units.Rotations) - motionMagicVoltageRequest.Position) < GOAL_POSITION_RANGE;
    }

    @Override
    public Angle getPosition() {        
        return Units.Rotations.of(motor.getPosition().getValueAsDouble());
    }

    @Override
    public void resetPosition() {
        motor.setPosition(Position.L1.position);
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> motor.setControl(outputRequestWithSafeties(
                motionMagicVoltageRequest.withPosition(motionMagicVoltageRequest.Position).withEnableFOC(true))))
                .until(this::atGoal).withName("Pivot.moveToCurrentGoalCommand");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> delta) {
        return moveToArbitraryPositionCommand(() -> Units.Rotations.of(getPosition().in(Units.Rotations) + delta.get().in(Units.Rotations)))
                .withName("Pivot.movePositionDeltaCommand");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> {
            Angle currentPosition = getPosition();

            if (currentPosition.in(Units.Rotations) >= Position.HARD_STOP.position) {
                motor.setControl(stopRequest);
            } else {
                motor.setControl(outputRequestWithSafeties(
                        motionMagicVoltageRequest.withPosition(currentPosition).withEnableFOC(true)));
            }
        }).withName("pivot.holdCurrentPositionCommand");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(() -> {
            resetPosition();
            initialized = true;
        }).withName("Pivot.resetPositionCommand");
    }

    @Override
    public Command setOverridenSpeedCommand(final Supplier<Double> speed) {
        return runEnd(() -> setVoltage(Units.Volts.of(speed.get())), () -> setVoltage(Units.Volts.of(0.0))).withName("Pivot.setOveriddenSpeedCommand");
    }

    @Override
    public Command coastMotorsCommand() {
        return runOnce(motor::stopMotor).andThen(()-> {
            motor.setNeutralMode(NeutralModeValue.Coast);
        }).finallyDo(()->{
            motor.setNeutralMode(NeutralModeValue.Brake);
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("Pivot.coastMotorsCommand");
    }

    @Override
    public Command moveToPositionCommand(Supplier<Position> goalPositionSupplier) {
        return moveToArbitraryPositionCommand(() -> Units.Rotations.of(goalPositionSupplier.get().position))
                .withName("Pivot.moveToPositionCommand");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        return Commands.sequence(
                runOnce(() -> motor
                        .setControl(outputRequestWithSafeties(motionMagicVoltageRequest
                                .withPosition(goalPositionSupplier.get().in(Units.Rotations)).withEnableFOC(true)))),
                moveToCurrentGoalCommand()).withName("Pivot.moveToArbitraryPositionCommand");
    }

    @Override
    public void setVoltage(Voltage voltage) {
        motor.setControl(outputRequestWithSafeties(voltageRequest.withOutput(voltage.in(Units.Volts))));
    }
}
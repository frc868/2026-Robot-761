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
import frc.robot.subsystems.Arm.Constants.ARM;
import frc.robot.subsystems.Arm.Constants.FEEDFORWARD;
import frc.robot.subsystems.Arm.Constants.LEFT_MOTOR;
import frc.robot.subsystems.Arm.Constants.MM;
import frc.robot.subsystems.Arm.Constants.MOTIONMAGIC;
import frc.robot.subsystems.Arm.Constants.POSITION;
import frc.robot.subsystems.Arm.Constants.RIGHT_MOTOR;
import edu.wpi.first.units.Units;

import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.Arm.Constants.*;

@LoggedObject
public class Arm extends SubsystemBase implements BasePivot<POSITION> {

    public static final class Constants {
        public static final class ARM {
            /** Acceptable range for goal position (used for atGoal command) */
            public static final double GOAL_POSITION_RANGE = 0.0; // TODO
            public static final double LINKAGE_RATIO = 0.0; // TODO
            public static final double GEAR_RATIO = 23.0;

        }

        public static final class LEFT_MOTOR {
            public static final InvertedValue INVERTED_VALUE = InvertedValue.Clockwise_Positive;
            public static final int CAN_ID = 10;
            public static final double CURRENT_LIMIT = 40;
        }

        public static final class RIGHT_MOTOR {
            public static final InvertedValue INVERTED_VALUE = InvertedValue.CounterClockwise_Positive;
            public static final int CAN_ID = 11;
            public static final double CURRENT_LIMIT = 40;
        }

        public static enum POSITION {
            STOW(0.0),
            MIDDLE(7.5),
            DEPLOY(15);

            public final Angle value;

            private POSITION(final double degrees) {
                this.value = Units.Degrees.of(degrees);
            }
        }

        public static final class FEEDFORWARD {
            public static final double kG = 0;
            public static final double kS = 0;
            public static final double kV = 0;
            public static final double kA = 0;
        }

        public static final class MM {
            public static final double kP = 0;
            public static final double kI = 0;
            public static final double kD = 0;
        }

        public static final class MOTIONMAGIC { // TODO
            public static final double CRUISE_VELOCITY = 15;
            public static final double ACCELERATION = 5;
            public static final double JERK = 1;
        }
    }

    @Log
    private final TalonFX leftMotor = new TalonFX(LEFT_MOTOR.CAN_ID, "canivore");
    @Log
    private final TalonFX rightMotor = new TalonFX(RIGHT_MOTOR.CAN_ID, "canivore");

    private final TalonFXConfiguration leftMotorConfigs = new TalonFXConfiguration();
    private final TalonFXConfiguration rightMotorConfigs = new TalonFXConfiguration();

    /**
     * Request object for motor voltage according to Motion Magic motion profile.
     */
    private final MotionMagicVoltage motionMagicVoltageRequest = new MotionMagicVoltage(POSITION.STOW.value);
    /** Request object for setting elevator motors' voltage directly. */
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    /** Request object for stopping the motor. */
    private final NeutralOut stopRequest = new NeutralOut();

    /**
     * Tracks whether the pivot has been initialized (for example, if position has
     * been reset).
     */
    private boolean initialized = false;
    private Angle goalPosition = POSITION.STOW.value;

    public Arm() {
        // TODO the bus
        leftMotor.getClosedLoopReference().setUpdateFrequency(50);
        leftMotor.getClosedLoopReferenceSlope().setUpdateFrequency(50);
        rightMotor.getClosedLoopReference().setUpdateFrequency(50);
        rightMotor.getClosedLoopReferenceSlope().setUpdateFrequency(50);

        SignalManager.register("canivore", leftMotor.getPosition(), leftMotor.getVelocity(),
                leftMotor.getAcceleration(), leftMotor.getMotorVoltage());
        SignalManager.register("canivore", rightMotor.getPosition(), rightMotor.getVelocity(),
                rightMotor.getAcceleration(), rightMotor.getMotorVoltage());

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

        leftMotorConfigs.Feedback.SensorToMechanismRatio = (ARM.GEAR_RATIO * ARM.LINKAGE_RATIO) * 360;
        rightMotorConfigs.Feedback.SensorToMechanismRatio = (ARM.GEAR_RATIO * ARM.LINKAGE_RATIO) * 360;

        leftMotor.getConfigurator().apply(leftMotorConfigs);
        rightMotor.getConfigurator().apply(rightMotorConfigs);

        leftMotor.setNeutralMode(NeutralModeValue.Brake);
        rightMotor.setNeutralMode(NeutralModeValue.Brake);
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
        return Math
                .abs(getPosition().in(Units.Degrees) - motionMagicVoltageRequest.Position) < ARM.GOAL_POSITION_RANGE;
    }

    @Override
    public Angle getPosition() {
        Units.Degrees.of(leftMotor.getPosition().getValueAsDouble());
        Units.Degrees.of(rightMotor.getPosition().getValueAsDouble());
        return Units.Degrees
                .of((leftMotor.getPosition().getValueAsDouble() + rightMotor.getPosition().getValueAsDouble()) / 2);
    }

    @Override
    public void resetPosition() {
        leftMotor.setPosition(POSITION.STOW.value);
        rightMotor.setPosition(POSITION.STOW.value);
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> leftMotor.setControl(outputRequestWithSafeties(
                motionMagicVoltageRequest.withPosition(motionMagicVoltageRequest.Position).withEnableFOC(true))))
                .until(this::atGoal).withName("Arm.moveToCurrentGoalCommand");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> delta) {
        return moveToArbitraryPositionCommand(
                () -> Units.Degrees.of(getPosition().in(Units.Degrees) + delta.get().in(Units.Degrees)))
                .withName("Arm.movePositionDeltaCommand");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> {
            Angle currentPosition = getPosition();

            if (currentPosition.in(Units.Degrees) >= POSITION.STOW.value.in(Units.Degrees)) {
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

    public Command setVoltageCommand(Supplier<Voltage> voltageSupplier) {
        return startEnd(() -> {
            leftMotor.setVoltage(voltageSupplier.get().in(Volts));
            rightMotor.setVoltage(voltageSupplier.get().in(Volts));

        }, () -> {
            leftMotor.stopMotor();
            rightMotor.stopMotor();
        }).withName("Intake.setVoltageCommand");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(Units.Volts.of(speed.get() * 12)),
                () -> setVoltage(Units.Volts.of(0.0)))
                .withName("Arm.setOverriddenSpeedCommand");
    }

    public void stopMotor() {
        leftMotor.setControl(stopRequest);
        rightMotor.setControl(stopRequest);
    }

    @Override
    public Command coastMotorsCommand() {
        return runOnce(this::stopMotor).andThen(() -> {
            leftMotor.setNeutralMode(NeutralModeValue.Coast);
            rightMotor.setNeutralMode(NeutralModeValue.Coast);
        }).finallyDo(() -> {
            leftMotor.setNeutralMode(NeutralModeValue.Brake);
            rightMotor.setNeutralMode(NeutralModeValue.Brake);
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("Arm.coastMotorsCommand");
    }

    @Override
    public Command moveToPositionCommand(Supplier<POSITION> goalPositionSupplier) {
        return moveToArbitraryPositionCommand(() -> goalPositionSupplier.get().value)
                .withName("Arm.moveToPositionCommand");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        return runOnce(() -> {
            goalPosition = goalPositionSupplier.get();
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("shooterHood.moveToArbitraryPosition");
    }

    @Override
    public void setVoltage(Voltage voltage) {
        leftMotor.setControl(outputRequestWithSafeties(voltageRequest.withOutput(voltage.in(Units.Volts))));
        rightMotor.setControl(outputRequestWithSafeties(voltageRequest.withOutput(voltage.in(Units.Volts))));
    }

}
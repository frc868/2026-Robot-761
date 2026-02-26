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
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Pivot.Constants.FEEDFORWARD;
import frc.robot.subsystems.Pivot.Constants.MM;
import frc.robot.subsystems.Pivot.Constants.MOTIONMAGIC;
import frc.robot.subsystems.Pivot.Constants.Position;

import static frc.robot.subsystems.Pivot.Constants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Units;

@LoggedObject
public class Pivot extends SubsystemBase implements BasePivot<Position> {

    public static final class Constants {
        public static final InvertedValue INVERTED_VALUE = InvertedValue.CounterClockwise_Positive;
        public static final double CURRENT_LIMIT = 40;
        public static final double GOAL_POSITION_RANGE = 15;
        public static final int CAN_ID = 14;

        public static final double GEAR_RATIO = 20.0;
        public static final double LINKAGE_OFFSET = 0; // TODO

        /** Enum for pivot positions */
        public static enum Position {
            HARD_STOP(0.0),
            MAX(15);

            public final Angle value;

            private Position(final double degrees) {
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

        public static final class MOTIONMAGIC {
            public static final double CRUISE_VELOCITY = 5;
            public static final double ACCELERATION = 2.5;
            public static final double JERK = 1;
        }
    }

    @Log
    private final TalonFX motor = new TalonFX(CAN_ID);
    private final TalonFXConfiguration motorConfigs = new TalonFXConfiguration();

    /**
     * Request object for motor voltage according to Motion Magic motion profile.
     */
    private final MotionMagicVoltage motionMagicVoltageRequest = new MotionMagicVoltage(Position.HARD_STOP.value);
    /** Request object for setting elevator motors' voltage directly. */
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true); // TODO find good value
    /** Request object for stopping the motor. */
    private final NeutralOut stopRequest = new NeutralOut();

    /**
     * Tracks whether the pivot has been initialized (for example, if position has
     * been reset).
     */
    private boolean initialized = false;

    /** Method for applying configs to pivot motor */
    public Pivot() {
        motor.getClosedLoopReference().setUpdateFrequency(50);
        motor.getClosedLoopReferenceSlope().setUpdateFrequency(50);

        SignalManager.register("motor pivot.java can bus", motor.getPosition(), motor.getVelocity(),
                motor.getAcceleration(), motor.getMotorVoltage());
        motorConfigs.MotorOutput.Inverted = INVERTED_VALUE;
        motorConfigs.CurrentLimits.SupplyCurrentLimit = CURRENT_LIMIT;

        motorConfigs.Slot0.kS = FEEDFORWARD.kS;
        motorConfigs.Slot0.kG = FEEDFORWARD.kG;
        motorConfigs.Slot0.kV = FEEDFORWARD.kV;
        motorConfigs.Slot0.kA = FEEDFORWARD.kA;
        motorConfigs.Slot0.kP = MM.kP;
        motorConfigs.Slot0.kI = MM.kI;
        motorConfigs.Slot0.kD = MM.kD;
        // the 360 makes 1 mechanism unit 1 degree
        motorConfigs.Feedback.SensorToMechanismRatio = (GEAR_RATIO) * 360;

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
        return Math.abs(getPosition().in(Units.Degrees) - motionMagicVoltageRequest.Position) < GOAL_POSITION_RANGE;
    }

    @Override
    public Angle getPosition() {
        return Units.Degrees.of(motor.getPosition().getValueAsDouble());
    }

    @Override
    public void resetPosition() {
        motor.setPosition(Position.HARD_STOP.value);
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> motor.setControl(outputRequestWithSafeties(
                motionMagicVoltageRequest.withPosition(motionMagicVoltageRequest.Position).withEnableFOC(true))))
                .until(this::atGoal).withName("Pivot.moveToCurrentGoalCommand");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> delta) {
        return moveToArbitraryPositionCommand(
                () -> Units.Degrees.of(getPosition().in(Units.Degrees) + delta.get().in(Units.Degrees)))
                .withName("Pivot.movePositionDeltaCommand");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> {
            Angle currentPosition = getPosition();

            if (currentPosition.in(Units.Degrees) >= (Position.HARD_STOP.value).in(Units.Degrees)) {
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
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> motor.setVoltage(2.0 * speed.get()), () -> motor.setVoltage(0))
                .withName("shooterHood.setOverriddenSpeed");
    }

    @Override
    public Command coastMotorsCommand() {
        return runOnce(motor::stopMotor).andThen(() -> {
            motor.setNeutralMode(NeutralModeValue.Coast);
        }).finallyDo(() -> {
            motor.setNeutralMode(NeutralModeValue.Brake);
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("Pivot.coastMotorsCommand");
    }

    @Override
    public Command moveToPositionCommand(Supplier<Position> goalPositionSupplier) {

        return moveToArbitraryPositionCommand(() -> goalPositionSupplier.get().value)
                .withName("Pivot.moveToPositionCommand");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {

        Supplier<Angle> adjustedGoalPositionSupplier = () -> convertLaunchToMotor(goalPositionSupplier.get());

        return Commands.sequence(
                runOnce(() -> motor.setControl(
                        outputRequestWithSafeties(motionMagicVoltageRequest.withPosition(
                                adjustedGoalPositionSupplier.get().in(Units.Rotations))
                                .withEnableFOC(true)))),
                moveToCurrentGoalCommand()).withName("Pivot.moveToArbitraryPositionCommand");
    }

    @Override
    public void setVoltage(Voltage voltage) {
        motor.setControl(outputRequestWithSafeties(voltageRequest.withOutput(voltage.in(Units.Volts))));
    }

    public Command setVoltageCommand(Voltage voltage) {
        return startEnd(() -> {
            System.out.println("Running rollers");
            motor.setControl(voltageRequest.withOutput(voltage));
        }, () -> {
            motor.stopMotor();
        }).withName("Pivot.setVoltageCommand");
    }

    // public Angle adjustPosition(Angle angle) {
    // double a = angle.in(Units.Degrees);
    // a = a * 2.5;

    // double adjustedAngle = a.in(Units.Degrees);

    // return adjustedAngle;
    // }

    // Functions to convert between the angle of tha launcher and
    // the angle of its motor based on the linkage (and vise-versa)
    public Angle convertLaunchToMotor(Angle angle) {
        double a = angle.in(Units.Radians);
        // Magic numbers to fit this sinusoidal function to the linkage
        double interior = (a - LINKAGE_OFFSET - 1.18445) / 0.442743;

        // Makes sure that the asin doesn't cause an error
        interior = MathUtil.clamp(interior, -1, 1);
        Angle motorAngle = Units.Radians.of(Math.asin(interior) / 1.097268);

        return motorAngle;
    }

    public Angle convertMotorToLaunch(Angle angle) {
        double a = angle.in(Units.Radians);
        // Fits to the domain of the inverse function
        // (this isn't really nessacary but i'd recommend keeping it)
        a = MathUtil.clamp(a, -1.431, 1.431);

        // Again this is a cool magic number sinusoidal function for the linkage
        double calculatedA = 0.442743 * Math.sin(1.097268 * a) + 1.18445 + LINKAGE_OFFSET;
        Angle pivotAngle = Units.Radians.of(calculatedA);

        return pivotAngle;
    }

}
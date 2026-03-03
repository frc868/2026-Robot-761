package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Units;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import java.util.function.Supplier;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.techhounds.houndutil.houndlib.EqualsUtil;
import com.techhounds.houndutil.houndlib.Utils;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.wpilibj2.command.Commands;

import edu.wpi.first.units.measure.Distance;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.AutoClimber.Constants.*;

@LoggedObject
public class AutoClimber extends SubsystemBase implements BaseLinearMechanism<Position> {

    public static final class Constants {

        public static final int CAN_ID = 17;
        public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;

        public static final Distance TOLERANCE = Units.Meters.of(0.01);

        public static final double CURRENT_LIMIT = 40.0;

        public static final double kS = 0.0;
        public static final double kG = 74.88;
        public static final double kV = 0.0;
        public static final double kA = 0.02;
        public static final double kP = 0.0;
        public static final double kI = 0.0;
        public static final double kD = 0.0;
        public static final double MAX_VELOCITY = 1.0;
        public static final double MAX_ACCELERATION = 1.0;

        public static final double ACCELERATION = 0.2;
        public static final double VELOCITY = 0.5;
        public static final double JERK = 0.2;

        /**
         * a higher number means it goes up farther for less spin
         */
        public static final double GEAR_RATIO = 60.0;
        // Inches is 1.25, inchestometers is being bad
        public static final Distance SPOOL_DIAMETER = Units.Inches.of(1.25);
        public static final Distance SPOOL_CIRCUMFERENCE = Units.Inches.of(SPOOL_DIAMETER.in(Units.Inches) * Math.PI);

        public static enum Position { // TODO
            STOW(Units.Meters.of(0.0)),
            BOTTOM(Units.Meters.of(0.0)),
            UNDERBAR(Units.Meters.of(0.0)),
            HOLDCLIMB(Units.Meters.of(0.15)),
            MIN(Units.Meters.of(0.0)),
            MAX(Units.Meters.of(0.22225));


            public final Distance meters;

            private Position(Distance position) {
                this.meters = position;
            }
        }
    }

    private final StatusSignal<Angle> positionSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    private final StatusSignal<Voltage> voltageSignal;

    @Log
    private final TalonFX motor = new TalonFX(CAN_ID, "canivore");

    private final TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
    private final NeutralOut stopRequest = new NeutralOut();

    private boolean initialized = false;
    @Log
    private Distance goalPosition = Position.STOW.meters;

    public AutoClimber() {
        motor.getClosedLoopReference().setUpdateFrequency(50);
        motor.getClosedLoopReferenceSlope().setUpdateFrequency(50);

        SignalManager.register("canivore", motor.getPosition(), motor.getVelocity(),
                motor.getAcceleration(), motor.getMotorVoltage());

        motorConfig.MotorOutput.withInverted(INVERTED).withNeutralMode(NeutralModeValue.Brake);
        motorConfig.CurrentLimits.withStatorCurrentLimit(CURRENT_LIMIT)
                .withStatorCurrentLimitEnable(true);

        motorConfig.Slot0.kS = kS;
        motorConfig.Slot0.kG = kG;
        motorConfig.Slot0.kV = kV;
        motorConfig.Slot0.kA = kA;
        motorConfig.Slot0.kP = kP;
        motorConfig.Slot0.kI = kI;
        motorConfig.Slot0.kD = kD;
        motorConfig.Slot0.GravityType = GravityTypeValue.Elevator_Static;
        motorConfig.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

        motorConfig.Feedback.SensorToMechanismRatio = SPOOL_CIRCUMFERENCE.in(Units.Inches) / GEAR_RATIO;

        motorConfig.MotionMagic.MotionMagicCruiseVelocity = MAX_VELOCITY;
        motorConfig.MotionMagic.MotionMagicAcceleration = MAX_ACCELERATION;

        motor.getConfigurator().apply(motorConfig);

        positionSignal = motor.getPosition();
        velocitySignal = motor.getVelocity();
        accelerationSignal = motor.getAcceleration();
        voltageSignal = motor.getMotorVoltage();

    }

    /** Safety check for running commands */
    public ControlRequest outputRequestWithSafeties(ControlRequest controlRequest) {
        if (!initialized) {
            return stopRequest;
        }
        return controlRequest;
    }

    @Override // TODO FIX
    public Distance getPosition() {
        return Meters.of(positionSignal.getValue().in(Rotations) * SPOOL_CIRCUMFERENCE.in(Meters));
    }

    @Override
    public void resetPosition() {
        motor.setPosition((0));
    }

    @Override
    public void setVoltage(Voltage voltage) {
        motor.setControl(
                voltageRequest.withOutput(Utils.applySoftStops(Volts.of(MathUtil.clamp(voltage.in(Volts), -12, 12)),
                        getPosition(), Position.STOW.meters, Position.MAX.meters)));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            motor.setControl(positionRequest
                    .withPosition(Utils.applySoftStops(goalPosition, Position.STOW.meters, Position.MAX.meters)));
        }).withName("shooterHood.moveToCurrentGoal");
    }

    @Override
    public Command moveToPositionCommand(Supplier<Position> goalPositionSupplier) {
        return runOnce(() -> {
            goalPosition = goalPositionSupplier.get().meters;
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("intake.moveToPosition");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier) {
        return runOnce(() -> {
            goalPosition = goalPositionSupplier.get();
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("shooterHood.moveToArbitraryPosition");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta) {
        return moveToArbitraryPositionCommand(() -> goalPosition.plus(delta.get()))
                .withName("shooterHood.moveToPositionDelta");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> {
            goalPosition = getPosition();
        }).andThen(moveToCurrentGoalCommand()).withName("shooterHood.holdCurrentPosition");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(this::resetPosition).withName("shooterHood.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(
                () -> setVoltage(Volts.of(speed.get() * 12.0)),
                () -> setVoltage(Volts.of(0))).withName("pivot.setOverridenSpeed");
    }

    /**
     * A method to return whether the hood is at its target position
     * 
     * @return true if yes, false otherwise
     */
    @Log
    public boolean atGoal() {
        return EqualsUtil.epsilonEquals(getPosition(), goalPosition, TOLERANCE);
    }

    @Override
    public Command coastMotorsCommand() {
        return runEnd(() -> {
            motor.stopMotor();
            motor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            motor.setNeutralMode(NeutralModeValue.Brake);

            goalPosition = getPosition();
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("shooterHood.coastMotors");
    }

    /**
     * Command that moves the climber up to the level height and back to middle
     * position.
     * Repeats the specified number of times.
     * 
     * @return the command
     */
    public Command repeattoMaxAndBackCommand(int times) { // Repeats toMaxAndBack the specified number of climb levels
        final int[] counter = { 0 };
        return Commands.sequence(
                moveToPositionCommand(() -> Position.MAX), // Moving to top
                                                                   // position
                moveToPositionCommand(() -> Position.MIN) // return to bottom
                                                                     // (starting)
                                                                     // position
        ).repeatedly().until(() -> counter[0]++ == times)
                .withName("elevator.toMaxAndBack");
    }

    public Command declimbCommad() {
        return Commands.sequence(
                moveToPositionCommand(() -> Position.MAX),
                moveToPositionCommand(() -> Position.MIN))
                .withName("AutoClimber.declimbCommand");
    }
}

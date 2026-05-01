package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;

import static frc.robot.subsystems.Pivot.Constants.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.EqualsUtil;
import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;
import com.techhounds.houndutil.houndlog.loggers.TunableDouble;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Pivot.Constants.Position;

@LoggedObject
public class Pivot extends SubsystemBase implements BasePivot<Position> {

    public static final class Constants {
        public static final InvertedValue INVERTED_VALUE = InvertedValue.CounterClockwise_Positive;
        public static final double CURRENT_LIMIT = 40;
        public static final int CAN_ID = 14;

        public static final double GEAR_RATIO = 20.0;
        public static final double LINKAGE_OFFSET = 6.5; // TODO
        public static final Angle UNITS_LINKAGE_OFFSET = Units.Degrees.of(LINKAGE_OFFSET);

        public static final Angle TOLERANCE = Units.Degrees.of(0.1);

        public static final Angle ACTUAL_ANGLE_MIN = Units.Degrees.of(64.75);
        public static final Angle ACTUAL_ANGLE_MAX = Units.Degrees.of(87);

        public static final AngularVelocity MAX_VELOCITY = RadiansPerSecond.of(6);
        public static final AngularAcceleration MAX_ACCELERATION = RadiansPerSecondPerSecond.of(12);

        /** Enum for pivot positions */
        public static enum Position {
            MIN(64.75 - 90),
            MAX(87 - 90);

            public final Angle value;

            private Position(final double degrees) {
                this.value = Units.Degrees.of(degrees);
            }
        }

        public static final double kG = 0; // 1.35 original
        public static final double kS = 0.55;
        public static final double kV = 4.75;
        public static final double kA = 0.22;

        public static final double kP = 40; //TODO lower kp old 50
        public static final double kI = 0;
        public static final double kD = 0;

        public static final double CRUISE_VELOCITY = 5;
        public static final double ACCELERATION = 2.5;

        public static final InterpolatingTreeMap<Distance, Angle> DISTANCE_TO_ANGLE = new InterpolatingTreeMap<>(
                (a, b, query) -> Utils.inverseInterpolate(a.in(Meters), b.in(Meters), query.in(Meters)),
                (a, b, t) -> Degrees.of(Utils.interpolate(a.in(Degrees), b.in(Degrees), t)));
        static {
                        DISTANCE_TO_ANGLE.put(Meters.of(1.20), Degrees.of(-10));

            DISTANCE_TO_ANGLE.put(Meters.of(1.39), Degrees.of(-12.5));
            DISTANCE_TO_ANGLE.put(Meters.of(1.62), Degrees.of(-13));
            DISTANCE_TO_ANGLE.put(Meters.of(1.83), Degrees.of(-13));
            DISTANCE_TO_ANGLE.put(Meters.of(2.15), Degrees.of(-13));
            DISTANCE_TO_ANGLE.put(Meters.of(2.69), Degrees.of(-15));
            DISTANCE_TO_ANGLE.put(Meters.of(2.88), Degrees.of(-18));
            DISTANCE_TO_ANGLE.put(Meters.of(3.25), Degrees.of(-20));
            DISTANCE_TO_ANGLE.put(Meters.of(3.52), Degrees.of(-20));
            DISTANCE_TO_ANGLE.put(Meters.of(3.75), Degrees.of(-20));
            DISTANCE_TO_ANGLE.put(Meters.of(4.02), Degrees.of(-21));
            DISTANCE_TO_ANGLE.put(Meters.of(4.31), Degrees.of(-21));
            DISTANCE_TO_ANGLE.put(Meters.of(4.49), Degrees.of(-22));
            DISTANCE_TO_ANGLE.put(Meters.of(4.76), Degrees.of(-23));
            DISTANCE_TO_ANGLE.put(Meters.of(5.12), Degrees.of(-25));

            //            DISTANCE_TO_ANGLE.put(Meters.of(1.2), Degrees.of(-5));
            // DISTANCE_TO_ANGLE.put(Meters.of(1.39), Degrees.of(-5));
            // DISTANCE_TO_ANGLE.put(Meters.of(1.62), Degrees.of(-10));
            // DISTANCE_TO_ANGLE.put(Meters.of(1.83), Degrees.of(-15));
            // DISTANCE_TO_ANGLE.put(Meters.of(2.15), Degrees.of(-17));
            // DISTANCE_TO_ANGLE.put(Meters.of(2.69), Degrees.of(-18));
            // DISTANCE_TO_ANGLE.put(Meters.of(2.95), Degrees.of(-20));
            // DISTANCE_TO_ANGLE.put(Meters.of(3.23), Degrees.of(-20));
            // DISTANCE_TO_ANGLE.put(Meters.of(3.46), Degrees.of(-20));
            // DISTANCE_TO_ANGLE.put(Meters.of(3.59), Degrees.of(-21));
            // DISTANCE_TO_ANGLE.put(Meters.of(3.82), Degrees.of(-21));
            // DISTANCE_TO_ANGLE.put(Meters.of(4.17), Degrees.of(-22));
            // DISTANCE_TO_ANGLE.put(Meters.of(4.65), Degrees.of(-24));
            // DISTANCE_TO_ANGLE.put(Meters.of(5.12), Degrees.of(-25));

        }
    }

    public static TunableDouble pivotTestingAngleDegrees = new TunableDouble(
            "pivotTestingAngleDegrees",
            Pivot.Constants.Position.MIN.value.in(Degrees));

    @Log
    private final TalonFX motor = new TalonFX(CAN_ID, "canivore");
    private final TalonFXConfiguration motorConfigs = new TalonFXConfiguration();

    /**
     * Tracks whether the pivot has been initialized (for example, if position has
     * been reset).
     */

    private boolean initialized = false;
    @Log
    private Angle goalPosition = Position.MIN.value;
    @Log
    private Angle motorPosition;
    @Log
    private Angle linkagePosition;

    private final StatusSignal<Angle> positionSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    private final StatusSignal<Voltage> voltageSignal;

    /**
     * Request object for motor voltage according to Motion Magic motion profile.
     */
    private final DynamicMotionMagicVoltage positionRequest = new DynamicMotionMagicVoltage(goalPosition, MAX_VELOCITY,
            Constants.MAX_ACCELERATION).withEnableFOC(true).withUseTimesync(false);
    /** Request object for setting elevator motors' voltage directly. */
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true); // TODO find good value
    /** Request object for stopping the motor. */
    private final NeutralOut stopRequest = new NeutralOut();

    /** Method for applying configs to pivot motor */
    public Pivot(Music music) {

        motorConfigs.MotorOutput.Inverted = INVERTED_VALUE;
        motorConfigs.CurrentLimits.SupplyCurrentLimit = CURRENT_LIMIT;

        motorConfigs.Slot0.kS = kS;
        motorConfigs.Slot0.kG = kG;
        motorConfigs.Slot0.kV = kV;
        motorConfigs.Slot0.kA = kA;
        motorConfigs.Slot0.kP = kP;
        motorConfigs.Slot0.kI = kI;
        motorConfigs.Slot0.kD = kD;
        motorConfigs.Slot0.GravityType = GravityTypeValue.Arm_Cosine;

        // the 360 makes 1 mechanism unit 1 degree
        motorConfigs.Feedback.SensorToMechanismRatio = (GEAR_RATIO);
        motorConfigs.MotionMagic.MotionMagicCruiseVelocity = CRUISE_VELOCITY;
        motorConfigs.MotionMagic.MotionMagicAcceleration = ACCELERATION;

        motor.getConfigurator().apply(motorConfigs);

        motor.setNeutralMode(NeutralModeValue.Brake);

        positionSignal = motor.getPosition();
        velocitySignal = motor.getVelocity();
        accelerationSignal = motor.getAcceleration();
        voltageSignal = motor.getMotorVoltage();

        SignalManager.register("canivore", positionSignal, velocitySignal,
                accelerationSignal, voltageSignal);

        // setDefaultCommand(moveToCurrentGoalCommand());

        music.addInstrument(motor, 7);

    }

    @Override
    public void periodic() {
        pivotTestingAngleDegrees.get();
    }

    /** Safety check for running commands */
    public ControlRequest outputRequestWithSafeties(ControlRequest controlRequest) {
        if (!initialized) {
            return stopRequest;
        }
        return controlRequest;
    }

    @Override
    @Log
    public Angle getPosition() {
        return (positionSignal.getValue());
    }

    @Log
    public Angle getLinkagePosition() {
        return convertMotorToLinkage(positionSignal.getValue());
    }

    @Log
    public Angle getLinkageGoalPosition() {
        return convertMotorToLinkage(goalPosition);
    }

    @Override
    public void resetPosition() {
        motor.setPosition((convertLinkageToMotor(Position.MIN.value)));
        initialized=true;
    }

    @Override
    public void setVoltage(Voltage voltage) {
        double clamped = MathUtil.clamp(voltage.in(Volts), -12, 12);
        motor.setControl(
                voltageRequest.withOutput(Volts.of(clamped)));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {

            motor.setControl(positionRequest
                    .withPosition(convertLinkageToMotor(goalPosition)));
        }).withName("pivot.moveToCurrentGoal");
    }

    @Override
    public Command moveToPositionCommand(Supplier<Position> goalPositionSupplier) {
        return runOnce(() -> {
            goalPosition = goalPositionSupplier.get().value;
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("pivot.moveToPosition");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        return Commands.run(() -> {
            goalPosition = goalPositionSupplier.get();
        }).alongWith(moveToCurrentGoalCommand()).withName("pivot.moveToArbitraryPosition");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> delta) {
        return moveToArbitraryPositionCommand(() -> goalPosition.plus(delta.get()))
                .withName("pivot.moveToPositionDelta");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> {
            goalPosition = getPosition();
        }).andThen(moveToCurrentGoalCommand()).withName("pivot.holdCurrentPosition");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(this::resetPosition).withName("pivot.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(Volts.of(speed.get() * 12.0)),
                () -> motor.stopMotor());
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
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("pivot.coastMotors");
    }

    // Functions to convert between the angle of tha launcher and
    // the angle of its motor based on the linkage (and vise-versa)
    public Angle convertLinkageToMotor(Angle angle) {
        double a = angle.in(Units.Degrees);

        double calculatedAngle = 0.0319349 * (Math.pow(a, 2)) + 2.71651 * a - 0.421524;
        Angle motorAngle = Units.Degrees.of(calculatedAngle);

        return motorAngle;
    }

    public Angle convertMotorToLinkage(Angle angle) {
        double a = angle.in(Units.Degrees);

        double calculatedAngle = -42.53199 + Math.sqrt(31.31370 * a + 1822.17006);
        Angle pivotAngle = Units.Degrees.of(calculatedAngle);

        return pivotAngle;
    }

    /**
     * A method to return whether the turret has been zeroed
     * 
     * @return true if yes, false otherwise
     */
    public boolean getInitialized() {
        return initialized;
    }

}
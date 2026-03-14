package frc.robot.subsystems;

import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.Arm.Constants.CRUISE_VELOCITY;
import static frc.robot.subsystems.Arm.Constants.LINKAGE_OFFSET;
import static frc.robot.subsystems.Feeder.Constants.MAX_ACCELERATION;
import static frc.robot.subsystems.Pivot.Constants.CAN_ID;
import static frc.robot.subsystems.Pivot.Constants.CURRENT_LIMIT;
import static frc.robot.subsystems.Pivot.Constants.GEAR_RATIO;
import static frc.robot.subsystems.Pivot.Constants.INVERTED_VALUE;
import static frc.robot.subsystems.Pivot.Constants.LINKAGE_OFFSET;
import static frc.robot.subsystems.Pivot.Constants.MAX_ACCELERATION;
import static frc.robot.subsystems.Pivot.Constants.MAX_VELOCITY;
import static frc.robot.subsystems.Pivot.Constants.TOLERANCE;
import static frc.robot.subsystems.Pivot.Constants.UNITS_LINKAGE_OFFSET;

import java.util.function.Supplier;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndauto.AutoManager;
import com.techhounds.houndutil.houndlib.EqualsUtil;
import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Pivot.Constants.FEEDFORWARD;
import frc.robot.subsystems.Pivot.Constants.MM;
import frc.robot.subsystems.Pivot.Constants.MOTIONMAGIC;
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
            MIN(64.75), // 64.75 actual
            MAX(87); // 87 actual
            // MIN(0),
            // MAX(87 - 64.75);

            public final Angle value;

            private Position(final double degrees) {
                this.value = Units.Degrees.of(degrees);
            }
        }

        public static final class FEEDFORWARD {
            public static final double kG = 0; // 1.35 original
            public static final double kS = 0.55;
            public static final double kV = 7;
            public static final double kA = 0.22;
        }

        public static final class MM {
            public static final double kP = 100;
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
    private final TalonFX motor = new TalonFX(CAN_ID, "canivore");
    private final TalonFXConfiguration motorConfigs = new TalonFXConfiguration();

    /**
     * Tracks whether the pivot has been initialized (for example, if position has
     * been reset).
     */

    private boolean initialized = false;
    @Log
    private Angle goalPosition = Position.MIN.value;

    private final StatusSignal<Angle> positionSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    private final StatusSignal<Voltage> voltageSignal;

    /**
     * Request object for motor voltage according to Motion Magic motion profile.
     */
    private final MotionMagicVoltage motionMagicVoltageRequest = new MotionMagicVoltage(Position.MIN.value);
    private final DynamicMotionMagicVoltage positionRequest = new DynamicMotionMagicVoltage(goalPosition, MAX_VELOCITY,
            Constants.MAX_ACCELERATION).withEnableFOC(true).withUseTimesync(false);
    /** Request object for setting elevator motors' voltage directly. */
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true); // TODO find good value
    /** Request object for stopping the motor. */
    private final NeutralOut stopRequest = new NeutralOut();

    /** Method for applying configs to pivot motor */
    public Pivot() {
        motor.getClosedLoopReference().setUpdateFrequency(50);

        motorConfigs.MotorOutput.Inverted = INVERTED_VALUE;
        motorConfigs.CurrentLimits.SupplyCurrentLimit = CURRENT_LIMIT;

        motorConfigs.Slot0.kS = FEEDFORWARD.kS;
        motorConfigs.Slot0.kG = FEEDFORWARD.kG;
        motorConfigs.Slot0.kV = FEEDFORWARD.kV;
        motorConfigs.Slot0.kA = FEEDFORWARD.kA;
        motorConfigs.Slot0.kP = MM.kP;
        motorConfigs.Slot0.kI = MM.kI;
        motorConfigs.Slot0.kD = MM.kD;
        motorConfigs.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
        motorConfigs.Slot0.GravityArmPositionOffset = 0.1389;
        // the 360 makes 1 mechanism unit 1 degree
        motorConfigs.Feedback.SensorToMechanismRatio = (GEAR_RATIO);
        motorConfigs.MotionMagic.MotionMagicCruiseVelocity = MOTIONMAGIC.CRUISE_VELOCITY;
        motorConfigs.MotionMagic.MotionMagicAcceleration = MOTIONMAGIC.ACCELERATION;
        motorConfigs.MotionMagic.MotionMagicJerk = MOTIONMAGIC.JERK;

        motor.getConfigurator().apply(motorConfigs);

        motor.setNeutralMode(NeutralModeValue.Brake);

        positionSignal = motor.getPosition();
        velocitySignal = motor.getVelocity();
        accelerationSignal = motor.getAcceleration();
        voltageSignal = motor.getMotorVoltage();

        SignalManager.register("canivore", positionSignal, velocitySignal,
                accelerationSignal, voltageSignal);
    }

    /** Safety check for running commands */
    public ControlRequest outputRequestWithSafeties(ControlRequest controlRequest) {
        if (!initialized) {
            return stopRequest;
        }
        return controlRequest;
    }

    @Override
    public Angle getPosition() {
        return positionSignal.getValue();
    }

    @Override
    public void resetPosition() {
        motor.setPosition((Position.MIN.value));
    }

    @Override
    public void setVoltage(Voltage voltage) {
        motor.setControl(
                voltageRequest.withOutput(Utils.applySoftStops(Volts.of(MathUtil.clamp(voltage.in(Volts), -12, 12)),
                        getPosition(), Position.MIN.value, Position.MAX.value)));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            motor.setControl(
                    positionRequest
                            .withPosition(Utils.applySoftStops(goalPosition, Position.MIN.value, Position.MAX.value)));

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
        return runOnce(() -> {
            System.out.println(goalPositionSupplier.get().in(Units.Degrees) + "pivot.java");
            goalPosition = goalPositionSupplier.get();
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("pivot.moveToArbitraryPosition");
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
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("pivot.coastMotors");
    }

    // Functions to convert between the angle of tha launcher and
    // the angle of its motor based on the linkage (and vise-versa)
    public Angle convertLaunchToMotor(Angle angle) {
        double a = angle.in(Units.Radians);
        // Magic numbers to fit this sinusoidal function to the linkage

        // return 0.0331275 * x * x - 3.01911 * x + 56.98809;
        double calculatedAngle = -0.0331275 * (Math.pow(a, 2)) + 3.01911 * a + 56.98809;
        Angle motorAngle = Units.Degrees.of(calculatedAngle);

        return motorAngle;
    }

    public Angle convertMotorToLaunch(Angle angle) {
        double a = angle.in(Units.Degrees);
        // Fits to the domain of the inverse function
        // (this isn't really nessacary but i'd recommend keeping it)

        // Again this is a cool magic number sinusoidal function for the linkage
        // y=-0.00389173x^{2}+0.662823x+64.82714
        double calculatedAngle = -0.00389173 * (Math.pow(a, 2)) + 0.662823 * a + 64.82714;
        Angle pivotAngle = Units.Degrees.of(calculatedAngle);

        return pivotAngle;
    }

    public Command changeGainCommand(double increment) {
        return runOnce(() -> {
            motorConfigs.Slot0.kV += increment;
            System.out.println(motorConfigs.Slot0.kV);
        });
    }

    @Log
    double kV = 0.0;

    // public void periodic() {
    //     // kV = motorConfigs.Slot0.kV;
    //                 System.out.println(motorConfigs.Slot0.kV);

    // }
}
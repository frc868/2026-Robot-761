package frc.robot.subsystems;

import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.EqualsUtil;
import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.MutAngle;
import edu.wpi.first.units.measure.MutAngularVelocity;
import edu.wpi.first.units.measure.MutVoltage;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.subsystems.Arm.Constants.LEFT_MOTOR;
import frc.robot.subsystems.Arm.Constants.Position;
import frc.robot.subsystems.Arm.Constants.RIGHT_MOTOR;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Units;

import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import static frc.robot.subsystems.Arm.Constants.*;

@LoggedObject
public class Arm extends SubsystemBase implements BasePivot<Position> {

    public static final class Constants {

        public static final double LINKAGE_RATIO = 1.0; // TODO
        public static final double GEAR_RATIO = 23.0;
        public static final Angle TOLERANCE = Degrees.of(3);
        public static final Angle LINKAGE_OFFSET = Units.Degrees.of(0.0);

        public static final double kG = 0.56;
        public static final double kS = 0;
        public static final double kV = 2.25;
        public static final double kA = 0.11;

        public static final double kP = 0;
        public static final double kI = 0;
        public static final double kD = 0;

        public static final double CRUISE_VELOCITY = 15;
        public static final double ACCELERATION = 5;
        public static final double JERK = 1;

        public static final class LEFT_MOTOR {
            public static final InvertedValue INVERTED_VALUE = InvertedValue.CounterClockwise_Positive;
            public static final int CAN_ID = 10;
            public static final double CURRENT_LIMIT = 40;
        }

        public static final class RIGHT_MOTOR {
            public static final InvertedValue INVERTED_VALUE = InvertedValue.Clockwise_Positive;
            public static final int CAN_ID = 11;
            public static final double CURRENT_LIMIT = 40;
        }

        public static enum Position {
            STOW(2),
            MIDDLE(20),
            DEPLOY(112);

            public final Angle value;

            private Position(final double degrees) {
                this.value = Units.Degrees.of(degrees);
            }
        }

    }

    /** A signal containing the angle of the hood */
    private final StatusSignal<Angle> positionSignal;
    /** A signal containing the velocity of the hood */
    private final StatusSignal<AngularVelocity> velocitySignal;
    /** A signal containing the acceleration of the hood */
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    /** A signal containing the applied voltage of the hood */
    private final StatusSignal<Voltage> voltageSignal;

    /**
     * Tracks whether the pivot has been initialized (for example, if position has
     * been reset).
     */
    private boolean initialized = false;
    @Log
    private Angle goalPosition = Position.STOW.value;

    @Log
    private final TalonFX leftMotor = new TalonFX(LEFT_MOTOR.CAN_ID, "canivore");
    @Log
    private final TalonFX rightMotor = new TalonFX(RIGHT_MOTOR.CAN_ID, "canivore");

    private final TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    /**
     * Request object for motor voltage according to Motion Magic motion profile.
     */
    private final MotionMagicVoltage motionMagicVoltageRequest = new MotionMagicVoltage(Position.STOW.value);
    /** Request object for setting elevator motors' voltage directly. */
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    /** Request object for stopping the motor. */
    private final NeutralOut stopRequest = new NeutralOut();
    /** The System Identification (SysId) routine of the hood */
    private final SysIdRoutine sysIdRoutine;
    /** The mutable voltage used when running a SysId routine */
    private final MutVoltage sysIdAppliedVoltageMeasure = Volts.mutable(0);
    /** The mutable position used when running a SysId routine */
    private final MutAngle sysIdPositionMeasure = Rotations.mutable(0);
    /** The mutable velocity used when running a SysId routine */
    private final MutAngularVelocity sysIdVelocityMeasure = RotationsPerSecond.mutable(0);

    public Arm(Music music) {

        motorConfig.MotorOutput.Inverted = LEFT_MOTOR.INVERTED_VALUE;

        motorConfig.CurrentLimits
                .withStatorCurrentLimit(Constants.LEFT_MOTOR.CURRENT_LIMIT)
                .withStatorCurrentLimitEnable(true);

        motorConfig.MotorOutput.withNeutralMode(NeutralModeValue.Brake);

        motorConfig.Slot0.kS = kS;
        motorConfig.Slot0.kG = kG;
        motorConfig.Slot0.kV = kV;
        motorConfig.Slot0.kA = kA;
        motorConfig.Slot0.kP = kP;
        motorConfig.Slot0.kI = kI;
        motorConfig.Slot0.kD = kD;
        motorConfig.Slot0.GravityType = GravityTypeValue.Arm_Cosine;

        motorConfig.MotionMagic.MotionMagicCruiseVelocity = CRUISE_VELOCITY;
        motorConfig.MotionMagic.MotionMagicAcceleration = ACCELERATION;
        motorConfig.MotionMagic.MotionMagicJerk = JERK;

        motorConfig.Feedback.SensorToMechanismRatio = (GEAR_RATIO); // TODO FIX

        leftMotor.getConfigurator().apply(motorConfig);
        rightMotor.getConfigurator().apply(motorConfig);

        // lead is left
        rightMotor.setControl(new Follower(LEFT_MOTOR.CAN_ID, MotorAlignmentValue.Opposed));

        positionSignal = leftMotor.getPosition();
        velocitySignal = leftMotor.getVelocity();
        accelerationSignal = leftMotor.getAcceleration();
        voltageSignal = leftMotor.getMotorVoltage();

        SignalManager.register("canivore", positionSignal, velocitySignal, accelerationSignal, voltageSignal);

        sysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(Volts.of(.1).per(Second), Volts.of(.5), Seconds.of(3),
                        (state) -> SignalLogger.writeString("state", state.toString())),
                new SysIdRoutine.Mechanism(
                        (Voltage volts) -> setVoltage(volts),
                        log -> {
                            log.motor("shooterHood_motor")
                                    .voltage(sysIdAppliedVoltageMeasure.mut_replace(voltageSignal.getValueAsDouble(),
                                            Volts))
                                    .angularPosition(sysIdPositionMeasure.mut_replace(positionSignal.getValueAsDouble(),
                                            Rotations))
                                    .angularVelocity(sysIdVelocityMeasure.mut_replace(velocitySignal.getValueAsDouble(),
                                            RotationsPerSecond));
                        },
                        this));
        // setDefaultCommand(moveToCurrentGoalCommand());

        music.addInstrument(leftMotor, 6);
        music.addInstrument(rightMotor, 7);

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
        return positionSignal.getValue();
    }

    @Override
    public void resetPosition() {
        leftMotor.setPosition((Position.STOW.value));
    }

    @Override
    public void setVoltage(Voltage voltage) {
        leftMotor.setControl(
                voltageRequest.withOutput(Utils.applySoftStops(Volts.of(MathUtil.clamp(voltage.in(Volts), -12, 12)),
                        getPosition(), Position.STOW.value, Position.DEPLOY.value)));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            leftMotor.setControl(motionMagicVoltageRequest
                    .withPosition(Utils.applySoftStops(goalPosition, Position.STOW.value, Position.DEPLOY.value)));
        }).withName("shooterHood.moveToCurrentGoal");
    }

    @Override
    public Command moveToPositionCommand(Supplier<Position> goalPositionSupplier) {
        return runOnce(() -> {
            goalPosition = goalPositionSupplier.get().value;
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("shooterHood.moveToPosition");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        return runOnce(() -> {
            goalPosition = goalPositionSupplier.get();
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("shooterHood.moveToArbitraryPosition");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> delta) {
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
        return runEnd(() -> setVoltage(Volts.of(speed.get() * 12.0)),
                () -> leftMotor.stopMotor());
    }

    // @Override
    // public Command setOverridenSpeedCommand(Supplier<Double> speed) {
    // return runEnd(
    // () -> setVoltage(Volts.of(speed.get() * 12.0)),
    // () -> setVoltage(Volts.of(0))).withName("pivot.setOverridenSpeed");
    // }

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
            leftMotor.stopMotor();
            leftMotor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            leftMotor.setNeutralMode(NeutralModeValue.Brake);

            goalPosition = getPosition();
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("shooterHood.coastMotors");
    }

    // Functions to convert between the angle of tha launcher and
    // the angle of its motor based on the linkage (and vise-versa)
    public Angle convertLaunchToMotor(Angle angle) {
        double a = angle.in(Units.Radians);
        // Magic numbers to fit this sinusoidal function to the linkage
        double interior = (a - LINKAGE_OFFSET.in(Units.Radians) - 1.18445) / 0.442743;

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
        double calculatedA = 0.442743 * Math.sin(1.097268 * a) + 1.18445 + LINKAGE_OFFSET.in(Units.Radians);
        Angle pivotAngle = Units.Radians.of(calculatedA);

        return pivotAngle;
    }

    /**
     * A command to run the WPILib System Identification routine quasistatically in
     * the desired direction
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdQuasistaticCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction).withName("shooterHood.sysIdQuasistatic");
    }

    /**
     * A command to run the WPILib System Identification routine dynamically in the
     * desired direction
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdDynamicCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction).withName("shooterHood.sysIdDynamic");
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
}
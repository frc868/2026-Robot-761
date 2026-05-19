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
        /**
         * Ratio for the linkage on the intake to make the position what its supposed to
         * be, it turned out to be relatively a straight line even though it was a curve
         */
        public static final double LINKAGE_RATIO = 1.03248; // TODO
        /** wow its the gear ratio */
        public static final double GEAR_RATIO = 23.0;
        /** tolerance for pid that lowkey didnt even work */
        public static final Angle TOLERANCE = Degrees.of(5);

        // All the pid values
        public static final double kG = 1.05; // TODO retune kg when possible
        public static final double kS = 0.05;
        public static final double kV = 50.25; // 7.25
        public static final double kA = 4.11;

        public static final double kP = 100;
        public static final double kI = 0;
        public static final double kD = 0;

        // Max values for trapezoidal motion
        public static final double CRUISE_VELOCITY = 100;
        public static final double ACCELERATION = 100;
        public static final double JERK = 100;

        // Constants for left motor
        public static final class LEFT_MOTOR {
            public static final InvertedValue INVERTED_VALUE = InvertedValue.CounterClockwise_Positive;
            public static final int CAN_ID = 10;
            // You can set current limit really high
            public static final double CURRENT_LIMIT = 80;
        }

        public static final class RIGHT_MOTOR {
            public static final InvertedValue INVERTED_VALUE = InvertedValue.Clockwise_Positive;
            public static final int CAN_ID = 11;
            public static final double CURRENT_LIMIT = 80;
        }

        // enum for different positions to go to used for movetopositioncommand
        public static enum Position {
            STOW(108),
            MIDDLE(0),
            DEPLOY(2);

            public final Angle value;

            private Position(final double degrees) {
                this.value = Units.Degrees.of(degrees);
            }
        }

    }

    // I copy pasted this from quinn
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
    /**
     * The storing of the goalPosition so you can see it in houndutil, everything is
     * pretty much making the motor go to that position stored as Unit
     */
    private Angle goalPosition = Position.STOW.value;
    // Motor objects, remember to set the canbus its on but systemcore probably
    // gonna change that either way.
    @Log
    private final TalonFX leftMotor = new TalonFX(LEFT_MOTOR.CAN_ID, "canivore");
    @Log
    private final TalonFX rightMotor = new TalonFX(RIGHT_MOTOR.CAN_ID, "canivore");
    // One motor configuration can be used for 2 motors except you have to remember
    // to set inversion of the other afterwards.
    private final TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    /**
     * Request object for motor voltage according to Motion Magic motion profile.
     */
    private final MotionMagicVoltage motionMagicVoltageRequest = new MotionMagicVoltage(Position.STOW.value);
    /** Request object for setting elevator motors' voltage directly. */
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true).withUseTimesync(true);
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
        // Set inversion
        motorConfig.MotorOutput.Inverted = LEFT_MOTOR.INVERTED_VALUE;
        // Enable current limits, this should be off in sim
        motorConfig.CurrentLimits
                .withStatorCurrentLimit(Constants.LEFT_MOTOR.CURRENT_LIMIT)
                .withStatorCurrentLimitEnable(true);
        // Neutralmode
        motorConfig.MotorOutput.withNeutralMode(NeutralModeValue.Brake);

        motorConfig.Slot0.kS = kS;
        motorConfig.Slot0.kG = kG;
        motorConfig.Slot0.kV = kV;
        motorConfig.Slot0.kA = kA;
        motorConfig.Slot0.kP = kP;
        motorConfig.Slot0.kI = kI;
        motorConfig.Slot0.kD = kD;
        // Type of gravity which is elevator or arm, otherwise theres no gravity which
        // is like for things like shooters or drivetrain where gravity is just the
        // weight pretty much
        motorConfig.Slot0.GravityType = GravityTypeValue.Arm_Cosine;

        motorConfig.MotionMagic.MotionMagicCruiseVelocity = CRUISE_VELOCITY;
        motorConfig.MotionMagic.MotionMagicAcceleration = ACCELERATION;
        motorConfig.MotionMagic.MotionMagicJerk = JERK;
        //The sensed rotations of the motor to 
        motorConfig.Feedback.SensorToMechanismRatio = (GEAR_RATIO / LINKAGE_RATIO); // TODO FIX

        leftMotor.getConfigurator().apply(motorConfig);
        rightMotor.getConfigurator().apply(motorConfig);

        // lead is left, dont use followers they suck
        rightMotor.setControl(new Follower(LEFT_MOTOR.CAN_ID, MotorAlignmentValue.Opposed));

        positionSignal = leftMotor.getPosition();
        velocitySignal = leftMotor.getVelocity();
        accelerationSignal = leftMotor.getAcceleration();
        voltageSignal = leftMotor.getMotorVoltage();
        //Register the signals in the signalmanager
        SignalManager.register("canivore", positionSignal, velocitySignal, accelerationSignal, voltageSignal);
        //Copy paste the sysids routine if applicable
        sysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(Volts.of(.1).per(Second), Volts.of(.5), Seconds.of(3),
                        (state) -> SignalLogger.writeString("state", state.toString())),
                new SysIdRoutine.Mechanism(
                        (Voltage volts) -> setVoltage(volts),
                        log -> {
                            log.motor("arm_motor")
                                    .voltage(sysIdAppliedVoltageMeasure.mut_replace(voltageSignal.getValueAsDouble(),
                                            Volts))
                                    .angularPosition(sysIdPositionMeasure.mut_replace(positionSignal.getValueAsDouble(),
                                            Rotations))
                                    .angularVelocity(sysIdVelocityMeasure.mut_replace(velocitySignal.getValueAsDouble(),
                                            RotationsPerSecond));
                        },
                        this));
                        //this shouldnt be commented out if using pid, for 2026 we didn't cuz it didnt work good
        // setDefaultCommand(moveToCurrentGoalCommand());

        //add motors and give them orchestra classes in the music subsystem
        music.addInstrument(leftMotor, 2);
        music.addInstrument(rightMotor, 3);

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
        leftMotor.setPosition((Position.DEPLOY.value));
    }

    @Override
    public void setVoltage(Voltage voltage) {
        leftMotor.setControl(
                voltageRequest.withOutput(Volts.of(MathUtil.clamp(voltage.in(Volts), -12, 12))));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            leftMotor.setControl(motionMagicVoltageRequest
                    .withPosition((goalPosition)));
        }).withName("arm.moveToCurrentGoal");
    }

    @Override
    public Command moveToPositionCommand(Supplier<Position> goalPositionSupplier) {
        return runOnce(() -> {
            goalPosition = goalPositionSupplier.get().value;
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("arm.moveToPosition");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Angle> goalPositionSupplier) {
        return runOnce(() -> {
            goalPosition = goalPositionSupplier.get();
        }).andThen(moveToCurrentGoalCommand()).until(this::atGoal).withName("arm.moveToArbitraryPosition");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Angle> delta) {
        return moveToArbitraryPositionCommand(() -> goalPosition.plus(delta.get()))
                .withName("arm.moveToPositionDelta");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> {
            goalPosition = getPosition();
        }).andThen(moveToCurrentGoalCommand()).withName("arm.holdCurrentPosition");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(this::resetPosition).withName("arm.resetPosition");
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
        return MathUtil.isNear(getPosition().in(Degrees), goalPosition.in(Degrees), TOLERANCE.in(Degrees));
    }

    @Override
    public Command coastMotorsCommand() {
        return runEnd(() -> {
            leftMotor.stopMotor();
            leftMotor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            leftMotor.setNeutralMode(NeutralModeValue.Brake);

            goalPosition = getPosition();
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("arm.coastMotors");
    }

    /**
     * A command to run the WPILib System Identification routine quasistatically in
     * the desired direction
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdQuasistaticCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction).withName("arm.sysIdQuasistatic");
    }

    /**
     * A command to run the WPILib System Identification routine dynamically in the
     * desired direction
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdDynamicCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction).withName("arm.sysIdDynamic");
    }

    public Command setVoltageCommand(Supplier<Voltage> voltageSupplier) {
        return startEnd(() -> {
            leftMotor.setVoltage(voltageSupplier.get().in(Volts));
        }, () -> {
            leftMotor.stopMotor();
        }).withName("Intake.setVoltageCommand");
    }

}
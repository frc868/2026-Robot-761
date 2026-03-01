package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.AutoClimber.Constants.CLIMBER_POSITION;
import frc.robot.subsystems.AutoClimber.Constants.MOTOR;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.units.Units;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import java.util.function.Supplier;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.techhounds.houndutil.houndlib.EqualsUtil;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.wpilibj2.command.Commands;

import edu.wpi.first.units.measure.Distance;

import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.AutoClimber.Constants.*;

@LoggedObject
public class AutoClimber extends SubsystemBase implements BaseLinearMechanism<CLIMBER_POSITION> {

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
    /**
     * the goal position in Meters (as a double)
     */
    private Distance goalPosition = Units.Meters.of(0.0);

    public static final class Constants {

        public static final double TOLERANCE = 0.01;

        public static final double ACCELERATION = 0.2;
        public static final double VELOCITY = 0.5;
        public static final double JERK = 0.2;

        public static final double CURRENT_LIMIT = 40.0;

        //https://www.reca.lc/linear?angle=%7B%22s%22%3A90%2C%22u%22%3A%22deg%22%7D&currentLimit=%7B%22s%22%3A40%2C%22u%22%3A%22A%22%7D&efficiency=80&limitAcceleration=0&limitDeceleration=0&limitVelocity=0&limitedAcceleration=%7B%22s%22%3A400%2C%22u%22%3A%22in%2Fs2%22%7D&limitedDeceleration=%7B%22s%22%3A50%2C%22u%22%3A%22in%2Fs2%22%7D&limitedVelocity=%7B%22s%22%3A10%2C%22u%22%3A%22in%2Fs%22%7D&load=%7B%22s%22%3A130%2C%22u%22%3A%22lbs%22%7D&motor=%7B%22quantity%22%3A1%2C%22name%22%3A%22Kraken%20X60%20%28FOC%29%22%7D&ratio=%7B%22magnitude%22%3A60%2C%22ratioType%22%3A%22Reduction%22%7D&spoolDiameter=%7B%22s%22%3A1.25%2C%22u%22%3A%22in%22%7D&travelDistance=%7B%22s%22%3A48%2C%22u%22%3A%22in%22%7D
        public static final double kS = 0.0;
        public static final double kG = 74.88;
        public static final double kV = 0.0;
        public static final double kA = 0.02;
        public static final double kP = 0.0;
        public static final double kI = 0.0;
        public static final double kD = 0.0;
        public static final double MAX_VELOCITY = 1.0;
        public static final double MAX_ACCELERATION = 1.0;

        /**
         * a higher number means it goes up farther for less spin
         */
        public static final double GEAR_RATIO = 60.0;
        // Inches is 1.25, inchestometers is being bad
        public static final Distance SPOOL_DIAMETER = Units.Inches.of(1.25);
        public static final Distance SPOOL_CIRCUMFERENCE = Units.Inches.of(SPOOL_DIAMETER.in(Units.Inches) * Math.PI);

        public static final class MOTOR {
            public static final int CAN_ID = 17;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
        }

        /**
         * climber position in rotations
         */
        public static enum CLIMBER_POSITION { // TODO
            // in meters
            BOTTOM(Units.Meters.of(0.0)),
            UNDERBAR(Units.Meters.of(0.0)),
            HOLDCLIMB(Units.Meters.of(0.15)),
            TOP(Units.Meters.of(0.22225));

            public final Distance meters;

            private CLIMBER_POSITION(Distance position) {
                this.meters = position;
            }
        }
    }

    private final StatusSignal<Angle> positionSignal;
    @Log
    private final TalonFX motor = new TalonFX(Constants.MOTOR.CAN_ID, "canivore");

    private final TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    public AutoClimber() {
        motor.getClosedLoopReference().setUpdateFrequency(50);
        motor.getClosedLoopReferenceSlope().setUpdateFrequency(50);

        SignalManager.register("canivore", motor.getPosition(), motor.getVelocity(),
                motor.getAcceleration(), motor.getMotorVoltage());

        motorConfig.MotorOutput.withInverted(MOTOR.INVERTED).withNeutralMode(NeutralModeValue.Brake);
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
    }

    @Override
    public Distance getPosition() {
        // turns average angle of motors into distance from center of mechanism
        return Units.Meters.of((motor.getPosition().getValueAsDouble()));
    }

    @Override
    public void resetPosition() {
        motor.setPosition(0);
    }

    @Override
    public void setVoltage(Voltage voltage) {
        motor.setControl(voltageRequest.withOutput(voltage));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> {
            motor.setControl(positionRequest.withPosition(goalPosition.magnitude()));
        }).withName("elevator.moveToCurrentGoal");

    }

    @Override
    public Command moveToPositionCommand(
            Supplier<CLIMBER_POSITION> goalPositionSupplier) {
        return moveToArbitraryPositionCommand(() -> (goalPositionSupplier.get().meters));
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier) {
        return Commands.sequence(
                runOnce(
                        () -> goalPosition = goalPositionSupplier.get()),
                moveToCurrentGoalCommand().until(this::atGoal)).withName("elevator.moveToArbitraryPosition");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta) {
        return moveToArbitraryPositionCommand(
                () -> goalPosition = Units.Meters.of(goalPosition.magnitude() + delta.get().magnitude()))
                .withName("elevator.movePositionDelta");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> goalPosition = Units.Meters.of(
                positionSignal.getValueAsDouble())).andThen(moveToCurrentGoalCommand())
                .withName("elevator.holdCurrentPositon");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(this::resetPosition).withName("elevator.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(Units.Volts.of(12.0 * speed.get())),
                () -> setVoltage(Units.Volts.of(0)))
                .withName("elevator.setOverriddenSpeed");
    }

    @Override
    public Command coastMotorsCommand() {
        return runOnce(() -> setVoltage(Units.Volts.of(0)))
                .andThen(() -> {
                    motor.setNeutralMode(NeutralModeValue.Coast);
                })
                .finallyDo((d) -> {
                    motor.setNeutralMode(NeutralModeValue.Brake);

                    goalPosition = getPosition();
                }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
                .withName("elevator.coastMotorsCommand");
    }

    public Command setVoltageCommand(Supplier<Voltage> voltageSupplier) {
        return startEnd(() -> {
            motor.setVoltage(voltageSupplier.get().in(Volts));
        }, () -> {
            motor.stopMotor();
        }).withName("Intake.setVoltageCommand");
    }

    /**
     * checks if it is at goal, with tolerance of TOLERANCE (error margin cuz its
     * not perfect). Goal and current pos are both angles as mechanism rotations
     * 
     * @return the command
     */
    public boolean atGoal() {
        return EqualsUtil.epsilonEquals(getPosition().in(Units.Meters), goalPosition.magnitude(),
                TOLERANCE);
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
                moveToPositionCommand(() -> CLIMBER_POSITION.TOP), // Moving to top
                                                                   // position
                moveToPositionCommand(() -> CLIMBER_POSITION.BOTTOM) // return to bottom
                                                                     // (starting)
                                                                     // position
        ).repeatedly().until(() -> counter[0]++ == times)
                .withName("elevator.toMaxAndBack");
    }

    public Command declimbCommad() {
        return Commands.sequence(
                moveToPositionCommand(() -> CLIMBER_POSITION.TOP),
                moveToPositionCommand(() -> CLIMBER_POSITION.BOTTOM))
                .withName("AutoClimber.declimbCommand");
    }
}

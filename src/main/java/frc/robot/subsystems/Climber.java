package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Climber.Constants.CLIMBER_POSITION;
import frc.robot.subsystems.Climber.Constants.LEFT_MOTOR;
import frc.robot.subsystems.Climber.Constants.RIGHT_MOTOR;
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

import static frc.robot.subsystems.Climber.Constants.*;

@LoggedObject
public class Climber extends SubsystemBase implements BaseLinearMechanism<CLIMBER_POSITION> {

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
    /**
     * the goal position in Meters (as a double)
     */
    private Distance goalPosition = Units.Meters.of(0.0);

    public static final class Constants {

        public static final double TOLERANCE = 0.0;

        public static final double ACCELERATION = 0.0;
        public static final double VELOCITY = 0.0;
        public static final double JERK = 0.0;

        public static final double CURRENT_LIMIT = 0.0;
        public static final double kS = 0.0;
        public static final double kG = 0.0;
        public static final double kV = 0.0;
        public static final double kA = 0.0;
        public static final double kP = 0.0;
        public static final double kI = 0.0;
        public static final double kD = 0.0;
        public static final double MAX_VELOCITY = 0.0;
        public static final double MAX_ACCELERATION = 0.0;

        /**
         * higher gear ratio means the motors are relatively faster (so the mechanism is
         * relatively slower)
         */
        public static final double GEAR_RATIO = 23.625;
        /**
         * diameter of the wheels in inches 1.804 actual
         */
        public static final double WHEEL_DIAMETER = 0.0458216;

        /**
         * the distance between the intersections of the chain and the wheels as shown
         * (distance between A and B)
         * 
         * <pre>
         * {@code
         * 
         * MECHANISM DIAGRAM BELOW
         *      .---.
         *     /     \
         *    |   0   A <--        ---
         *    |\     /|             |
         *    |  ---  |             |
         *    |       |             |
         *    |       |             |
         *    |       |    CHAIN_LINEAR_SECTION_LENGTH
         *    |       |             |
         *    |       |             |
         *    | .---. |             |
         *    |/     \|             |
         *    |   0   B <--        ---
         *     \     /
         *       --- 
         *}
         * </pre>
         */
        public static final double CHAIN_LINEAR_SECTION_LENGTH = 0.0;
        // TODO change this once RO tells us what it should be

        /**
         * climber position in rotations
         */
        public static enum CLIMBER_POSITION { // TODO
            // BASES OFF OF INNER CARRIAGE
            // in meters
            BOTTOM(Units.Meters.of(0.0)),
            ORIGIN(Units.Meters.of(0.0)),
            FINALPOSITION(Units.Meters.of(0.0)),
            RELEASE_INNER(Units.Meters.of(0.0)),
            TOP(Units.Meters.of(0.0));

            // origin should be dead center so either side is level with the other. Positive
            // and negative are offset.
            // TODO change values cuz they are placeholders

            public final Distance meters;

            private CLIMBER_POSITION(Distance v) {
                this.meters = v;
            }
        }

        public static final class LEFT_MOTOR {

            public static final int CAN_ID = 1;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
            public static StatusSignal<Angle> positionSignal;

        }

        public static final class RIGHT_MOTOR {

            public static final int CAN_ID = 2;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
            public static StatusSignal<Angle> positionSignal;

        }
    }

    @Log
    private final TalonFX leftMotor = new TalonFX(LEFT_MOTOR.CAN_ID);
    @Log
    private final TalonFX rightMotor = new TalonFX(RIGHT_MOTOR.CAN_ID);

    private final TalonFXConfiguration leftConfig = new TalonFXConfiguration();
    private final TalonFXConfiguration rightConfig = new TalonFXConfiguration();

    public Climber() {
        leftMotor.getClosedLoopReference().setUpdateFrequency(50);
        leftMotor.getClosedLoopReferenceSlope().setUpdateFrequency(50);
        rightMotor.getClosedLoopReference().setUpdateFrequency(50);
        rightMotor.getClosedLoopReferenceSlope().setUpdateFrequency(50);

        SignalManager.register("left motor climber.java can bus", leftMotor.getPosition(), leftMotor.getVelocity(),
                leftMotor.getAcceleration(), leftMotor.getMotorVoltage());
        SignalManager.register("right motor climber.java can bus", rightMotor.getPosition(), rightMotor.getVelocity(),
                rightMotor.getAcceleration(), rightMotor.getMotorVoltage());

        leftConfig.MotorOutput.withInverted(LEFT_MOTOR.INVERTED).withNeutralMode(NeutralModeValue.Brake);
        leftConfig.CurrentLimits.withStatorCurrentLimit(CURRENT_LIMIT).withStatorCurrentLimitEnable(true);

        rightConfig.MotorOutput.withInverted(RIGHT_MOTOR.INVERTED).withNeutralMode(NeutralModeValue.Brake);
        rightConfig.CurrentLimits.withStatorCurrentLimit(CURRENT_LIMIT).withStatorCurrentLimitEnable(true);

        leftConfig.Slot0.kS = kS;
        leftConfig.Slot0.kG = kG;
        leftConfig.Slot0.kV = kV;
        leftConfig.Slot0.kA = kA;
        leftConfig.Slot0.kP = kP;
        leftConfig.Slot0.kI = kI;
        leftConfig.Slot0.kD = kD;
        leftConfig.Slot0.GravityType = GravityTypeValue.Elevator_Static;
        leftConfig.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;
        leftConfig.Feedback.SensorToMechanismRatio = GEAR_RATIO; // TODO

        rightConfig.Slot0.kS = kS;
        rightConfig.Slot0.kG = kG;
        rightConfig.Slot0.kV = kV;
        rightConfig.Slot0.kA = kA;
        rightConfig.Slot0.kP = kP;
        rightConfig.Slot0.kI = kI;
        rightConfig.Slot0.kD = kD;
        rightConfig.Slot0.GravityType = GravityTypeValue.Elevator_Static;
        rightConfig.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;
        rightConfig.Feedback.SensorToMechanismRatio = GEAR_RATIO; // TODO

        leftConfig.MotionMagic.MotionMagicCruiseVelocity = MAX_VELOCITY;
        leftConfig.MotionMagic.MotionMagicAcceleration = MAX_ACCELERATION;

        rightConfig.MotionMagic.MotionMagicCruiseVelocity = MAX_VELOCITY;
        rightConfig.MotionMagic.MotionMagicAcceleration = MAX_ACCELERATION;

        leftMotor.getConfigurator().apply(leftConfig);
        rightMotor.getConfigurator().apply(rightConfig);

    }

    /**
     * gets average rotation (in mechanism rotations as a double) of the two motors
     * 
     * @return a double (in mechanism rotations)
     */
    public double getPositionAsAngle() {
        // Average the individual positions to get a more accurate position
        return (leftMotor.getPosition().getValueAsDouble() + rightMotor.getPosition().getValueAsDouble()) / 2;
    }

    @Override
    public Distance getPosition() {
        // turns average angle of motors into distance from center of mechanism
        return Units.Meter.of(rotationToInches(getPositionAsAngle()) * 0.0254);
    }

    @Override
    public void resetPosition() {
        leftMotor.setPosition(0);
        rightMotor.setPosition(0);
    }

    @Override
    public void setVoltage(Voltage voltage) {
        leftMotor.setControl(voltageRequest.withOutput(voltage));
        rightMotor.setControl(voltageRequest.withOutput(voltage));
    }

    @Override
    public Command moveToCurrentGoalCommand() {

        return run(() -> {
            leftMotor.setControl(positionRequest.withPosition(goalPosition.magnitude()));
            rightMotor.setControl(positionRequest.withPosition(goalPosition.magnitude()));
        }).withName("elevator.moveToCurrentGoal");

    }

    @Override
    public Command moveToPositionCommand(Supplier<CLIMBER_POSITION> goalPositionSupplier) {
        return moveToArbitraryPositionCommand(() -> (goalPositionSupplier.get().meters));
    }// line 178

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
                () -> goalPosition = Units.Meter.of(goalPosition.magnitude() + delta.get().magnitude()))
                .withName("elevator.movePositionDelta");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> goalPosition = Units.Meter.of(
                Constants.LEFT_MOTOR.positionSignal.getValueAsDouble() / 2 +
                        0.5 * Constants.RIGHT_MOTOR.positionSignal.getValueAsDouble()))
                .andThen(moveToCurrentGoalCommand()).withName("elevator.holdCurrentPositon");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(this::resetPosition).withName("elevator.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(Units.Volt.of(12.0 * speed.get())), () -> setVoltage(Units.Volt.of(0)))
                .withName("elevator.setOverriddenSpeed");
    }

    @Override
    public Command coastMotorsCommand() {
        return runOnce(() -> setVoltage(Units.Volt.of(0)))
                .andThen(() -> {
                    leftMotor.setNeutralMode(NeutralModeValue.Coast);
                    rightMotor.setNeutralMode(NeutralModeValue.Coast);
                })
                .finallyDo((d) -> {
                    leftMotor.setNeutralMode(NeutralModeValue.Brake);
                    rightMotor.setNeutralMode(NeutralModeValue.Brake);
                    goalPosition = getPosition();
                }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
                .withName("elevator.coastMotorsCommand");
    }

    /**
     * checks if it is at goal, with tolerance of TOLERANCE (error margin cuz its
     * not perfect). Goal and current pos are both angles as mechanism rotations
     * 
     */
    public boolean atGoal() {
        return EqualsUtil.epsilonEquals(getPositionAsAngle(), goalPosition.magnitude(), TOLERANCE);
    }

    /**
     * takes rotation in mechanism rotatoins and converst it to inches (height of
     * mechanism)
     */
    private double rotationToInches(double rotation) {
        return rotation / GEAR_RATIO * Math.PI * WHEEL_DIAMETER
                + Math.PI * WHEEL_DIAMETER / 4 + CHAIN_LINEAR_SECTION_LENGTH / 2; // TODO check with ro to see where
                                                                                  // they wil put center and stuff
    }

    /**
     * Command that moves the climber up to the level height and back to middle
     * position.
     * Repeats the specified number of times.
     */
    public Command repeattoMaxAndBackCommand(int times) { // Repeats toMaxAndBack the specified number of climb levels
        final int[] counter = { 0 };
        return Commands.sequence(
                moveToPositionCommand(() -> CLIMBER_POSITION.TOP), // Moving to level position
                moveToPositionCommand(() -> CLIMBER_POSITION.BOTTOM)) // return to middle (starting) position
                .repeatedly().until(() -> counter[0]++ == times)
                .withName("elevator.toMaxAndBack");
    }

    public Command prepareClimbCommand() {
        return Commands.sequence(
                moveToPositionCommand(() -> CLIMBER_POSITION.RELEASE_INNER), // Up a little bit inner hook + slide thing
                moveToPositionCommand(() -> CLIMBER_POSITION.BOTTOM), // Down all the way to release outer hooks
                moveToPositionCommand(() -> CLIMBER_POSITION.TOP)) // Arms above L1
                .withName("Climber.prepareClimbCommand");

    }

    /**
     * Command that climbs climber to L3
     * 
     * @return the command
     */
    public Command ClimbToL3Command() {
        return Commands.sequence(
                // Climber default command should be hold position at origin

                moveToPositionCommand(() -> CLIMBER_POSITION.BOTTOM), // On L1, climbing to L2
                moveToPositionCommand(() -> CLIMBER_POSITION.TOP), // Climbing other arm to L2
                moveToPositionCommand(() -> CLIMBER_POSITION.BOTTOM), // On L2, climbing to L3
                moveToPositionCommand(() -> CLIMBER_POSITION.TOP), // Climbing other arm to L3
                moveToPositionCommand(() -> CLIMBER_POSITION.FINALPOSITION)) // Going slightly down to get bumpers over
                .withName("Climber.ClimbToL3Command");
    }

}

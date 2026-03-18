package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Climber.Constants.Position;
import frc.robot.subsystems.Climber.Constants.LEFT_MOTOR;
import frc.robot.subsystems.Climber.Constants.RIGHT_MOTOR;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.units.Units;

import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import java.util.function.Supplier;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.techhounds.houndutil.houndlib.EqualsUtil;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;

import static frc.robot.subsystems.Climber.Constants.*;

@LoggedObject
public class Climber extends SubsystemBase implements BaseLinearMechanism<Position> {

    public static final class Constants {

        public static final Distance TOLERANCE = Units.Meters.of(0.001);

        public static final double ACCELERATION = 0.2;
        public static final double VELOCITY = 0.3;
        public static final double JERK = 0.1;

        public static final double CURRENT_LIMIT = 40.0;
        // All gains are currently from re calc
        public static final double kS = 0.0;
        public static final double kG = 0.33;
        public static final double kV = 17.71;
        public static final double kA = 0.05;
        public static final double kP = 0.0;
        public static final double kI = 0.0;
        public static final double kD = 0.0;
        public static final double MAX_VELOCITY = 0.2;
        public static final double MAX_ACCELERATION = 0.1;

        /**
         * higher gear ratio means the motors are relatively faster (so the mechanism is
         * relatively slower)
         */
        public static final double GEAR_RATIO = 20.6470588235;

        public static final Distance SPROCKET_DIAMETER = Units.Inches.of(1.804);
        public static final Distance SPROCKET_CIRCUMFERENCE = Units.Inches
                .of(SPROCKET_DIAMETER.in(Units.Inches) * Math.PI);

        public static final Distance GOAL_RANGE = Units.Meters.of(0.21);

        /**
         * climber position in rotations
         */
        public static enum Position { // TODO
            // BASES OFF OF INNER CARRIAGE
            // in meters
            BOTTOM(Units.Meters.of(0.0)),
            STOW(Units.Meters.of(0.0)),
            FINALPOSITION(Units.Meters.of(0.0)),
            RELEASE_INNER(Units.Meters.of(0.0)),
            TOP(Units.Meters.of(0.0));

            public final Distance meters;

            private Position(Distance position) {
                this.meters = position;
            }
        }

        public static final class LEFT_MOTOR {
            public static final int CAN_ID = 18;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
        }

        public static final class RIGHT_MOTOR {
            public static final int CAN_ID = 19;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
        }
    }

    private final StatusSignal<Angle> positionSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    private final StatusSignal<Voltage> voltageSignal;

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
    /**
     * the goal position in Meters (as a double)
     */
    private Distance goalPosition = Units.Meters.of(0.0);

    @Log
    private final TalonFX leftMotor = new TalonFX(LEFT_MOTOR.CAN_ID, "canivore");
    @Log
    private final TalonFX rightMotor = new TalonFX(RIGHT_MOTOR.CAN_ID, "canivore");

    private final TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    public Climber() {

        motorConfig.MotorOutput.withInverted(LEFT_MOTOR.INVERTED).withNeutralMode(NeutralModeValue.Brake);
        motorConfig.CurrentLimits.withStatorCurrentLimit(CURRENT_LIMIT).withStatorCurrentLimitEnable(true);

        motorConfig.Slot0.kS = kS;
        motorConfig.Slot0.kG = kG;
        motorConfig.Slot0.kV = kV;
        motorConfig.Slot0.kA = kA;
        motorConfig.Slot0.kP = kP;
        motorConfig.Slot0.kI = kI;
        motorConfig.Slot0.kD = kD;
        motorConfig.Slot0.GravityType = GravityTypeValue.Elevator_Static;
        motorConfig.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;
        motorConfig.Feedback.SensorToMechanismRatio = GEAR_RATIO / SPROCKET_CIRCUMFERENCE.in(Units.Meters);

        leftMotor.getConfigurator().apply(motorConfig);
        rightMotor.getConfigurator().apply(motorConfig);

        positionSignal = leftMotor.getPosition();
        velocitySignal = leftMotor.getVelocity();
        accelerationSignal = leftMotor.getAcceleration();
        voltageSignal = leftMotor.getMotorVoltage();

        rightMotor.setControl(new Follower(LEFT_MOTOR.CAN_ID, MotorAlignmentValue.Aligned));

        SignalManager.register("canivore", positionSignal, velocitySignal, accelerationSignal, voltageSignal);

    }

    @Override
    public Distance getPosition() {
        // turns average angle of motors into distance from center of mechanism
        return Units.Meters.of(positionSignal.getValueAsDouble() * SPROCKET_CIRCUMFERENCE.in(Units.Meters));
    }

    @Override
    public void resetPosition() {
        leftMotor.setPosition(0);
    }

    @Override
    public void setVoltage(Voltage voltage) {
        leftMotor.setControl(voltageRequest.withOutput(voltage));
    }

    @Override
    public Command moveToCurrentGoalCommand() {

        return run(() -> {
            leftMotor.setControl(positionRequest.withPosition(goalPosition.magnitude()));
        }).withName("climber.moveToCurrentGoal");

    }

    @Override
    public Command moveToPositionCommand(Supplier<Position> goalPositionSupplier) {
        return moveToArbitraryPositionCommand(() -> (goalPositionSupplier.get().meters));
    }// line 178

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier) {
        return Commands.sequence(
                runOnce(
                        () -> goalPosition = goalPositionSupplier.get()),
                moveToCurrentGoalCommand().until(this::atGoal)).withName("climber.moveToArbitraryPosition");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta) {
        return moveToArbitraryPositionCommand(
                () -> goalPosition = Units.Meters.of(goalPosition.magnitude() + delta.get().magnitude()))
                .withName("climber.movePositionDelta");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> {
            goalPosition = getPosition();
        }).andThen(moveToCurrentGoalCommand()).withName("climber.holdCurrentPosition");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(this::resetPosition).withName("climber.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(Units.Volt.of(12.0 * speed.get())), () -> setVoltage(Units.Volt.of(0)))
                .withName("climber.setOverriddenSpeed");
    }

    @Override
    public Command coastMotorsCommand() {
        return runOnce(() -> setVoltage(Units.Volt.of(0)))
                .andThen(() -> {
                    leftMotor.setNeutralMode(NeutralModeValue.Coast);
                })
                .finallyDo((d) -> {
                    leftMotor.setNeutralMode(NeutralModeValue.Brake);
                    goalPosition = getPosition();
                }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
                .withName("climber.coastMotorsCommand");
    }

    /**
     * checks if it is at goal, with tolerance of TOLERANCE (error margin cuz its
     * not perfect). Goal and current pos are both angles as mechanism rotations
     * 
     */
    public boolean atGoal() {
        return EqualsUtil.epsilonEquals(getPosition().in(Units.Meters), goalPosition.magnitude(),
                TOLERANCE.in(Units.Meters));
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
                moveToPositionCommand(() -> Position.TOP), // Moving to level position
                moveToPositionCommand(() -> Position.BOTTOM)) // return to middle (starting) position
                .repeatedly().until(() -> counter[0]++ == times)
                .withName("climber.toMaxAndBack");
    }

    /**
     * Commands sequqence to change depoly the hooks before climb after intake is
     * retracted
     * 
     * @return the command
     */
    public Command deployHooksCommand() {
        return Commands.sequence(
                moveToPositionCommand(() -> Position.RELEASE_INNER), // Up a little bit inner hook + slide thing
                moveToPositionCommand(() -> Position.BOTTOM), // Down all the way to release outer hooks
                moveToPositionCommand(() -> Position.TOP)) // Arms above L1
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

                moveToPositionCommand(() -> Position.BOTTOM), // On L1, climbing to L2
                moveToPositionCommand(() -> Position.TOP), // Climbing other arm to L2
                moveToPositionCommand(() -> Position.BOTTOM), // On L2, climbing to L3
                moveToPositionCommand(() -> Position.TOP), // Climbing other arm to L3
                moveToPositionCommand(() -> Position.FINALPOSITION)) // Going slightly down to get bumpers over
                .withName("Climber.ClimbToL3Command");
    }

    public Command setVoltageCommand(Supplier<Voltage> voltage) {
        return startEnd(() -> {
            System.out.println("Running rollers");
            leftMotor.setControl(voltageRequest.withOutput(voltage.get()));
            rightMotor.setControl(voltageRequest.withOutput(voltage.get()));

        }, () -> {
            leftMotor.stopMotor();
            rightMotor.stopMotor();

        }).withName("Feeder.runRollersCommand");
    }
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

}
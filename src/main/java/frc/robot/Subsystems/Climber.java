package frc.robot.Subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.units.measure.Angle;
import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;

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
import frc.robot.Subsystems.Climber.Constants;
import edu.wpi.first.wpilibj2.command.Commands;

public class Climber extends SubsystemBase implements BaseLinearMechanism<Constants.SUBSYSTEM_CONSTANTS.CLIMBER_POSITION> {

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
    /** 
     * the goal position in ROTATIONS (as a double)
    */
    private double goalPosition = 0;

    /**
     * checks if it is at goal, with tolerance of TOLERANCE (error margin cuz its not perfect). Goal and current pos are both angles as mechanism rotations
     * 
     */
    public boolean atGoal() {
        return EqualsUtil.epsilonEquals(getPositionAsAngle(), goalPosition, Constants.SUBSYSTEM_CONSTANTS.TOLERANCE);
    }

    /**
     * takes rotation in mechanism rotatoins and converst it to inches (height of mechanism)
     */
    private double rotationToInches(double rotation){
        return rotation / Constants.SUBSYSTEM_CONSTANTS.GEAR_RATIO * Math.PI * Constants.SUBSYSTEM_CONSTANTS.WHEEL_DIAMETER
        + Math.PI * Constants.SUBSYSTEM_CONSTANTS.WHEEL_DIAMETER/4 + Constants.SUBSYSTEM_CONSTANTS.CHAIN_LINEAR_SECTION_LENGTH/2; //TODO check with ro to see where they wil put center and stuff
    }

    /**
     * takes height of mechanism in inches and converts it to a rotation in mechanism rotations
     */
    private double inchesToRotation(double inches){
        //should be inverse of rotattionToInches
        return Constants.SUBSYSTEM_CONSTANTS.GEAR_RATIO * (
            inches - Math.PI*Constants.SUBSYSTEM_CONSTANTS.WHEEL_DIAMETER/4 - Constants.SUBSYSTEM_CONSTANTS.CHAIN_LINEAR_SECTION_LENGTH/2
        ) / (Math.PI * Constants.SUBSYSTEM_CONSTANTS.WHEEL_DIAMETER);
    }

    public static final class Constants{

        public static final class SUBSYSTEM_CONSTANTS{

            public static final double TOLERANCE = 0.0;

            public static final double ACCELERATION = 0.0;
            public static final double VELOCITY = 0.0;
            public static final double JERK = 0.0;

            public static final double CURRENT_LIMIT = 0.0;
            public static final double KS = 0.0;
            public static final double KG = 0.0;
            public static final double KV = 0.0;
            public static final double KA = 0.0;
            public static final double KP = 0.0;
            public static final double KI = 0.0;
            public static final double KD = 0.0;
            public static final double MAX_VELOCITY  = 0.0;
            public static final double MAX_ACCELERATION = 0.0;
          
            /**
             * higher gear ratio means the motors are relatively faster (so the mechanism is relatively slower)
             */
            public static final double GEAR_RATIO = 23.625;
            /**
             * diameter of the wheels in inches
             */
            public static final double WHEEL_DIAMETER = 1.804;

            /**
             * the distance between the intersections of the chain and the wheels as shown (distance between A and B)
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
            //TODO change this once RO tells us what it should be

            /**
             * climber position in rotations
             */
            public static enum CLIMBER_POSITION{
                //TODO i dont think this enum is correct
                BOTTOM(-1.0),
                ORIGIN(0.0),
                TOP(1.0);
                //origin should be dead center so either side is level with the other. Positive and negative are offset.
                //TODO change values cuz they are placeholders MAKE IT INCHES

                public final double value;

                private CLIMBER_POSITION(double v){
                    this.value = v;
                }
            }
        }


        public static final class LEFT_MOTOR{

            public static final int CAN_ID = 1;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
            public static StatusSignal<Angle> positionSignal;
            
        }
        
        public static final class RIGHT_MOTOR{

            public static final int CAN_ID = 2;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
            public static StatusSignal<Angle> positionSignal;
        
        }
    }

    private final TalonFX leftMotor = new TalonFX(Constants.LEFT_MOTOR.CAN_ID);
    private final TalonFX rightMotor = new TalonFX(Constants.RIGHT_MOTOR.CAN_ID);

    private final TalonFXConfiguration leftConfig = new TalonFXConfiguration();
    private final TalonFXConfiguration rightConfig = new TalonFXConfiguration();

    public Climber() {

        leftConfig.MotorOutput.withInverted(Constants.LEFT_MOTOR.INVERTED).withNeutralMode(NeutralModeValue.Brake);
        leftConfig.CurrentLimits.withStatorCurrentLimit(Constants.SUBSYSTEM_CONSTANTS.CURRENT_LIMIT).withStatorCurrentLimitEnable(true);
        leftMotor.getConfigurator().apply(leftConfig);

        rightConfig.MotorOutput.withInverted(Constants.RIGHT_MOTOR.INVERTED).withNeutralMode(NeutralModeValue.Brake);
        rightConfig.CurrentLimits.withStatorCurrentLimit(Constants.SUBSYSTEM_CONSTANTS.CURRENT_LIMIT).withStatorCurrentLimitEnable(true);
        rightMotor.getConfigurator().apply(rightConfig);

        leftConfig.Slot0.kS = Constants.SUBSYSTEM_CONSTANTS.KS;
        leftConfig.Slot0.kG = Constants.SUBSYSTEM_CONSTANTS.KG;
        leftConfig.Slot0.kV = Constants.SUBSYSTEM_CONSTANTS.KV;
        leftConfig.Slot0.kA = Constants.SUBSYSTEM_CONSTANTS.KA;
        leftConfig.Slot0.kP = Constants.SUBSYSTEM_CONSTANTS.KP;
        leftConfig.Slot0.kI = Constants.SUBSYSTEM_CONSTANTS.KI;
        leftConfig.Slot0.kD = Constants.SUBSYSTEM_CONSTANTS.KD;
        leftConfig.Slot0.GravityType = GravityTypeValue.Elevator_Static;
        leftConfig.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

        rightConfig.Slot0.kS = Constants.SUBSYSTEM_CONSTANTS.KS;
        rightConfig.Slot0.kG = Constants.SUBSYSTEM_CONSTANTS.KG;
        rightConfig.Slot0.kV = Constants.SUBSYSTEM_CONSTANTS.KV;
        rightConfig.Slot0.kA = Constants.SUBSYSTEM_CONSTANTS.KA;
        rightConfig.Slot0.kP = Constants.SUBSYSTEM_CONSTANTS.KP;
        rightConfig.Slot0.kI = Constants.SUBSYSTEM_CONSTANTS.KI;
        rightConfig.Slot0.kD = Constants.SUBSYSTEM_CONSTANTS.KD;
        rightConfig.Slot0.GravityType = GravityTypeValue.Elevator_Static;
        rightConfig.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

        leftConfig.MotionMagic.MotionMagicCruiseVelocity = Constants.SUBSYSTEM_CONSTANTS.MAX_VELOCITY;
        leftConfig.MotionMagic.MotionMagicAcceleration = Constants.SUBSYSTEM_CONSTANTS.MAX_ACCELERATION;

        rightConfig.MotionMagic.MotionMagicCruiseVelocity = Constants.SUBSYSTEM_CONSTANTS.MAX_VELOCITY;
        rightConfig.MotionMagic.MotionMagicAcceleration = Constants.SUBSYSTEM_CONSTANTS.MAX_ACCELERATION;
    }

    /**
     * gets average rotation (in mechanism rotations as a double) of the two motors
     * @return a double (in mechanism rotations)
     */
    public double getPositionAsAngle(){
        //Average the individual positions to get a more accurate position
        return (leftMotor.getPosition().getValueAsDouble()+rightMotor.getPosition().getValueAsDouble())/2;
    }

    /**
     * gets the linear position based on average of the two motors
     * @return a double (inches tho)
     */
    @Override
    public double getPosition(){
        //turns average angle of motors into distance from center of mechanism
        return rotationToInches(getPositionAsAngle());
    }
    
    @Override
    public void resetPosition() {
        leftMotor.setPosition(0);
        rightMotor.setPosition(0);
    }

    @Override
    public void setVoltage(double voltage) {
        leftMotor.setControl(voltageRequest.withOutput(voltage));
        rightMotor.setControl(voltageRequest.withOutput(voltage));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        
        return run(() -> {
                leftMotor.setControl(positionRequest.withPosition(goalPosition));
        }).withName("elevator.moveToCurrentGoal");
        
    }

    @Override
    public Command moveToPositionCommand(Supplier<Constants.SUBSYSTEM_CONSTANTS.CLIMBER_POSITION> goalPositionSupplier) {
        return moveToArbitraryPositionCommand(() -> goalPositionSupplier.get().value);
    }//line 178

    @Override
   public Command moveToArbitraryPositionCommand(Supplier<Double> goalPositionSupplier) {
        return Commands.sequence(
                runOnce(
                    () -> goalPosition = inchesToRotation(goalPositionSupplier.get())),
                moveToCurrentGoalCommand().until(this::atGoal)).withName("elevator.moveToArbitraryPosition");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Double> delta) {
        return moveToArbitraryPositionCommand(() -> goalPosition += inchesToRotation(delta.get()))
                .withName("elevator.movePositionDelta");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> goalPosition = 
        Constants.LEFT_MOTOR.positionSignal.getValueAsDouble()/2+
        0.5*Constants.RIGHT_MOTOR.positionSignal.getValueAsDouble()
        ).andThen(moveToCurrentGoalCommand()).withName("elevator.holdCurrentPositon");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(this::resetPosition).withName("elevator.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        //TODO figure out what should be multiplied to speed.get rather than 12 cuz 12 is random
        return runEnd(() -> setVoltage(12.0 * speed.get()), () -> setVoltage(0)).withName("elevator.setOverriddenSpeed");
    }

    @Override
    public Command coastMotorsCommand() {
        return runOnce(() -> setVoltage(0))
            .andThen(() -> {
                leftMotor.setNeutralMode(NeutralModeValue.Coast);
                rightMotor.setNeutralMode(NeutralModeValue.Coast);
            })
            .finallyDo((d) -> {
                leftMotor.setNeutralMode(NeutralModeValue.Brake);
                rightMotor.setNeutralMode(NeutralModeValue.Brake);
                goalPosition = getPositionAsAngle();
            }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
            .withName("elevator.coastMotorsCommand");
    }

    /**
     * Command that moves the climber up to the level height and back to middle position.
     * Repeats the specified number of times.
     */
    public Command repeattoMaxAndBackCommand(int times) { //Repeats toMaxAndBack the specified number of climb levels
        final int[] counter = {0};
        return Commands.sequence(
                moveToPositionCommand(() -> Constants.SUBSYSTEM_CONSTANTS.CLIMBER_POSITION.TOP), //Moving to level position; max_height
                moveToPositionCommand(() -> Constants.SUBSYSTEM_CONSTANTS.CLIMBER_POSITION.BOTTOM) //return to middle (starting) position
        ).repeatedly().until(() -> counter[0]++ == times)
                .withName("elevator.toMaxAndBack");
    }

}

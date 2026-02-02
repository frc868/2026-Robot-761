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
import frc.robot.Subsystems.AutoClimber.Constants;
import edu.wpi.first.wpilibj2.command.Commands;

public class AutoClimber extends SubsystemBase {

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
    private double goalPosition = 0;

    public boolean atGoal() {
        return EqualsUtil.epsilonEquals(getPosition(), goalPosition, Constants.SUBSYSTEM_CONSTANTS.TOLERANCE);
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
          

            public static enum CLIMBER_POSITION{

                ORIGIN(0.0);


                public final double value;

                private CLIMBER_POSITION(double v){
                    this.value = v;
                }
            }
        }


        public static final class ONLY_MOTOR{

            public static final int CAN_ID = 1;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
            public static StatusSignal<Angle> positionSignal;
            
        }
    }

    private final TalonFX onlyMotor = new TalonFX(Constants.ONLY_MOTOR.CAN_ID);

    private final TalonFXConfiguration onlyConfig = new TalonFXConfiguration();

    public AutoClimber() {

        onlyConfig.MotorOutput.withInverted(Constants.ONLY_MOTOR.INVERTED).withNeutralMode(NeutralModeValue.Brake);
        onlyConfig.CurrentLimits.withStatorCurrentLimit(Constants.SUBSYSTEM_CONSTANTS.CURRENT_LIMIT).withStatorCurrentLimitEnable(true);
        onlyMotor.getConfigurator().apply(onlyConfig);

        onlyConfig.Slot0.kS = Constants.SUBSYSTEM_CONSTANTS.KS;
        onlyConfig.Slot0.kG = Constants.SUBSYSTEM_CONSTANTS.KG;
        onlyConfig.Slot0.kV = Constants.SUBSYSTEM_CONSTANTS.KV;
        onlyConfig.Slot0.kA = Constants.SUBSYSTEM_CONSTANTS.KA;
        onlyConfig.Slot0.kP = Constants.SUBSYSTEM_CONSTANTS.KP;
        onlyConfig.Slot0.kI = Constants.SUBSYSTEM_CONSTANTS.KI;
        onlyConfig.Slot0.kD = Constants.SUBSYSTEM_CONSTANTS.KD;
        onlyConfig.Slot0.GravityType = GravityTypeValue.Elevator_Static; //NO IDEA WHAT THIS DOES AND IF ITS CORRECT
        onlyConfig.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

        onlyConfig.MotionMagic.MotionMagicCruiseVelocity = Constants.SUBSYSTEM_CONSTANTS.MAX_VELOCITY;
        onlyConfig.MotionMagic.MotionMagicAcceleration = Constants.SUBSYSTEM_CONSTANTS.MAX_ACCELERATION;
    }
    /**
     * Gets the position of the mechanism. 0 should be at the lowest movement point,
     * and the position should increase as the mechanism moves up.
     * 
     * @return the position of the mechanism, in meters
     */
    public double getPosition(){
        //Average the individual positions to get a more accurate position
        return onlyMotor.getPosition().getValueAsDouble();
    }
    /**
     * Resets the position of the mechanism to a specific value (this should be the
     * position of a hard stop).
     */
    public void resetPosition() {
        onlyMotor.setPosition(0);
    }
    /**
     * Explicit function to set the voltage of the motors attached to the linear
     * mechanism,
     * should handle safeties and clamping here.
     * 
     * @param voltage the voltage to apply to the motors, [-12, 12]
     */
    public void setVoltage(double voltage) {
        // TODO Auto-generated method stub
        onlyMotor.setControl(voltageRequest.withOutput(voltage));
    }
    /**
     * Creates a command that continuously applies voltage to the motor controllers
     * to move them to the currently set goal.
     * 
     * @return the command
     */
    public Command moveToCurrentGoalCommand() {
        
        return run(() -> {
                onlyMotor.setControl(positionRequest.withPosition(goalPosition));
        }).withName("elevator.moveToCurrentGoal");
        
    }
    /**
     * Creates a command that sets the current goal position to the setpoint, and
     * cancels once the mechanism has reached that goal.
     * 
     * @apiNote use {@code moveToCurrentGoalCommand()} internally to avoid code
     *          duplication
     * 
     * @param goalPositionSupplier a supplier of an instance of the setpoint enum
     * @return the command
     */
    public Command moveToPositionCommand(Supplier goalPositionSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'moveToPositionCommand'");
    }//line 178
    /**
     * Creates a command that sets the current goal position to the setpoint, and
     * cancels once the mechanism has reached that goal.
     * 
     * @apiNote use {@code moveToCurrentGoalCommand()} internally to avoid code
     *          duplication
     * 
     * @param goalPositionSupplier a supplier of a position to move to
     * @return the command
     */
    public Command moveToArbitraryPositionCommand(Supplier<Double> goalPositionSupplier) {
        return Commands.sequence(
                runOnce(() -> goalPosition = goalPositionSupplier.get()),
                moveToCurrentGoalCommand().until(this::atGoal)).withName("elevator.moveToArbitraryPosition");
    }
    /**
     * Creates a command that sets the current goal position to the setpoint plus
     * the delta (if a delta of 0.1 is set, the linear mechanism should move up
     * 10cm), and
     * cancels once the mechanism has reached that goal.
     * 
     * @apiNote use {@code moveToCurrentGoalCommand()} internally to avoid code
     *          duplication
     * 
     * @param delta a supplier of a delta to move
     * @return the command
     */
    public Command movePositionDeltaCommand(Supplier<Double> delta) {
        return moveToArbitraryPositionCommand(() -> goalPosition += delta.get())
                .withName("elevator.movePositionDelta");
    }
    /**
     * Creates a command that sets the goal to the current position, and moves to
     * that goal until cancelled.
     * 
     * @return the command
     */
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> goalPosition = Constants.ONLY_MOTOR.positionSignal.getValueAsDouble()).andThen(moveToCurrentGoalCommand()).withName("elevator.holdCurrentPositon");
    }
    /**
     * Creates an instantaneous command that resets the position of the linear
     * mechanism.
     * 
     * @return the command
     */
    public Command resetPositionCommand() {
        return runOnce(this::resetPosition).withName("elevator.resetPosition");
    }

    /**
     * Creates a command that manually sets the speed of the mechanism. Useful for
     * overriding PID control.
     * 
     * @apiNote use {@code setVoltage()} internally in order to maintain safeties
     *          and clamping
     * 
     * @param speed the speed [-1,1]
     * @return the command
     */
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(12.0 * speed.get()), () -> setVoltage(0)).withName("elevator.setOverriddenSpeed");
    }
    /**
     * Creates a command stops the motor and sets it to coast mode, to allow for
     * moving the mechanism manually.
     * 
     * @apiNote use
     *          {@code .withInterruptBehavior(InterruptionBehavior.kCancelIncoming)}
     *          for safety
     * @return the command
     */
    public Command coastMotorsCommand() {
        return runOnce(() -> setVoltage(0))
            .andThen(() -> {
                onlyMotor.setNeutralMode(NeutralModeValue.Coast);
            })
            .finallyDo((d) -> {
                onlyMotor.setNeutralMode(NeutralModeValue.Brake);
                goalPosition = getPosition();
            }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
            .withName("elevator.coastMotorsCommand");
    }

}

package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.units.Units;

import com.techhounds.houndutil.houndlib.subsystems.BaseLinearMechanism;
import com.techhounds.houndutil.houndlog.SignalManager;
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
import frc.robot.subsystems.AutoClimber.Constants;
import edu.wpi.first.wpilibj2.command.Commands;

import edu.wpi.first.units.measure.Distance;

@LoggedObject
public class AutoClimber extends SubsystemBase implements BaseLinearMechanism<Constants.SUBSYSTEM_CONSTANTS.CLIMBER_POSITION> {

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
    /** 
     * the goal position in Meters (as a double)
    */
    private Distance goalPosition = Units.Meters.of(0.0);

    /**
     * checks if it is at goal, with tolerance of TOLERANCE (error margin cuz its not perfect). Goal and current pos are both angles as mechanism rotations
     * 
     */
    public boolean atGoal() {
        return EqualsUtil.epsilonEquals(getPositionAsAngle(), goalPosition.magnitude(), Constants.SUBSYSTEM_CONSTANTS.TOLERANCE);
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
             * a higher number means it goes up farther for less spin
             */
            public static final double RATIO_FROM_ROTATIONS_TO_METERS = 2.0;

            /**
             * climber position in rotations
             */
            public static enum CLIMBER_POSITION{
                //TODO i dont think this enum is correct
                //in meters
                BOTTOM(0.0),
                TOP(1.0);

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
    }

    private final TalonFX leftMotor = new TalonFX(Constants.LEFT_MOTOR.CAN_ID);

    private final TalonFXConfiguration leftConfig = new TalonFXConfiguration();
    public AutoClimber() {

        leftMotor.getClosedLoopReference().setUpdateFrequency(50);
        leftMotor.getClosedLoopReferenceSlope().setUpdateFrequency(50);

        SignalManager.register("left motor autoclimber.java can bus",  leftMotor.getPosition(),  leftMotor.getVelocity(),  leftMotor.getAcceleration(),  leftMotor.getMotorVoltage());

        leftConfig.MotorOutput.withInverted(Constants.LEFT_MOTOR.INVERTED).withNeutralMode(NeutralModeValue.Brake);
        leftConfig.CurrentLimits.withStatorCurrentLimit(Constants.SUBSYSTEM_CONSTANTS.CURRENT_LIMIT).withStatorCurrentLimitEnable(true);
        leftMotor.getConfigurator().apply(leftConfig);

        leftConfig.Slot0.kS = Constants.SUBSYSTEM_CONSTANTS.KS;
        leftConfig.Slot0.kG = Constants.SUBSYSTEM_CONSTANTS.KG;
        leftConfig.Slot0.kV = Constants.SUBSYSTEM_CONSTANTS.KV;
        leftConfig.Slot0.kA = Constants.SUBSYSTEM_CONSTANTS.KA;
        leftConfig.Slot0.kP = Constants.SUBSYSTEM_CONSTANTS.KP;
        leftConfig.Slot0.kI = Constants.SUBSYSTEM_CONSTANTS.KI;
        leftConfig.Slot0.kD = Constants.SUBSYSTEM_CONSTANTS.KD;
        leftConfig.Slot0.GravityType = GravityTypeValue.Elevator_Static;
        leftConfig.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

        leftConfig.MotionMagic.MotionMagicCruiseVelocity = Constants.SUBSYSTEM_CONSTANTS.MAX_VELOCITY;
        leftConfig.MotionMagic.MotionMagicAcceleration = Constants.SUBSYSTEM_CONSTANTS.MAX_ACCELERATION;
    }

    /**
     * gets average rotation (in mechanism rotations as a double) of the two motors
     * @return a double (in mechanism rotations)
     */
    public double getPositionAsAngle(){
        //Average the individual positions to get a more accurate position
        return leftMotor.getPosition().getValueAsDouble();
    }

    @Override
    public Distance getPosition(){
        //turns average angle of motors into distance from center of mechanism
        return Units.Meter.of(getPositionAsAngle() * Constants.SUBSYSTEM_CONSTANTS.RATIO_FROM_ROTATIONS_TO_METERS);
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
        }).withName("elevator.moveToCurrentGoal");
        
    }

    @Override
    public Command moveToPositionCommand(Supplier<Constants.SUBSYSTEM_CONSTANTS.CLIMBER_POSITION> goalPositionSupplier) {
        return moveToArbitraryPositionCommand(() -> Units.Meters.of(goalPositionSupplier.get().value));
    }//line 178

    @Override
   public Command moveToArbitraryPositionCommand(Supplier<Distance> goalPositionSupplier) {
        return Commands.sequence(
                runOnce(
                    () -> goalPosition = goalPositionSupplier.get()),
                moveToCurrentGoalCommand().until(this::atGoal)).withName("elevator.moveToArbitraryPosition");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier<Distance> delta) {
        return moveToArbitraryPositionCommand(() -> goalPosition = Units.Meter.of(goalPosition.magnitude() + delta.get().magnitude()))
                .withName("elevator.movePositionDelta");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        return runOnce(() -> goalPosition = Units.Meter.of(
        Constants.LEFT_MOTOR.positionSignal.getValueAsDouble()
        )
        ).andThen(moveToCurrentGoalCommand()).withName("elevator.holdCurrentPositon");
    }

    @Override
    public Command resetPositionCommand() {
        return runOnce(this::resetPosition).withName("elevator.resetPosition");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        //TODO figure out what should be multiplied to speed.get rather than 12 cuz 12 is random
        return runEnd(() -> setVoltage(Units.Volt.of(12.0 * speed.get())), () -> setVoltage(Units.Volt.of(0))).withName("elevator.setOverriddenSpeed");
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
            .withName("elevator.coastMotorsCommand");
    }

    /**
     * Command that moves the climber up to the level height and back to middle position.
     * Repeats the specified number of times.
     */
    public Command repeattoMaxAndBackCommand(int times) { //Repeats toMaxAndBack the specified number of climb levels
        final int[] counter = {0};
        return Commands.sequence(
                moveToPositionCommand(() -> Constants.SUBSYSTEM_CONSTANTS.CLIMBER_POSITION.TOP), //Moving to top position
                moveToPositionCommand(() -> Constants.SUBSYSTEM_CONSTANTS.CLIMBER_POSITION.BOTTOM) //return to bottom (starting) position
        ).repeatedly().until(() -> counter[0]++ == times)
                .withName("elevator.toMaxAndBack");
    }

}

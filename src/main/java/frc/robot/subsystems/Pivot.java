package frc.robot.subsystems;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.PositionTracker;
import com.techhounds.houndutil.houndlib.subsystems.BasePivot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;

public class Pivot extends SubsystemBase implements BasePivot<frc.robot.subsystems.Pivot.Constants.Position> {

    public static final class Constants {
        public static final InvertedValue INVERTED_VALUE = InvertedValue.Clockwise_Positive;

        public static final double CURRENT_LIMIT = 0;

        public static final double POSITION_TOLERANCE = 0.0;

        public static final int CAN_ID = 1;

        public static enum Position {
        L1(0.0),
        L2(0.0); // TODO
        public final double position;

            private Position(final double position) {
                this.position = position;
            }
        }
    
     public static final class FEEDFORWARD {
            /** Voltage required to overcome gravity. */
            public static final double kG = 0; // TODO find good value
            /** Voltage required to overcome motor's static friction. */
            public static final double kS = 0; // TODO find good value
            /** Voltage required to maintain constant velocity on motor. */
            public static final double kV = 0; // TODO find good value
            /** Voltage required to induce a given acceleration on motor. */
            public static final double kA = 0; // TODO find good value
        }

     public static final class MM {
            /** Proportional term constant which drives error to zero proportionally. */
            public static final double kP = 0; // TODO find good value
            /** Voltage required to overcome motor's static friction. */
            public static final double kI = 0; // TODO find good value
            /** Voltage required to maintain constant velocity on motor. */
            public static final double kD = 0; // TODO find good value
        }

    public static final class MOTIONMAGIC {
            /** Target cruise velocity along course of motion. */
            public static final double CRUISE_VELOCITY = 0; // TODO
            /** Target acceleration of beginning and end of course of motion. */
            public static final double ACCELERATION = 0; // TODO
            /** Target jerk along course of motion. */
            public static final double JERK = 0; // TODO
        }
    }

    private final TalonFX motor = new TalonFX(Constants.CAN_ID);
    private final TalonFXConfiguration motorConfigs = new TalonFXConfiguration();

     /**
     * Request object for motor voltage according to Motion Magic motion profile.
     */
    private final MotionMagicVoltage motionMagicVoltageRequest = new MotionMagicVoltage(Constants.Position.L1.position);
    /** Request object for setting elevator motors' voltage directly. */
    private final VoltageOut voltageRequest = new VoltageOut(0);
    /** Request object for stopping the motor. */
    private final NeutralOut stopRequest = new NeutralOut();

    private PositionTracker positionTracker;

    private boolean initialized = false;

    public Pivot(PositionTracker positionTracker) {
        motorConfigs.MotorOutput.Inverted = Constants.INVERTED_VALUE;
        motorConfigs.CurrentLimits.SupplyCurrentLimit = Constants.CURRENT_LIMIT;

        motorConfigs.Slot0.kS = frc.robot.subsystems.Pivot.Constants.FEEDFORWARD.kS;
        motorConfigs.Slot0.kG = frc.robot.subsystems.Pivot.Constants.FEEDFORWARD.kG;
        motorConfigs.Slot0.kV = frc.robot.subsystems.Pivot.Constants.FEEDFORWARD.kV;
        motorConfigs.Slot0.kA = frc.robot.subsystems.Pivot.Constants.FEEDFORWARD.kA;
        motorConfigs.Slot0.kP = frc.robot.subsystems.Pivot.Constants.MM.kP;
        motorConfigs.Slot0.kI = frc.robot.subsystems.Pivot.Constants.MM.kI;
        motorConfigs.Slot0.kD = frc.robot.subsystems.Pivot.Constants.MM.kD;

        motorConfigs.MotionMagic.MotionMagicCruiseVelocity = frc.robot.subsystems.Pivot.Constants.MOTIONMAGIC.CRUISE_VELOCITY;
        motorConfigs.MotionMagic.MotionMagicAcceleration = frc.robot.subsystems.Pivot.Constants.MOTIONMAGIC.ACCELERATION;
        motorConfigs.MotionMagic.MotionMagicJerk = frc.robot.subsystems.Pivot.Constants.MOTIONMAGIC.JERK;

        motor.getConfigurator().apply(motorConfigs);

        motor.setNeutralMode(NeutralModeValue.Brake);
    }

    public ControlRequest outputRequestWithSafeties(ControlRequest controlRequest) {
        if (!initialized) {
            return stopRequest;
        }
        return controlRequest;
    }

    public boolean atGoal() {
        return Math.abs(getPosition() - motionMagicVoltageRequest.Position) < Constants.POSITION_TOLERANCE;
    }

    @Override
    public double getPosition() {        
        // TODO Auto-generated method stub
        return motor.getPosition().getValueAsDouble();
    }

    @Override
    public void resetPosition() {
        motor.setPosition(frc.robot.subsystems.Pivot.Constants.Position.L1.position);
    }

    @Override
    public void setVoltage(double voltage) {
        motor.setControl(outputRequestWithSafeties(voltageRequest.withOutput(voltage)));
    }

    @Override
    public Command moveToCurrentGoalCommand() {
        return run(() -> motor.setControl(outputRequestWithSafeties(
                motionMagicVoltageRequest.withPosition(motionMagicVoltageRequest.Position).withEnableFOC(true))))
                .until(this::atGoal).withName("Pivot.moveToCurrentGoalCommand");
    }

    @Override
    public Command movePositionDeltaCommand(Supplier delta) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'movePositionDeltaCommand'");
    }

    @Override
    public Command holdCurrentPositionCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'holdCurrentPositionCommand'");
    }

    @Override
    public Command resetPositionCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'resetPositionCommand'");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier speed) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setOverridenSpeedCommand'");
    }

    @Override
    public Command coastMotorsCommand() {
        return runOnce(motor::stopMotor).andThen(()-> {
            motor.setNeutralMode(NeutralModeValue.Coast);
        }).finallyDo(()->{
            motor.setNeutralMode(NeutralModeValue.Brake);
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("Pivot.coastMotorsCommand");
    }

    @Override
    public Command moveToPositionCommand(Supplier<frc.robot.subsystems.Pivot.Constants.Position> goalPositionSupplier) {
        return moveToArbitraryPositionCommand(() -> goalPositionSupplier.get().position)
                .withName("Pivot.moveToPositionCommand");
    }

    @Override
    public Command moveToArbitraryPositionCommand(Supplier<Double> goalPositionSupplier) {
        return Commands.sequence(
                runOnce(() -> motor
                        .setControl(outputRequestWithSafeties(motionMagicVoltageRequest
                                .withPosition(goalPositionSupplier.get()).withEnableFOC(true)))),
                moveToCurrentGoalCommand()).withName("Pivot.moveToArbitraryPositionCommand");
    }
}
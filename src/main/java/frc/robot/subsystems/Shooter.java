package frc.robot.subsystems;

import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.units.Units.Second;

import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;

import com.techhounds.houndutil.houndlib.subsystems.BaseFlywheel;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Acceleration;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.subsystems.Shooter.Constants.LEFT_MOTOR;
import frc.robot.subsystems.Shooter.Constants.MOTION_MAGIC;
import frc.robot.subsystems.Shooter.Constants.RIGHT_MOTOR;

import static frc.robot.subsystems.Shooter.Constants.*;

@LoggedObject
public class Shooter extends SubsystemBase implements BaseFlywheel {

    public static final class Constants {

        public static final double CURRENT_LIMIT = 40.0;

        public static final class LEFT_MOTOR {
            public static final int CAN_ID = 15;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
        }

        public static final class RIGHT_MOTOR {
            public static final int CAN_ID = 16;
            public static final InvertedValue INVERTED = InvertedValue.CounterClockwise_Positive;
        }

        public static final class MOTION_MAGIC {
            private static final double kS = 0.235;
            //6.57309 rps for 1 voltage
            //.1521
            private static final double kV = 0.1541; //voltage for 1 rps
            private static final double kG = 0.0;
            private static final double kA = 0.0;

            private static final double kP = 0.3;
            private static final double kI = 0.0;
            private static final double kD = 0.0;

            private static final double MAX_ACCELERATION = 20.0;
            private static final double MAX_VELOCITY = 80.0;
            private static final double JERK = 10.0;
        }

        private static final double GEAR_RATIO = 9.0 / 7.0;

        public static enum Velocity {
            LOW(50),
            MEDIUM(60),
            HIGH(70),
            REVERSE(-5.0);

            public final AngularVelocity value;

            private Velocity(double rotationsPerSecond) {
                this.value = Units.RotationsPerSecond.of(rotationsPerSecond);
            }
        }
    }

    private final StatusSignal<AngularVelocity> leftVelocitySignal;
    private final StatusSignal<AngularVelocity> rightVelocitySignal;

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withEnableFOC(true);
    @Log
    private TalonFX leftMotor = new TalonFX(LEFT_MOTOR.CAN_ID);
    @Log
    private TalonFX rightMotor = new TalonFX(RIGHT_MOTOR.CAN_ID);

    private TalonFXConfiguration leftConfig = new TalonFXConfiguration();
    private TalonFXConfiguration rightConfig = new TalonFXConfiguration();

    public Shooter(Music music) {
        leftMotor.getClosedLoopReference().setUpdateFrequency(50);
        leftMotor.getClosedLoopReferenceSlope().setUpdateFrequency(50);
        rightMotor.getClosedLoopReference().setUpdateFrequency(50);
        rightMotor.getClosedLoopReferenceSlope().setUpdateFrequency(50);

        SignalManager.register("left motor shooter.java can bus", leftMotor.getPosition(), leftMotor.getVelocity(),
                leftMotor.getAcceleration(), leftMotor.getMotorVoltage());
        SignalManager.register("right motor shooter.java can bus", rightMotor.getPosition(), rightMotor.getVelocity(),
                rightMotor.getAcceleration(), rightMotor.getMotorVoltage());

        leftConfig.MotorOutput
                .withInverted(LEFT_MOTOR.INVERTED)
                .withNeutralMode(NeutralModeValue.Coast);
        leftConfig.CurrentLimits
                .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
                .withStatorCurrentLimitEnable(true);

        leftConfig.Slot0.kS = MOTION_MAGIC.kS;
        leftConfig.Slot0.kG = MOTION_MAGIC.kG;
        leftConfig.Slot0.kV = MOTION_MAGIC.kV;
        leftConfig.Slot0.kA = MOTION_MAGIC.kA;
        leftConfig.Slot0.kP = MOTION_MAGIC.kP;
        leftConfig.Slot0.kI = MOTION_MAGIC.kI;
        leftConfig.Slot0.kD = MOTION_MAGIC.kD;

        leftConfig.MotionMagic.MotionMagicAcceleration = MOTION_MAGIC.MAX_ACCELERATION;
        leftConfig.MotionMagic.MotionMagicCruiseVelocity = MOTION_MAGIC.MAX_VELOCITY;
        leftConfig.MotionMagic.MotionMagicJerk = MOTION_MAGIC.JERK;

        rightConfig.MotorOutput
                .withInverted(LEFT_MOTOR.INVERTED)
                .withNeutralMode(NeutralModeValue.Coast);
        rightConfig.CurrentLimits
                .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
                .withStatorCurrentLimitEnable(true);

        rightConfig.Slot0.kS = MOTION_MAGIC.kS;
        rightConfig.Slot0.kG = MOTION_MAGIC.kG;
        rightConfig.Slot0.kV = MOTION_MAGIC.kV;
        rightConfig.Slot0.kA = MOTION_MAGIC.kA;
        rightConfig.Slot0.kP = MOTION_MAGIC.kP;
        rightConfig.Slot0.kI = MOTION_MAGIC.kI;
        rightConfig.Slot0.kD = MOTION_MAGIC.kD;
        rightConfig.MotionMagic.MotionMagicAcceleration = MOTION_MAGIC.MAX_ACCELERATION;
        rightConfig.MotionMagic.MotionMagicCruiseVelocity = MOTION_MAGIC.MAX_VELOCITY;
        rightConfig.MotionMagic.MotionMagicJerk = MOTION_MAGIC.JERK;

        leftConfig.Feedback
                .withSensorToMechanismRatio(Constants.GEAR_RATIO);
        rightConfig.Feedback
                .withSensorToMechanismRatio(Constants.GEAR_RATIO);

        leftMotor.getConfigurator().apply(leftConfig);
        rightMotor.getConfigurator().apply(rightConfig);

        leftVelocitySignal = leftMotor.getVelocity();
        rightVelocitySignal = rightMotor.getVelocity();

        music.addInstrument(leftMotor);
        music.addInstrument(rightMotor);
    }

    public void stop() {
        leftMotor.stopMotor();
        rightMotor.stopMotor();
    }

    @Override
    public void setVoltage(Voltage voltage) {
        // Creates variable from parameter making it a double
        double volts = MathUtil.clamp(voltage.in(Volts), -12.0, 12.0);
        leftMotor.setControl(voltageRequest.withOutput(volts));
        rightMotor.setControl(voltageRequest.withOutput(volts));
    }

    @Override
    public AngularVelocity getVelocity() {
        return RadiansPerSecond.of(leftVelocitySignal.getValue().in(RadiansPerSecond));
    }

    @Override
    public Command spinAtVelocityCommand(Supplier<AngularVelocity> goalVelocitySupplier) {
        return run(() -> {
            leftMotor.setControl(velocityRequest.withVelocity(goalVelocitySupplier.get()));
            rightMotor.setControl(velocityRequest.withVelocity(goalVelocitySupplier.get()));
        }).withName("shooter.spinAtVelocity");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(
                () -> {
                    double value = MathUtil.applyDeadband(speed.get(), 0.05);
                    setVoltage(Volts.of(12.0 * value));
                },
                () -> setVoltage(Volts.of(0.0))).withName("shooter.setOverriddenSpeed");
    }

    @Override
    public Command coastMotorsCommand() {
        return runOnce(() -> stop())
                .andThen(() -> {
                    leftMotor.setNeutralMode(NeutralModeValue.Coast);
                    rightMotor.setNeutralMode(NeutralModeValue.Coast);
                }).finallyDo((d) -> {
                    leftMotor.setNeutralMode(NeutralModeValue.Brake);
                    rightMotor.setNeutralMode(NeutralModeValue.Brake);
                    // interuption behavior doesnt let the subsystem move if another command wants
                    // it to
                }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
                .withName("elevator.coastMotors");
    }

    // ADDED JONNY SYSID FOR SHOOTER

    /**
     * This is the SysID routine for the intake
     * It uses the SysIdRoutine class from WPILib to run the SysID routines
     **/
    private SysIdRoutine sysIdRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(
                    null,
                    Volts.of(4),
                    Second.of(5),
                    (state) -> SignalLogger.writeString("state", state.toString())),
            new SysIdRoutine.Mechanism(
                    voltage -> setVoltage(voltage),
                    null,
                    this));

    /**
     * This Command runs the quasistatic SysID routine
     * 
     * @param direction: The direction to run the routine in (forward or reverse)
     * @return Command to run the quasistatic SysID routine
     **/
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction);
    }

    /**
     * This Command runs the dynamic SysID routine
     * 
     * @param direction: The direction to run the routine in (forward or reverse)
     * @return Command to run the dynamic SysID routine
     */
    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction);
    }

    public Command setVoltageCommand(Voltage voltage) {
        return startEnd(() -> {
            System.out.println("Running rollers");
            leftMotor.setControl(voltageRequest.withOutput(voltage));
            rightMotor.setControl(voltageRequest.withOutput(voltage));

        }, () -> {
            stop();
        }).withName("Feeder.runRollersCommand");
    }

}
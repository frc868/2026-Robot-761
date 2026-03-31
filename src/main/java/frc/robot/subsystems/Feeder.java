package frc.robot.subsystems;

import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;

import com.techhounds.houndutil.houndlib.subsystems.BaseFlywheel;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Units;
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

import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.Feeder.Constants.*;

@LoggedObject
public class Feeder extends SubsystemBase implements BaseFlywheel {

    public static final class Constants {

        public static final int CAN_ID = 13;
        public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
        public static final double CURRENT_LIMIT = 40.0;

        public static final double kS = 0.3;
        public static final double kV = 0.137; // voltage for 1 rps
        public static final double kG = 0.0;
        public static final double kA = 0.0;
        public static final double kP = 0.2;
        public static final double kI = 0.0;
        public static final double kD = 0.0;
        public static final double MAX_ACCELERATION = 20000.0;
        public static final double MAX_VELOCITY = 80000.0;

        public static final double GEAR_RATIO = 9.0 / 7.0;

        public static final AngularVelocity NORMAL = Units.RotationsPerSecond.of(20.0);

        // Possibly cant use cuz houndutil
        public static enum Velocity {
            LOW(50),
            MEDIUM(60),
            HIGH(70),
            NORMAL(50),
            REVERSE(-5.0);

            public final AngularVelocity value;

            private Velocity(double rotationsPerSecond) {
                this.value = Units.RotationsPerSecond.of(rotationsPerSecond);
            }
        }
    }

    public static Object Velocity;

    private final VoltageOut voltageRequest = new VoltageOut(0)
            .withEnableFOC(true)
            .withUseTimesync(true);

    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0)
            .withEnableFOC(true);

    @Log
    private TalonFX motor = new TalonFX(CAN_ID, "canivore");

    private TalonFXConfiguration motorConfig = new TalonFXConfiguration();
    private final SysIdRoutine sysIdRoutine;
    /** The mutable voltage used when running a SysId routine */
    private final MutVoltage sysIdAppliedVoltageMeasure = Volts.mutable(0);
    /** The mutable position used when running a SysId routine */
    private final MutAngle sysIdPositionMeasure = Rotations.mutable(0);
    /** The mutable velocity used when running a SysId routine */
    private final MutAngularVelocity sysIdVelocityMeasure = RotationsPerSecond.mutable(0);

    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    private final StatusSignal<Voltage> voltageSignal;

    public Feeder(Music music) {

        motorConfig.MotorOutput
                .withInverted(INVERTED)
                .withNeutralMode(NeutralModeValue.Coast);
        motorConfig.CurrentLimits
                .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
                .withStatorCurrentLimitEnable(true);

        motorConfig.Slot0.kS = kS;
        motorConfig.Slot0.kG = kG;
        motorConfig.Slot0.kV = kV;
        motorConfig.Slot0.kA = kA;
        motorConfig.Slot0.kP = kP;
        motorConfig.Slot0.kI = kI;
        motorConfig.Slot0.kD = kD;

        motorConfig.MotionMagic.MotionMagicAcceleration = MAX_ACCELERATION;
        motorConfig.MotionMagic.MotionMagicCruiseVelocity = MAX_VELOCITY;

        motorConfig.Feedback
                .withSensorToMechanismRatio(Constants.GEAR_RATIO);

        motor.getConfigurator().apply(motorConfig);

        velocitySignal = motor.getVelocity();
        accelerationSignal = motor.getAcceleration();
        voltageSignal = motor.getMotorVoltage();

        SignalManager.register("canivore", voltageSignal, accelerationSignal,
                velocitySignal);

        sysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(Volts.of(1).per(Second), Volts.of(7), Seconds.of(10),
                        (state) -> SignalLogger.writeString("state", state.toString())),
                new SysIdRoutine.Mechanism(
                        (Voltage volts) -> setVoltage(volts),
                        log -> {
                            log.motor("shooter_motors")
                                    .voltage(sysIdAppliedVoltageMeasure.mut_replace(voltageSignal.getValueAsDouble(),
                                            Volts))
                                    .angularPosition(sysIdPositionMeasure.mut_replace(
                                            motor.getPosition().getValue().in(Rotations),
                                            Rotations))
                                    .angularVelocity(sysIdVelocityMeasure.mut_replace(velocitySignal.getValueAsDouble(),
                                            RotationsPerSecond));
                        },
                        this));

        music.addInstrument(motor, 4);
    }

    public void stop() {
        motor.stopMotor();
    }

    @Override
    public void setVoltage(Voltage voltage) {
        // Creates variable from parameter making it a double
        double volts = MathUtil.clamp(voltage.in(Units.Volts), -12.0, 12.0);
        motor.setControl(voltageRequest.withOutput(volts));
    }

    @Override
    public AngularVelocity getVelocity() {
        return Units.RadiansPerSecond.of(velocitySignal.getValue().in(Units.RadiansPerSecond));
    }

    @Override
    public Command spinAtVelocityCommand(Supplier<AngularVelocity> goalVelocitySupplier) {
        return runEnd(() -> {
            motor.setControl(velocityRequest.withVelocity(goalVelocitySupplier.get()));
        },
                () -> stop())
                .withName("Feeder.spinAtVelocityCommand");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(
                () -> {
                    double value = MathUtil.applyDeadband(speed.get(), 0.05);
                    motor.setControl(voltageRequest.withOutput(value * 12));
                },
                () -> stop())
                .withName("Feeder.setOverridenSpeedCommand");
    }

    @Override
    public Command coastMotorsCommand() {
        return runOnce(() -> stop())
                .andThen(() -> {
                    motor.setNeutralMode(NeutralModeValue.Coast);
                }).finallyDo((d) -> {
                    motor.setNeutralMode(NeutralModeValue.Brake);

                }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
                .withName("elevator.coastMotors");
    }

    public Command setVoltageCommand(Supplier<Voltage> voltage) {
        return startEnd(() -> {
            motor.setControl(voltageRequest.withOutput(voltage.get()));

        }, () -> {
            stop();
        }).withName("Feeder.runRollersCommand");
    }

    public Command runRollersCommand() {
        return startEnd(() -> {
            motor.setControl(voltageRequest.withOutput(12 * 0.5));
        }, () -> {
            stop();
        }).withName("Intake.runRollersCommand");
    }

    public Command reverseRollersCommand() {
        return startEnd(() -> {
            motor.setControl(voltageRequest.withOutput(12 * -0.5));
        }, () -> {
            stop();
        }).withName("Intake.reverseRollersCommand");
    }

    /**
     * A command to run the WPILib System Identification routine quasistatically in
     * the desired direction
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdQuasistaticCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction).withName("shooter.sysIdQuasistatic");
    }

    /**
     * A command to run the WPILib System Identification routine dynamically in the
     * desired direction
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdDynamicCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction).withName("shooter.sysIdDynamic");
    }
}
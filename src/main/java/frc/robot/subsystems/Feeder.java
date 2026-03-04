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
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;

import com.techhounds.houndutil.houndlib.subsystems.BaseFlywheel;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static frc.robot.subsystems.Feeder.Constants.*;

@LoggedObject
public class Feeder extends SubsystemBase implements BaseFlywheel {

    public static final class Constants {

        public static final int CAN_ID = 13;
        public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
        public static final double CURRENT_LIMIT = 40.0;

        public static final double kS = 0.0;
        public static final double kV = 0.0; // voltage for 1 rps
        public static final double kG = 0.0;
        public static final double kA = 0.0;
        public static final double kP = 0.0;
        public static final double kI = 0.0;
        public static final double kD = 0.0;
        public static final double MAX_ACCELERATION = 20.0;
        public static final double MAX_VELOCITY = 80.0;
        public static final double JERK = 10.0;

        public static final double GEAR_RATIO = 9.0 / 7.0;

        public static final AngularVelocity NORMAL = Units.RotationsPerSecond.of(20.0);

        // Possibly cant use cuz houndutil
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

    public static Object Velocity;

    private final VoltageOut voltageRequest = new VoltageOut(0)
    .withEnableFOC(true)
    .withUseTimesync(true);
    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0)
            .withEnableFOC(true);
    @Log
    private TalonFX motor = new TalonFX(CAN_ID, "canivore");

    private TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    private final StatusSignal<Voltage> voltageSignal;

    public Feeder() {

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
        motorConfig.MotionMagic.MotionMagicJerk = JERK;

        motorConfig.Feedback
                .withSensorToMechanismRatio(Constants.GEAR_RATIO);

        motor.getConfigurator().apply(motorConfig);

        velocitySignal = motor.getVelocity();
        accelerationSignal = motor.getAcceleration();
        voltageSignal = motor.getMotorVoltage();

        SignalManager.register("canivore", voltageSignal, accelerationSignal,
                velocitySignal);

    }

    public void stop() {
        motor.stopMotor();
    }

    @Override
    public void setVoltage(Voltage voltage) {
        // Creates variable from parameter making it a double
        double volts = MathUtil.clamp(voltage.in(Volts), -12.0, 12.0);
        motor.setControl(voltageRequest.withOutput(volts));
    }

    @Override
    public AngularVelocity getVelocity() {
        return RadiansPerSecond.of(velocitySignal.getValue().in(RadiansPerSecond));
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
                    motor.setControl(voltageRequest.withOutput(value));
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
                    // interuption behavior doesnt let the subsystem move if another command wants
                    // it to
                }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
                .withName("elevator.coastMotors");
    }

    public Command setVoltageCommand(Voltage voltage) {
        return startEnd(() -> {
            System.out.println("Running rollers");
            motor.setControl(voltageRequest.withOutput(voltage));

        }, () -> {
            stop();
        }).withName("Feeder.runRollersCommand");
    }

}
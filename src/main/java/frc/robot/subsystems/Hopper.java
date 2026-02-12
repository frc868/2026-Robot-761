package frc.robot.subsystems;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseIntake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Feeder.Constants.VOLTAGE;
import frc.robot.subsystems.Hopper.Constants.Voltage;

import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.Hopper.Constants.*;

import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

@LoggedObject
public class Hopper extends SubsystemBase implements BaseIntake {
    public static final class Constants {
        /** Voltage constants for forward and reverse */
        public static enum Voltage {
            NORMAL(6.0),
            REVERSE(-6.0);

            public final double value;

            private Voltage(double value) {
                this.value = value;
            }
        }

        /** Hopper motor is in Slot 12 on the CAN Bus. */
        public static final int CAN_ID = 12;
        /** Current limit in amps. DON'T SET THIS ABOVE 40. */
        public static final double CURRENT_LIMIT = 40;
        /**
         * Whether the motor should go clockwise (forward) or counterclockwise (reverse)
         */
        public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;

        /** Static friction override voltage */
        public static final double kS = 0.0; // Placeholder
        /** Velocity maintenance voltage */
        public static final double kV = 0.0; // Placeholder
        /** Acceleration induction voltage */
        public static final double kA = 0.0; // Placeholder
        /** Motion intensity */
        public static final double kP = 0.0; // Placeholder
        /** Motion change dampening */
        public static final double kD = 0.0; // Placeholder
        /** Motion profile max acceleration */
        public static final double MAX_ACCELERATION = 0.0; // Placeholder
        /** Motion profile max change */
        public static final double MAX_JERK = 0.0; // Placeholder
        /** Motor to wheel(s) gear ratio */
        public static final double GEAR_RATIO = 1.0; // Placeholder

        private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);

    }

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private MotionMagicVelocityVoltage mmRequest = new MotionMagicVelocityVoltage(0);

    private TalonFX motor = new TalonFX(CAN_ID);
    private TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    /**
     * Hopper object constructor
     * Call this in RobotContainer.java
     * 
     * @return an instance of the hopper class
     */
    public Hopper() {
        motor.getClosedLoopReference().setUpdateFrequency(50);
        motor.getClosedLoopReferenceSlope().setUpdateFrequency(50);

        SignalManager.register("motor hopper.java can bus", motor.getPosition(), motor.getVelocity(),
                motor.getAcceleration(), motor.getMotorVoltage());
        // Configuring everything using all of the defined constants
        motorConfig.MotorOutput
                .withInverted(INVERTED)
                .withNeutralMode(NeutralModeValue.Coast);
        motorConfig.CurrentLimits
                .withStatorCurrentLimit(CURRENT_LIMIT)
                .withStatorCurrentLimitEnable(true); // Keep this on "true"
        motorConfig.Feedback.withSensorToMechanismRatio(GEAR_RATIO);
        motorConfig.Slot0.kP = kP;
        motorConfig.Slot0.kD = kD;
        motorConfig.Slot0.kS = kS;
        motorConfig.Slot0.kV = kV;
        motorConfig.Slot0.kA = kA;
        motorConfig.MotionMagic.MotionMagicAcceleration = MAX_ACCELERATION;
        motorConfig.MotionMagic.MotionMagicJerk = MAX_JERK;
        motor.getConfigurator().apply(motorConfig);
        System.out.println("Hopper initialized");
    }

    /**
     * Spin hopper motor at given velocity
     * 
     * @param velocity in RPS
     * @return to run command
     */
    public Command spinAtVelocityCommand(DoubleSupplier velocity) {
        return run(() -> {
            motor.setControl(mmRequest.withVelocity(velocity.getAsDouble()));
        }).withName("hopper.SpinAtVelocityCommand");
    }

    @Override
    public Command runRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running hopper motor forward");
            motor.setControl(voltageRequest.withOutput(VOLTAGE.FORWARD.voltage));
        }, () -> {
            motor.stopMotor();
        }).withName("Hopper.runRollersCommand");
    }

    @Override
    public Command reverseRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running hopper motor in reverse");
            motor.setControl(voltageRequest.withOutput(VOLTAGE.REVERSE.voltage));
        }, () -> {
            motor.stopMotor();
        }).withName("Hopper.reverseRollersCommand");
    }

    @Override
    public Command stopRollersCommand() {
        return run(() -> motor.stopMotor());
    }

    /**
     * Runs intake at voltage -12 to 12
     * 
     * @param voltageSupplier
     * @return
     */
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(
                () -> {
                    double value = MathUtil.applyDeadband(speed.get(), 0.05);
                    motor.setControl(voltageRequest.withOutput(value));
                },
                () -> motor.stopMotor()).withName("shooter.setOverriddenSpeed");
    }

    /**
     * Runs intake at voltage -12 to 12
     * 
     * @param voltageSupplier
     * @return
     */
    public Command setVoltageCommand(Supplier<Voltage> voltageSupplier) {
        return startEnd(() -> {
            motor.setVoltage(voltageSupplier.get().value);
        }, () -> {
            motor.stopMotor();
        }).withName("Intake.setVoltageCommand");
    }
}
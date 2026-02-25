package frc.robot.subsystems;

import java.util.function.Supplier;

import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseIntake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Hopper.Constants.VOLTAGE;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;

import static frc.robot.subsystems.Hopper.Constants.*;

import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

@LoggedObject
public class Hopper extends SubsystemBase implements BaseIntake {
    public static final class Constants {
        /** Voltage constants for forward and reverse */
        public static enum VOLTAGE {
            NORMAL(Volts.of(6.0)),
            REVERSE(Volts.of(-6.0)),

            LOW(Volts.of(7.0)),
            HIGH(Volts.of(3));

            public final Voltage value;

            private VOLTAGE(Voltage value) {
                this.value = value;
            }
        }

        /** Hopper motor is in Slot 12 on the CAN Bus. */
        public static final int CAN_ID = 12;
        /** Current limit in amps. DON'T SET THIS ABOVE 40. */
        public static final double CURRENT_LIMIT = 40.0;
        /**
         * Whether the motor should go clockwise (forward) or counterclockwise (reverse)
         */
        public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
    }

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    @Log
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
    }

    @Override
    public Command runRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running hopper motor forward");
            motor.setControl(voltageRequest.withOutput(VOLTAGE.NORMAL.value));
        }, () -> {
            motor.stopMotor();
        }).withName("Hopper.runRollersCommand");
    }

    @Override
    public Command reverseRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running hopper motor in reverse");
            motor.setControl(voltageRequest.withOutput(VOLTAGE.REVERSE.value));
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
                () -> motor.stopMotor()).withName("Hopper.setOverriddenSpeed");
    }

    /**
     * Runs intake at voltage -12 to 12
     * 
     * @param voltageSupplier
     * @return
     */
    public Command setVoltageCommand(Supplier<Voltage> voltageSupplier) {
        return startEnd(() -> {
            motor.setVoltage(voltageSupplier.get().in(Volts));
        }, () -> {
            motor.stopMotor();
        }).withName("Hopper.setVoltageCommand");
    }

    /**
     * If button is being pressed flips between low and high voltage for running hopper automatically
     * @return the command
     */
    public Command flipVoltagesCommand() {
        return startEnd(() -> {
            double time = Timer.getFPGATimestamp();
            time = Math.round(time);
            if (time % 2 == 1) {
                motor.setControl(voltageRequest.withOutput(VOLTAGE.LOW.value));
            } else {
                motor.setControl(voltageRequest.withOutput(VOLTAGE.HIGH.value));
            }
        }, () -> {
            motor.stopMotor();
        }).withName("Hopper.setVoltageCommand");
    }
}
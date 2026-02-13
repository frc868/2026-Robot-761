package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Volts;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseIntake;
import com.techhounds.houndutil.houndlog.annotations.Log;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Feeder.Constants.VOLTAGE;
import frc.robot.subsystems.Intake.Constants.*;

public class Intake extends SubsystemBase implements BaseIntake {
    public final class Constants {

        public static enum Voltage {
            NORMAL(7.0),
            REVERSE(-5.0);

            public final double value;

            private Voltage(double value) {
                this.value = value;
            }
        }

        public static enum Current_Limit {
            NORMAL(40.0);

            public final double value;

            private Current_Limit(double value) {
                this.value = value;
            }
        }

        public static final class INTAKE_MOTOR {
            private static final int CAN_ID = 9;
            private static final Current_Limit CURRENT_LIMIT = Current_Limit.NORMAL;
            private static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
        }
    }

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);

    @Log
    private TalonFX motor = new TalonFX(INTAKE_MOTOR.CAN_ID);

    private TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    public Intake() {
        motor.setNeutralMode(NeutralModeValue.Brake);

        motorConfig.MotorOutput.Inverted = INTAKE_MOTOR.INVERTED;
        motorConfig.CurrentLimits.StatorCurrentLimit = Constants.INTAKE_MOTOR.CURRENT_LIMIT.value;
        motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        motor.getConfigurator().apply(motorConfig);
    }

    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(
                () -> {
                    double value = MathUtil.applyDeadband(speed.get(), 0.05);
                    motor.setControl(voltageRequest.withOutput(value));
                },
                () -> stop())
                .withName("Feeder.setOverridenSpeedCommand");
    }

    public Command runRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running rollers");
            motor.setControl(voltageRequest.withOutput(VOLTAGE.FORWARD.voltage));
        }, () -> {
            stop();
        }).withName("Intake.runRollersCommand");
    }

    @Override
    public Command reverseRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running rollers");
            motor.setControl(voltageRequest.withOutput(VOLTAGE.REVERSE.voltage));
        }, () -> {
            stop();
        }).withName("Intake.runRollersCommand");
    }

    /**
     * Sets the motor voltage to 0
     * 
     * @return The command
     */
    public void stop() {
        motor.stopMotor();
    }

    @Override
    public Command stopRollersCommand() {
        return run(() -> {
            stop();
        }).withName("Intake.stopRollersCommand");
    }
}
package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Volts;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseIntake;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Intake.Constants.*;

@LoggedObject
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

        public static final class INTAKE_MOTOR {
            private static final int CAN_ID = 9;
            private static final double CURRENT_LIMIT = 40.0;
            private static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
        }
    }

    private TalonFX motor = new TalonFX(INTAKE_MOTOR.CAN_ID);
    private TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    public Intake() {
        motor.getClosedLoopReference().setUpdateFrequency(50);
        motor.getClosedLoopReferenceSlope().setUpdateFrequency(50);

        SignalManager.register("motor intake.java can bus", motor.getPosition(), motor.getVelocity(),
                motor.getAcceleration(), motor.getMotorVoltage());

        motor.setNeutralMode(NeutralModeValue.Brake);

        motorConfig.MotorOutput.Inverted = INTAKE_MOTOR.INVERTED;
        motorConfig.CurrentLimits.StatorCurrentLimit = Constants.INTAKE_MOTOR.CURRENT_LIMIT;
        motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        motor.getConfigurator().apply(motorConfig);
    }

    public Command runRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running rollers");
            motor.setVoltage(Voltage.NORMAL.value);
        }, () -> {
            motor.stopMotor();
        }).withName("Intake.runRollersCommand");
    }

    @Override
    public Command reverseRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running rollers");
            motor.setVoltage(Voltage.REVERSE.value);
        }, () -> {
            motor.stopMotor();
        }).withName("Intake.runRollersCommand");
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
                    motor.setVoltage(value * 12.0);
                },
                () -> motor.setVoltage(0.0)).withName("shooter.setOverriddenSpeed");
    }
}
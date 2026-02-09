package frc.robot.subsystems;

import java.util.function.Supplier;

import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseIntake;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import static frc.robot.subsystems.Feeder.Constants.*;

@LoggedObject
public class Feeder extends SubsystemBase implements BaseIntake {
    public final class Constants {

        public static enum Voltage {
            NORMAL(6),
            REVERSE(-6);

            public final double value;

            private Voltage(double value) {
                this.value = value;
            }
        }

        public static final class MOTOR {
            private static final int CAN_ID = 9;
            private static final double CURRENT_LIMIT = 40.0;
            private static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
        }
    }

    private TalonFX motor = new TalonFX(Constants.MOTOR.CAN_ID);
    private TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    public Feeder() {
        motor.getClosedLoopReference().setUpdateFrequency(50);
        motor.getClosedLoopReferenceSlope().setUpdateFrequency(50);

        SignalManager.register("motor feeder.java can bus", motor.getPosition(), motor.getVelocity(),
                motor.getAcceleration(), motor.getMotorVoltage());
        motor.setNeutralMode(NeutralModeValue.Brake);

        motorConfig.MotorOutput.Inverted = Constants.MOTOR.INVERTED;
        motorConfig.CurrentLimits.StatorCurrentLimit = Constants.MOTOR.CURRENT_LIMIT;
        motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        motor.getConfigurator().apply(motorConfig);
    }

    public Command runRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running rollers");
            motor.setVoltage(Constants.Voltage.NORMAL.value);
        }, () -> {
            stop();
        }).withName("Feeder.runRollersCommand");
    }

    @Override
    public Command reverseRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running rollers");
            motor.setVoltage(Constants.Voltage.REVERSE.value);
        }, () -> {
            stop();
        }).withName("Feeder.runRollersCommand");
    }

    /**
     * Sets the motor voltage to 0
     * 
     * @return The command
     */
    public void stop() {
        motor.setVoltage(Constants.Voltage.NORMAL.value);
    }

    @Override
    public Command stopRollersCommand() {
        return run(() -> motor.stopMotor())
                .withName("Feeder.stop");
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
                () -> motor.setVoltage(Constants.Voltage.NORMAL.value)).withName("shooter.setOverriddenSpeed");
    }

}
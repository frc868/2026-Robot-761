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
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Feeder.Constants.VOLTAGE;

import static frc.robot.subsystems.Feeder.Constants.*;

@LoggedObject
public class Feeder extends SubsystemBase implements BaseIntake {
    public final class Constants {

        private static final int CAN_ID = 9;
        private static final double CURRENT_LIMIT = 40.0;
        private static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;

        public static enum VOLTAGE {
            FORWARD(Volts.of(6)),
            REVERSE(Volts.of(-6));

            public final Voltage voltage;

            private VOLTAGE(Voltage voltage) {
                this.voltage = voltage;
            }
        }

    }

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    @Log
    private TalonFX motor = new TalonFX(Constants.CAN_ID);
    private TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    public Feeder() {
        motor.getClosedLoopReference().setUpdateFrequency(50);
        motor.getClosedLoopReferenceSlope().setUpdateFrequency(50);

        SignalManager.register("motor feeder.java can bus", motor.getPosition(), motor.getVelocity(),
                motor.getAcceleration(), motor.getMotorVoltage());
        motor.setNeutralMode(NeutralModeValue.Brake);

        motorConfig.MotorOutput.Inverted = Constants.INVERTED;
        motorConfig.CurrentLimits.StatorCurrentLimit = Constants.CURRENT_LIMIT;
        motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        motor.getConfigurator().apply(motorConfig);
    }

    public Command runRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running rollers");
            motor.setControl(voltageRequest.withOutput(VOLTAGE.FORWARD.voltage));
        }, () -> {
            stop();
        }).withName("Feeder.runRollersCommand");
    }

    @Override
    public Command reverseRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running rollers");
            motor.setControl(voltageRequest.withOutput(VOLTAGE.REVERSE.voltage));
        }, () -> {
            stop();
        }).withName("Feeder.reverseRollersCommand");
    }

    /**
     * Stops motor
     * 
     * @return The command
     */
    public void stop() {
        motor.stopMotor();
    }

    @Override
    public Command stopRollersCommand() {
        return run(() -> motor.stopMotor())
                .withName("Feeder.stop");
    }

    /**
     * 
     * @param speed [-1,1] input as speed
     * @return
     */
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(
                () -> {
                    double value = MathUtil.applyDeadband(speed.get(), 0.05);
                    motor.setControl(voltageRequest.withOutput(value));
                },
                () -> stop())
                .withName("Feeder.setOverridenSpeedCommand");
    }
    /**
     * Runs intake at voltage -12 to 12
     * 
     * @param voltageSupplier
     * @return
     */
    public Command setVoltageCommand(Supplier<Voltage> voltageSupplier) {
        return startEnd(() -> {
            motor.setVoltage(voltageSupplier.get().in(Units.Volts));
        }, () -> {
            motor.stopMotor();
        }).withName("Intake.setVoltageCommand");
    }
}
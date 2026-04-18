
package frc.robot.subsystems;

import java.util.function.Supplier;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Voltage;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseIntake;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Hopper.Constants.*;

@LoggedObject
public class Hopper extends SubsystemBase implements BaseIntake {
    public final class Constants {

        public static enum VOLTAGE {
            FORWARD(Volts.of(7.0)),
            REVERSE(Volts.of(-5.0));

            public final Voltage value;

            private VOLTAGE(Voltage value) {
                this.value = value;
            }
        }

        public static final class MOTOR {
            private static final int CAN_ID = 12;
            private static final double CURRENT_LIMIT = 40;
            private static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
        }
    }

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);

    @Log
    private TalonFX motor = new TalonFX(MOTOR.CAN_ID, "canivore");

    private TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    private final StatusSignal<Voltage> voltageSignal;

    public Hopper(Music music) {
        motor.getClosedLoopReference().setUpdateFrequency(50);
        motor.getClosedLoopReferenceSlope().setUpdateFrequency(50);


        motor.setNeutralMode(NeutralModeValue.Coast);

        motorConfig.MotorOutput.Inverted = MOTOR.INVERTED;
        motorConfig.CurrentLimits.StatorCurrentLimit = MOTOR.CURRENT_LIMIT;
        motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        motor.getConfigurator().apply(motorConfig);

        voltageSignal = motor.getMotorVoltage();

        SignalManager.register("canivore", voltageSignal);
        music.addInstrument(motor, 5);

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
            stop();
        }).withName("hopper.setVoltageCommand");
    }

    public Command runRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running rollers");
            motor.setControl(voltageRequest.withOutput(12 ));
        }, () -> {
            stop();
        }).withName("hopper.runRollersCommand");
    }

    @Override
    public Command reverseRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running rollers");
            motor.setControl(voltageRequest.withOutput(-8));
        }, () -> {
            stop();
        }).withName("hopper.reverseRollersCommand");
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
        }).withName("hopper.stopRollersCommand");
    }

    /**
     * 
     * @param speed [-1,1] input as speed
     * @return
     */
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(
                () -> {
                    double value = MathUtil.applyDeadband(speed.get(), 0.05) * 12;
                    motor.setControl(voltageRequest.withOutput(value));
                },
                () -> stop())
                .withName("hopper.setOverridenSpeedCommand");
    }
}

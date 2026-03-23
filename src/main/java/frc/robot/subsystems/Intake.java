package frc.robot.subsystems;

import java.util.function.Supplier;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Voltage;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlib.subsystems.BaseIntake;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Intake.Constants.*;
import frc.robot.subsystems.Pivot.Constants.Position;

public class Intake extends SubsystemBase implements BaseIntake {
    public final class Constants {

        public static enum VOLTAGE {
            FORWARD(Volts.of(12.0)),
            REVERSE(Volts.of(-5.0));

            public final Voltage value;

            private VOLTAGE(Voltage value) {
                this.value = value;
            }
        }

        public static final class INTAKE_MOTOR {
            private static final int CAN_ID = 9;
            private static final double CURRENT_LIMIT = 50;
            private static final InvertedValue INVERTED = InvertedValue.CounterClockwise_Positive;
        }
    }

    @Log
    private TalonFX motor = new TalonFX(INTAKE_MOTOR.CAN_ID);

    private TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);

    public Intake(Music music) {
        motor.getClosedLoopReference().setUpdateFrequency(50);
        motor.getClosedLoopReferenceSlope().setUpdateFrequency(50);
        motor.getClosedLoopReference().setUpdateFrequency(50);
        motor.getClosedLoopReferenceSlope().setUpdateFrequency(50);

        SignalManager.register("rio", motor.getPosition(), motor.getVelocity(),
                motor.getAcceleration(), motor.getMotorVoltage());

        motor.setNeutralMode(NeutralModeValue.Coast);

        motorConfig.MotorOutput.Inverted = INTAKE_MOTOR.INVERTED;
        motorConfig.CurrentLimits.StatorCurrentLimit = INTAKE_MOTOR.CURRENT_LIMIT;
        motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        motor.getConfigurator().apply(motorConfig);
        music.addInstrument(motor, 3);
    }

    public void setVoltage(Voltage voltage) {
        motor.setControl(voltageRequest.withOutput(MathUtil.clamp(voltage.in(Volts), -12, 12)));
    }

    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(Volts.of(speed.get() * 12.0)),
                () -> motor.stopMotor());
    }

    public Command runRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running rollers");
            motor.setVoltage(12);
        }, () -> {
            stop();
        }).withName("Intake.runRollersCommand");
    }

    @Override
    public Command reverseRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running rollers");
            motor.setVoltage(-5);
        }, () -> {
            stop();
        }).withName("Intake.reverseRollersCommand");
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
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
import com.techhounds.houndutil.houndlib.subsystems.BaseIntake;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import static frc.robot.subsystems.Intake.Constants.*;

@LoggedObject
public class Intake extends SubsystemBase implements BaseIntake {
    public final class Constants {

        private static final double CURRENT_LIMIT = 75;

        public static final int LEFT_CAN_ID = 9;
        public static final int RIGHT_CAN_ID = 17;
    }

    @Log
    private TalonFX leftMotor = new TalonFX(LEFT_CAN_ID);
    @Log
    private TalonFX rightMotor = new TalonFX(RIGHT_CAN_ID);

    private TalonFXConfiguration leftConfig = new TalonFXConfiguration();
    private TalonFXConfiguration rightConfig = new TalonFXConfiguration();

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);

    public Intake(Music music) {

        SignalManager.register("rio", leftMotor.getPosition(), leftMotor.getVelocity(),
                leftMotor.getAcceleration(), leftMotor.getMotorVoltage());
        SignalManager.register("rio", rightMotor.getPosition(), rightMotor.getVelocity(),
                rightMotor.getAcceleration(), rightMotor.getMotorVoltage());

        leftMotor.setNeutralMode(NeutralModeValue.Coast);
        rightMotor.setNeutralMode(NeutralModeValue.Coast);

        leftConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        leftConfig.CurrentLimits.StatorCurrentLimit = Constants.CURRENT_LIMIT;
        leftConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        rightConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        rightConfig.CurrentLimits.StatorCurrentLimit = Constants.CURRENT_LIMIT;
        rightConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        leftMotor.getConfigurator().apply(leftConfig);
        rightMotor.getConfigurator().apply(rightConfig);

        music.addInstrument(leftMotor, 6);
        music.addInstrument(rightMotor, 7);

    }

    public void setVoltage(Voltage voltage) {
        leftMotor.setControl(voltageRequest.withOutput(MathUtil.clamp(voltage.in(Volts),
                -12, 12)));
        rightMotor.setControl(voltageRequest.withOutput(MathUtil.clamp(voltage.in(Volts),
                -12, 12)));

    }

    public Command setVoltageCommand(Supplier<Voltage> voltage) {
        return startEnd(() -> {
            System.out.println("Running rollers");
            leftMotor.setControl(voltageRequest.withOutput(voltage.get()));
            rightMotor.setControl(voltageRequest.withOutput(voltage.get()));
        }, () -> {
            stop();
        }).withName("Intake.setVoltageCommand");
    }

    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(
                () -> setVoltage(Volts.of(speed.get() * 12.0)),
                () -> {
                    leftMotor.stopMotor();
                    rightMotor.stopMotor();
                });
    }

    public Command runRollersAutoCommand() {
        return startEnd(() -> {
            leftMotor.setControl(voltageRequest.withOutput(12 * 1));
            rightMotor.setControl(voltageRequest.withOutput(12 * 1));

        }, () -> {
            stop();
        }).withName("Intake.runRollersAutoCommand");
    }

    public Command runRollersCommand() {
        return startEnd(() -> {
            leftMotor.setControl(voltageRequest.withOutput(12 * 0.8));
            rightMotor.setControl(voltageRequest.withOutput(12 * 0.8));

        }, () -> {
            stop();
        }).withName("Intake.runRollersCommand");
    }

    @Override
    public Command reverseRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running rollers");
            leftMotor.setControl(voltageRequest.withOutput(-10));
            rightMotor.setControl(voltageRequest.withOutput(-10));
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
        leftMotor.stopMotor();
        rightMotor.stopMotor();

    }

    @Override
    public Command stopRollersCommand() {
        return run(() -> {
            stop();
        }).withName("Intake.stopRollersCommand");
    }

}
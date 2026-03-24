package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Feet;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.techhounds.houndutil.houndlib.EqualsUtil;
import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlib.subsystems.BaseFlywheel;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.units.measure.MutAngle;
import edu.wpi.first.units.measure.MutAngularVelocity;
import edu.wpi.first.units.measure.MutVoltage;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import static frc.robot.subsystems.Shooter.Constants.*;

@LoggedObject
public class Intake extends SubsystemBase {

    public static final class Constants {

        public static final int LEFT_CAN_ID = 9;
        public static final int RIGHT_CAN_ID = 17;

        public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
        public static final double GEAR_RATIO = 1.0; // TODO
        public static final double CURRENT_LIMIT = 50.0;

    }

    private final VoltageOut voltageRequest = new VoltageOut(0.0).withEnableFOC(true).withUseTimesync(true);

    @Log
    private TalonFX leftMotor = new TalonFX(LEFT_CAN_ID, "canivore");

    @Log
    private TalonFX rightMotor = new TalonFX(RIGHT_CAN_ID, "canivore");

    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    private final StatusSignal<Voltage> voltageSignal;

    public Intake(Music music) {
        TalonFXConfiguration motorsConfig = new TalonFXConfiguration();

        motorsConfig.MotorOutput
                .withNeutralMode(NeutralModeValue.Coast)
                .withInverted(INVERTED);

        motorsConfig.Feedback.withSensorToMechanismRatio(GEAR_RATIO);

        motorsConfig.CurrentLimits
                .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
                .withStatorCurrentLimitEnable(true);

        leftMotor = new TalonFX(LEFT_CAN_ID, "canivore");
        leftMotor.getConfigurator().apply(motorsConfig);

        rightMotor = new TalonFX(RIGHT_CAN_ID, "canivore");
        rightMotor.getConfigurator().apply(motorsConfig);

        rightMotor.setControl(new Follower(LEFT_CAN_ID, MotorAlignmentValue.Opposed));

        velocitySignal = leftMotor.getVelocity();
        accelerationSignal = leftMotor.getAcceleration();
        voltageSignal = leftMotor.getMotorVoltage();

        SignalManager.register("canivore", velocitySignal, accelerationSignal, voltageSignal);

        music.addInstrument(leftMotor, 0);
        music.addInstrument(rightMotor, 1);

    }

    public void setVoltage(Voltage voltage) {
        leftMotor.setControl(voltageRequest.withOutput(MathUtil.clamp(voltage.in(Volts), -12, 12)));
    }

    public void stop() {
        leftMotor.stopMotor();
    }

    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(Volts.of(speed.get() * 12.0)),
                () -> leftMotor.stopMotor());
    }

    public Command runRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running rollers");
            leftMotor.setControl(voltageRequest.withOutput(12));
        }, () -> {
            stop();
        }).withName("Intake.runRollersCommand");
    }

    public Command reverseRollersCommand() {
        return startEnd(() -> {
            System.out.println("Running rollers");
            leftMotor.setControl(voltageRequest.withOutput(-6));
        }, () -> {
            stop();
        }).withName("Intake.runRollersCommand");
    }

}
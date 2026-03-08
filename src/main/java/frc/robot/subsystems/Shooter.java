package frc.robot.subsystems;

import static edu.wpi.first.units.Units.KilogramSquareMeters;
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
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;

import com.techhounds.houndutil.houndlib.subsystems.BaseFlywheel;
import com.techhounds.houndutil.houndlog.SignalManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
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
import frc.robot.subsystems.Shooter.Constants.LEFT_MOTOR;
import frc.robot.subsystems.Shooter.Constants.MOTION_MAGIC;
import frc.robot.subsystems.Shooter.Constants.RIGHT_MOTOR;

import static frc.robot.subsystems.Shooter.Constants.*;

@LoggedObject
public class Shooter extends SubsystemBase implements BaseFlywheel {

    public static final class Constants {

        public static final double CURRENT_LIMIT = 40.0;

        public static final class LEFT_MOTOR {
            public static final int CAN_ID = 15;
            public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
        }

        public static final class RIGHT_MOTOR {
            public static final int CAN_ID = 16;
            public static final InvertedValue INVERTED = InvertedValue.CounterClockwise_Positive;
        }

        public static final class MOTION_MAGIC {
            // 6.57309 rps for 1 voltage
            // .1521
            private static final double kS = RobotBase.isReal() ? 0.235 : 0.0;

            private static final double kV = RobotBase.isReal() ? 0.1541 : 0.09;
            private static final double kA = RobotBase.isReal() ? 0.08233 : 0.002;

            private static final double kP = RobotBase.isReal() ? 1.7 : 0.12;
            private static final double kI = RobotBase.isReal() ? 0.0 : 0.0;
            private static final double kD = RobotBase.isReal() ? 0.0 : 0.003;

            private static final double MAX_ACCELERATION = 20.0;
            private static final double MAX_VELOCITY = 80.0;
            private static final double JERK = 10.0;
        }

        private static final double GEAR_RATIO = 9.0 / 7.0;

        public static final AngularVelocity IDLE_SPEED = Units.RotationsPerSecond.of(5);

        /** A representation of the motor's gearbox */
        public static final DCMotor MOTOR_GEARBOX_REPR = DCMotor.getKrakenX60Foc(2);
        /** The moment of inertia of the flywheel */
        public static final MomentOfInertia MOMENT_OF_INERTIA = KilogramSquareMeters.of(0.0008);

    }

    private FlywheelSim sim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(
                    MOTOR_GEARBOX_REPR,
                    MOMENT_OF_INERTIA.in(KilogramSquareMeters),
                    Constants.GEAR_RATIO),
            MOTOR_GEARBOX_REPR);

    private final VoltageOut voltageRequest = new VoltageOut(0)
            .withEnableFOC(true)
            .withUseTimesync(true);
    private final VelocityVoltage velocityRequest = new VelocityVoltage(0)
            .withEnableFOC(true);
    @Log
    private TalonFX leftMotor = new TalonFX(LEFT_MOTOR.CAN_ID, "canivore");

    @Log
    private TalonFX rightMotor = new TalonFX(RIGHT_MOTOR.CAN_ID, "canivore");

    private TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    private final SysIdRoutine sysIdRoutine;
    /** The mutable voltage used when running a SysId routine */
    private final MutVoltage sysIdAppliedVoltageMeasure = Volts.mutable(0);
    /** The mutable position used when running a SysId routine */
    private final MutAngle sysIdPositionMeasure = Rotations.mutable(0);
    /** The mutable velocity used when running a SysId routine */
    private final MutAngularVelocity sysIdVelocityMeasure = RotationsPerSecond.mutable(0);

    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<AngularAcceleration> accelerationSignal;
    private final StatusSignal<Voltage> voltageSignal;
    private final StatusSignal<Angle> positionSignal;

    public Shooter(Music music) {

        motorConfig.MotorOutput
                .withInverted(LEFT_MOTOR.INVERTED)
                .withNeutralMode(NeutralModeValue.Coast);
        motorConfig.CurrentLimits
                .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
                .withStatorCurrentLimitEnable(true);

        motorConfig.Slot0.kS = MOTION_MAGIC.kS;
        motorConfig.Slot0.kV = MOTION_MAGIC.kV;
        motorConfig.Slot0.kA = MOTION_MAGIC.kA;
        motorConfig.Slot0.kP = MOTION_MAGIC.kP;
        motorConfig.Slot0.kI = MOTION_MAGIC.kI;
        motorConfig.Slot0.kD = MOTION_MAGIC.kD;

        motorConfig.MotionMagic.MotionMagicAcceleration = MOTION_MAGIC.MAX_ACCELERATION;
        motorConfig.MotionMagic.MotionMagicCruiseVelocity = MOTION_MAGIC.MAX_VELOCITY;
        //motorConfig.MotionMagic.MotionMagicJerk = MOTION_MAGIC.JERK;

        motorConfig.Feedback
                .withSensorToMechanismRatio(Constants.GEAR_RATIO);

        leftMotor.getConfigurator().apply(motorConfig);
        rightMotor.getConfigurator().apply(motorConfig);

        rightMotor.setControl(new Follower(LEFT_MOTOR.CAN_ID, MotorAlignmentValue.Opposed));

        velocitySignal = leftMotor.getVelocity();
        accelerationSignal = leftMotor.getAcceleration();
        voltageSignal = leftMotor.getMotorVoltage();
        positionSignal = leftMotor.getPosition();

        SignalManager.register("canivore", voltageSignal, accelerationSignal,
                velocitySignal, positionSignal);

        music.addInstrument(leftMotor, 1);
        music.addInstrument(rightMotor, 2);

        sysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(Volts.of(1).per(Second), Volts.of(7), Seconds.of(10),
                        (state) -> SignalLogger.writeString("state", state.toString())),
                new SysIdRoutine.Mechanism(
                        (Voltage volts) -> setVoltage(volts),
                        log -> {
                            log.motor("shooter_motors")
                                    .voltage(sysIdAppliedVoltageMeasure.mut_replace(voltageSignal.getValueAsDouble(),
                                            Volts))
                                    .angularPosition(sysIdPositionMeasure.mut_replace(
                                            leftMotor.getPosition().getValue().in(Rotations),
                                            Rotations))
                                    .angularVelocity(sysIdVelocityMeasure.mut_replace(velocitySignal.getValueAsDouble(),
                                            RotationsPerSecond));
                        },
                        this));
    }

    @Override
    public void simulationPeriodic() {
        // set the input (the voltage of the motor)
        sim.setInputVoltage(leftMotor.getMotorVoltage().getValueAsDouble());
        // update the sim
        sim.update(0.020);

        leftMotor.getSimState().setRotorVelocity(sim.getAngularVelocity().div(Constants.GEAR_RATIO));
        rightMotor.getSimState().setRotorVelocity(sim.getAngularVelocity().div(Constants.GEAR_RATIO));

        leftMotor.getSimState().setRotorAcceleration(sim.getAngularAcceleration().div(Constants.GEAR_RATIO));
        rightMotor.getSimState().setRotorAcceleration(sim.getAngularAcceleration().div(Constants.GEAR_RATIO));
    }

    public void stop() {
        leftMotor.stopMotor();
        rightMotor.stopMotor();
    }

    @Override
    public void setVoltage(Voltage voltage) {
        // Creates variable from parameter making it a double
        double volts = MathUtil.clamp(voltage.in(Volts), -12.0, 12.0);
        leftMotor.setControl(voltageRequest.withOutput(volts));
    }

    @Override
    public AngularVelocity getVelocity() {
        return RadiansPerSecond.of(velocitySignal.getValue().in(RadiansPerSecond));
    }

    @Override
    public Command spinAtVelocityCommand(Supplier<AngularVelocity> goalVelocitySupplier) {
        return runEnd(() -> {
            leftMotor.setControl(velocityRequest.withVelocity(goalVelocitySupplier.get()));
        },
                () -> stop())
                .withName("Shooter.spinAtVelocityCommand");
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(
                () -> {
                    double value = MathUtil.applyDeadband(speed.get(), 0.05);
                    leftMotor.setControl(voltageRequest.withOutput(value));
                },
                () -> stop())
                .withName("Shooter.setOverridenSpeedCommand");
    }

    @Override
    public Command coastMotorsCommand() {
        return runOnce(() -> stop())
                .andThen(() -> {
                    leftMotor.setNeutralMode(NeutralModeValue.Coast);
                }).finallyDo((d) -> {
                    leftMotor.setNeutralMode(NeutralModeValue.Brake);
                }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
                .withName("elevator.coastMotors");
    }

    public Command setVoltageCommand(Supplier<Voltage> voltage) {
        return startEnd(() -> {
            System.out.println("Running rollers");
            leftMotor.setControl(voltageRequest.withOutput(voltage.get()));
        }, () -> {
            stop();
        }).withName("Feeder.runRollersCommand");
    }

    /**
     * A command to run the WPILib System Identification routine quasistatically in
     * the desired direction
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdQuasistaticCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction).withName("shooter.sysIdQuasistatic");
    }

    /**
     * A command to run the WPILib System Identification routine dynamically in the
     * desired direction
     * 
     * @param direction the desired direction
     * @return the command
     */
    public Command sysIdDynamicCommand(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction).withName("shooter.sysIdDynamic");
    }

}
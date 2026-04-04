package frc.robot.subsystems;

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
import com.techhounds.houndutil.houndlog.loggers.TunableDouble;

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
public class Shooter extends SubsystemBase implements BaseFlywheel {

    public static final class Constants {

        public static final int LEFT_CAN_ID = 15;
        public static final int RIGHT_CAN_ID = 16;

        public static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
        public static final double GEAR_RATIO = 9.0 / 7.0;
        public static final double CURRENT_LIMIT = 50.0;

        /** A representation of the motor's gearbox */
        public static final DCMotor MOTOR_GEARBOX_REPR = DCMotor.getKrakenX60Foc(2);
        /** The moment of inertia of the flywheel */
        public static final MomentOfInertia MOMENT_OF_INERTIA = KilogramSquareMeters.of(0.0008);

        // 6.57309 rps for 1 voltage
        // .1521
        public static final double kS = RobotBase.isReal() ? 0.275 : 0.02;

        public static final double kV = RobotBase.isReal() ? 0.1541 : 0.115;
        public static final double kA = RobotBase.isReal() ? 0.18233 : 0.004;

        public static final double kP = RobotBase.isReal() ? 0.4 : 0.18;
        public static final double kI = RobotBase.isReal() ? 0.0 : 0.0;
        public static final double kD = RobotBase.isReal() ? 0.0 : 0.0025;

        public static final double MAX_ACCELERATION = 4000.0;
        public static final AngularVelocity IDLE_SPEED = Units.RotationsPerSecond.of(5);
        public static final AngularVelocity TOLERANCE = Units.RotationsPerSecond.of(0.5);
        public static final AngularVelocity NORMAL_SPEED = Units.RotationsPerSecond.of(45);

        public static final InterpolatingTreeMap<Distance, AngularVelocity> DISTANCE_TO_RPS = new InterpolatingTreeMap<>(
                (a, b, query) -> Utils.inverseInterpolate(a.in(Meters), b.in(Meters), query.in(Meters)),
                (a, b, t) -> RadiansPerSecond.of(Utils.interpolate(a.in(RadiansPerSecond), b.in(RadiansPerSecond), t)));
        static {
            // Tested
            DISTANCE_TO_RPS.put(Meters.of(1.85), RotationsPerSecond.of(43));

            DISTANCE_TO_RPS.put(Meters.of(2.15), RotationsPerSecond.of(43));
            DISTANCE_TO_RPS.put(Meters.of(2.28), RotationsPerSecond.of(37.5));
            DISTANCE_TO_RPS.put(Meters.of(2.44), RotationsPerSecond.of(37));
            DISTANCE_TO_RPS.put(Meters.of(2.67), RotationsPerSecond.of(36.5));
            DISTANCE_TO_RPS.put(Meters.of(2.91), RotationsPerSecond.of(36));
            DISTANCE_TO_RPS.put(Meters.of(3.16), RotationsPerSecond.of(37));
            DISTANCE_TO_RPS.put(Meters.of(3.36), RotationsPerSecond.of(38.4)); // 38
            DISTANCE_TO_RPS.put(Meters.of(3.59), RotationsPerSecond.of(39.8));// 39.5
            DISTANCE_TO_RPS.put(Meters.of(3.85), RotationsPerSecond.of(41));
            DISTANCE_TO_RPS.put(Meters.of(4.12), RotationsPerSecond.of(44.5));
            DISTANCE_TO_RPS.put(Meters.of(4.29), RotationsPerSecond.of(48));
            DISTANCE_TO_RPS.put(Meters.of(4.53), RotationsPerSecond.of(52.5));
            DISTANCE_TO_RPS.put(Meters.of(4.85), RotationsPerSecond.of(60));
            DISTANCE_TO_RPS.put(Meters.of(4.98), RotationsPerSecond.of(72));
            DISTANCE_TO_RPS.put(Meters.of(5.17), RotationsPerSecond.of(75));

        }

    }

    public static TunableDouble shooterTestingVelocityRPS = new TunableDouble("shooterTestingVelocityRPS",
            10.0);

    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0).withEnableFOC(true)
            .withUseTimesync(true);
    /** The controller to set a voltage */
    private final VoltageOut voltageRequest = new VoltageOut(0.0).withEnableFOC(true).withUseTimesync(true);

    @Log
    private TalonFX leftMotor = new TalonFX(LEFT_CAN_ID, "canivore");

    @Log
    private TalonFX rightMotor = new TalonFX(RIGHT_CAN_ID, "canivore");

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

    @Log
    private AngularVelocity goalVelocity = RadiansPerSecond.of(0);

    private FlywheelSim sim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(
                    MOTOR_GEARBOX_REPR,
                    MOMENT_OF_INERTIA.in(KilogramSquareMeters),
                    GEAR_RATIO),
            MOTOR_GEARBOX_REPR);

    public Shooter(Music music) {
        TalonFXConfiguration motorsConfig = new TalonFXConfiguration();

        motorsConfig.MotorOutput
                .withNeutralMode(NeutralModeValue.Coast)
                .withInverted(INVERTED);

        motorsConfig.Feedback.withSensorToMechanismRatio(GEAR_RATIO);

        if (RobotBase.isReal()) {
            motorsConfig.CurrentLimits
                    .withStatorCurrentLimit(Constants.CURRENT_LIMIT)
                    .withStatorCurrentLimitEnable(true);
        }

        motorsConfig.Slot0.withKS(Constants.kS).withKV(Constants.kV).withKA(Constants.kA).withKP(Constants.kP)
                .withKI(Constants.kI).withKD(Constants.kD);

        motorsConfig.MotionMagic
                .withMotionMagicAcceleration(Constants.MAX_ACCELERATION);
        leftMotor = new TalonFX(LEFT_CAN_ID, "canivore");
        leftMotor.getConfigurator().apply(motorsConfig);

        rightMotor = new TalonFX(RIGHT_CAN_ID, "canivore");
        rightMotor.getConfigurator().apply(motorsConfig);

        rightMotor.setControl(new Follower(LEFT_CAN_ID, MotorAlignmentValue.Opposed));

        velocitySignal = leftMotor.getVelocity();
        accelerationSignal = leftMotor.getAcceleration();
        voltageSignal = leftMotor.getMotorVoltage();

        SignalManager.register("canivore", velocitySignal, accelerationSignal, voltageSignal);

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
        music.addInstrument(leftMotor, 0);
        music.addInstrument(rightMotor, 1);

    }

    @Override
    public void periodic() {
        shooterTestingVelocityRPS.get();

    }

    /** Update simulation specific stuff */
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

    @Log
    @Override
    public AngularVelocity getVelocity() {
        return velocitySignal.getValue();
    }

    @Override
    public void setVoltage(Voltage voltage) {
        leftMotor.setControl(voltageRequest.withOutput(MathUtil.clamp(voltage.in(Volts), -12, 12)));
    }

    @Override
    public Command spinAtVelocityCommand(Supplier<AngularVelocity> goalVelocitySupplier) {
        return runEnd(() -> {
            goalVelocity = goalVelocitySupplier.get();
            leftMotor.setControl(velocityRequest.withVelocity(goalVelocitySupplier.get()));
        }, () -> leftMotor.stopMotor());
    }

    @Override
    public Command setOverridenSpeedCommand(Supplier<Double> speed) {
        return runEnd(() -> setVoltage(Volts.of(speed.get() * 12.0)),
                () -> leftMotor.stopMotor());
    }

    @Override
    public Command coastMotorsCommand() {
        return runEnd(() -> {
            leftMotor.stopMotor();
            leftMotor.setNeutralMode(NeutralModeValue.Coast);
            rightMotor.stopMotor();
            rightMotor.setNeutralMode(NeutralModeValue.Coast);
        }, () -> {
            leftMotor.setNeutralMode(NeutralModeValue.Brake);
            rightMotor.setNeutralMode(NeutralModeValue.Brake);

            goalVelocity = getVelocity();
        }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("shooter.coastMotors");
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

    /**
     * A method to return whether the shooter is at its target velocity
     * 
     * @return true if yes, false otherwise
     */
    @Log
    public boolean atGoal() {
        return EqualsUtil.epsilonEquals(getVelocity(), goalVelocity, TOLERANCE);
    }
}
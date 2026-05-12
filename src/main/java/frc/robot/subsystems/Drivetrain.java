package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.techhounds.houndutil.houndauto.AutoManager;
import com.techhounds.houndutil.houndlib.ChassisAccelerations;
import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlib.subsystems.BaseSwerveDrive;
import com.techhounds.houndutil.houndlib.swerve.KrakenCoaxialSwerveModule;
import com.techhounds.houndutil.houndlib.swerve.KrakenCoaxialSwerveModule.SwerveConstants;
import com.techhounds.houndutil.houndlib.swerve.KrakenSwerveDrive;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;
import com.techhounds.houndutil.houndlog.annotations.SendableLog;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Mass;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.DeferredCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.Constants.Controls;
import frc.robot.subsystems.Drivetrain.Constants.BackLeft;
import frc.robot.subsystems.Drivetrain.Constants.BackRight;
import frc.robot.subsystems.Drivetrain.Constants.FrontLeft;
import frc.robot.subsystems.Drivetrain.Constants.FrontRight;

import static frc.robot.subsystems.Drivetrain.Constants.*;

@LoggedObject
public class Drivetrain extends SubsystemBase implements BaseSwerveDrive {

        public static final class Constants {
                public static final SwerveConstants SWERVE_CONSTANTS = new SwerveConstants();
                static {
                        // OLD VALUES
                        // SWERVE_CONSTANTS.DRIVE_kP = RobotBase.isReal() ? 1.3 : 0.12;
                        // SWERVE_CONSTANTS.DRIVE_kI = RobotBase.isReal() ? 0.0 : 0.0;
                        // SWERVE_CONSTANTS.DRIVE_kD = RobotBase.isReal() ? 0.0 : 0.0;
                        // SWERVE_CONSTANTS.DRIVE_kS = RobotBase.isReal() ? 0.14609 : 0.0;
                        // SWERVE_CONSTANTS.DRIVE_kV = RobotBase.isReal() ? 0.14609 : 2.4; // .14609
                        // error maybe
                        // SWERVE_CONSTANTS.DRIVE_kA = RobotBase.isReal() ? 0.096345 : 0.3;
                        // SYSID VALUES
                        SWERVE_CONSTANTS.DRIVE_kP = RobotBase.isReal() ? 23.318 : 0.12;
                        SWERVE_CONSTANTS.DRIVE_kI = RobotBase.isReal() ? 0.0 : 0.0;
                        SWERVE_CONSTANTS.DRIVE_kD = RobotBase.isReal() ? 1 : 0.0;
                        SWERVE_CONSTANTS.DRIVE_kS = RobotBase.isReal() ? 0.33588 : 0.0;
                        SWERVE_CONSTANTS.DRIVE_kV = RobotBase.isReal() ? 0.64727 : 2.4;
                        SWERVE_CONSTANTS.DRIVE_kA = RobotBase.isReal() ? 0.097304 : 0.3;

                        // OLD VALUES
                        // TRY HIGHER KP
                        SWERVE_CONSTANTS.STEER_kP = RobotBase.isReal() ? 100.0 : 1000.0;
                        SWERVE_CONSTANTS.STEER_kI = RobotBase.isReal() ? 0.4 : 0.0;
                        SWERVE_CONSTANTS.STEER_kD = RobotBase.isReal() ? 1.4 : 0.4; // old 1.2
                        SWERVE_CONSTANTS.STEER_kS = RobotBase.isReal() ? 0 : 0.0;
                        SWERVE_CONSTANTS.STEER_kV = RobotBase.isReal() ? 0 : 0.0;
                        SWERVE_CONSTANTS.STEER_kA = RobotBase.isReal() ? 0 : 0.0;
                        // SYSID VALUES
                        // SWERVE_CONSTANTS.STEER_kP = RobotBase.isReal() ? 2.6102 : 1000.0;
                        // SWERVE_CONSTANTS.STEER_kI = RobotBase.isReal() ? 0.4 : 0.0;
                        // SWERVE_CONSTANTS.STEER_kD = RobotBase.isReal() ? 1.2 : 0.4;
                        // SWERVE_CONSTANTS.STEER_kS = RobotBase.isReal() ? 0.10054 : 0.0;
                        // SWERVE_CONSTANTS.STEER_kV = RobotBase.isReal() ? 0.096236 : 0.0;
                        // SWERVE_CONSTANTS.STEER_kA = RobotBase.isReal() ? 0.0036839 : 0.0;

                        SWERVE_CONSTANTS.DRIVE_GEARING = 5.14;
                        SWERVE_CONSTANTS.STEER_GEARING = 24.0;
                        SWERVE_CONSTANTS.COUPLING_RATIO = 50.0 / 13.0;

                        SWERVE_CONSTANTS.STEER_ENCODER_ROTATIONS_TO_RADIANS = 2.0 * Math.PI
                                        / SWERVE_CONSTANTS.STEER_GEARING;
                        SWERVE_CONSTANTS.WHEEL_CIRCUMFERENCE = Inches.of(4.0).times(Math.PI);

                        SWERVE_CONSTANTS.DRIVE_ENCODER_ROTATIONS_TO_METERS = SWERVE_CONSTANTS.WHEEL_CIRCUMFERENCE
                                        .in(Meters)
                                        / SWERVE_CONSTANTS.DRIVE_GEARING;

                        SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY = MetersPerSecond.of(6);
                        SWERVE_CONSTANTS.MAX_DRIVING_ACCELERATION = MetersPerSecondPerSecond.of(2.0); // old 1
                        SWERVE_CONSTANTS.MAX_STEER_VELOCITY = RadiansPerSecond.of(50);
                        SWERVE_CONSTANTS.MAX_STEER_ACCELERATION = RadiansPerSecondPerSecond.of(20 * Math.PI);

                        SWERVE_CONSTANTS.DRIVE_CURRENT_LIMIT = Amps.of(85.0);
                        SWERVE_CONSTANTS.STEER_CURRENT_LIMIT = Amps.of(30.0);

                        SWERVE_CONSTANTS.DRIVE_GEARBOX_REPR = DCMotor.getKrakenX60(1);
                        SWERVE_CONSTANTS.STEER_GEARBOX_REPR = DCMotor.getKrakenX44(1);

                        SWERVE_CONSTANTS.DRIVE_MOI = KilogramSquareMeters.of(0.01);
                        SWERVE_CONSTANTS.STEER_MOI = KilogramSquareMeters.of(0.025);
                }

                public static final class FrontLeft {
                        public static final int DRIVE_ID = 1;
                        public static final int STEER_ID = 2;
                        public static final int ENCODER_ID = 31;
                        public static final Angle ENCODER_OFFSET = Rotations.of(-0.128418);
                }

                public static final class FrontRight {
                        public static final int DRIVE_ID = 3;
                        public static final int STEER_ID = 4;
                        public static final int ENCODER_ID = 32;
                        public static final Angle ENCODER_OFFSET = Rotations.of(0.321045);
                }

                public static final class BackLeft {
                        public static final int DRIVE_ID = 5;
                        public static final int STEER_ID = 6;
                        public static final int ENCODER_ID = 33;
                        public static final Angle ENCODER_OFFSET = Rotations.of(0.281006);
                }

                public static final class BackRight {
                        public static final int DRIVE_ID = 7;
                        public static final int STEER_ID = 8;
                        public static final int ENCODER_ID = 34;
                        public static final Angle ENCODER_OFFSET = Rotations.of(0.187256);
                }

                public static final double XY_kP = 8;
                public static final double XY_kI = 0;
                public static final double XY_kD = 0.05;

                /** The P gain to use when translating along a trajectory */
                public static final double PATH_FOLLOWING_TRANSLATION_kP = RobotBase.isReal() ? 8.5 : 3.0;
                /** The P gain to use when rotating along a trajectory */
                public static final double PATH_FOLLOWING_ROTATION_kP = RobotBase.isReal() ? 8.0 : 2.5;

                public static final boolean DRIVE_INVERTED = false;
                public static final boolean STEER_INVERTED = false;
                public static final boolean ENCODER_INVERTED = false;

                public static final Angle ROTATION_POSITION_TOLERANCE = Degrees.of(0.5);
                public static final AngularVelocity ROTATION_VELOCITY_TOLERANCE = DegreesPerSecond.of(0.5);

                public static final Distance WHEEL_RADIUS = Inches.of(1.98642);
                public static final Distance WHEEL_DIAMETER = Inches.of(WHEEL_RADIUS.in(Inches) * 2);

                public static final Distance WHEEL_CIRCUMFERENCE = Inches.of(WHEEL_DIAMETER.in(Inches) * Math.PI);

                public static final double TRACK_WIDTH = Units.inchesToMeters(22.0);
                public static final double WHEEL_BASE = Units.inchesToMeters(22.0);

                public static final Distance DRIVETRAIN_RADIUS = Inches.of(15.55634919);

                public static final Mass ROBOT_MASS = Pounds.of(135);
                public static final MomentOfInertia ROBOT_MOI = KilogramSquareMeters.of(6.0); // TODO

                /** The coefficient of friction of the drive wheel on the playing field */
                public static final double WHEEL_COF = 1.3; // TODO

                public static final Translation2d FRONT_LEFT_LOCATION = new Translation2d(WHEEL_BASE / 2.0,
                                TRACK_WIDTH / 2.0);
                public static final Translation2d FRONT_RIGHT_LOCATION = new Translation2d(WHEEL_BASE / 2.0,
                                -TRACK_WIDTH / 2.0);
                public static final Translation2d BACK_LEFT_LOCATION = new Translation2d(-WHEEL_BASE / 2.0,
                                TRACK_WIDTH / 2.0);
                public static final Translation2d BACK_RIGHT_LOCATION = new Translation2d(-WHEEL_BASE / 2.0,
                                -TRACK_WIDTH / 2.0);

                public static final Translation2d[] SWERVE_MODULE_LOCATIONS = new Translation2d[] {
                                (FRONT_LEFT_LOCATION),
                                (FRONT_RIGHT_LOCATION),
                                (BACK_LEFT_LOCATION),
                                (BACK_RIGHT_LOCATION)
                };

                public static final SwerveDriveKinematics KINEMATICS = new SwerveDriveKinematics(
                                FRONT_LEFT_LOCATION,
                                FRONT_RIGHT_LOCATION,
                                BACK_LEFT_LOCATION,
                                BACK_RIGHT_LOCATION);

                public static final String CAN_BUS = ("canivore");
                public static final int PIGEON_ID = 35;

                public static final TrapezoidProfile.Constraints THETA_CONSTRAINTS = new TrapezoidProfile.Constraints(
                                10,
                                15);

                public static final RobotConfig ROBOT_CONFIG = new RobotConfig(ROBOT_MASS, ROBOT_MOI,
                                new ModuleConfig(WHEEL_RADIUS, SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY, WHEEL_COF,
                                                DCMotor.getKrakenX60(1), SWERVE_CONSTANTS.DRIVE_CURRENT_LIMIT, 1),
                                SWERVE_MODULE_LOCATIONS);
        }

        /** Whether the shooter has reached its goal velocity */
        public final Trigger isAtGoal;
        private final CANBus CANBus = new CANBus("canivore");
        // private final Pigeon2 pigeon = new Pigeon2(PIGEON_ID, CANBus);

        @Log
        @SendableLog(name = "pigeonSendable")
        private final Pigeon2 pigeon = createConfiguredPigeon();

        private Pigeon2 createConfiguredPigeon() {
                Pigeon2 gyro = new Pigeon2(PIGEON_ID, CANBus);

                Pigeon2Configuration config = new Pigeon2Configuration();

                config.MountPose.MountPoseRoll = 180.0;
                config.MountPose.MountPosePitch = 0.0;
                config.MountPose.MountPoseYaw = 0.0;

                gyro.getConfigurator().apply(config);
                gyro.setYaw(0.0);
                return gyro;
        }

        private DriveMode driveMode = DriveMode.FIELD_ORIENTED;

        @Log(groups = "control")
        private boolean isControlledRotationEnabled = false;

        @Log(groups = "control")
        private double driveToPoseDistance = 0.0;
        @Log(groups = "control")
        private double driveToPoseScalar = 0.0;

        // Linear xy translation when feedforward should be used min and max ranges.
        public static final double XY_FF_MIN_RANGE = 0.1; // what even are this 2
        public static final double XY_FF_MAX_RANGE = 0.15; // what even are this 2

        public static final double THETA_kP = 8;
        public static final double THETA_kI = 0;
        public static final double THETA_kD = 0.5;

        public static final AngularVelocity THETA_MAX_VELOCITY = RadiansPerSecond.of(10.0);
        public static final AngularAcceleration THETA_MAX_ACCELERATION = RadiansPerSecondPerSecond.of(15.0);
        @Log(groups = "control")
        private final ProfiledPIDController rotationController = new ProfiledPIDController(
                        THETA_kP, THETA_kI, THETA_kD,
                        new TrapezoidProfile.Constraints(THETA_MAX_VELOCITY.in(RadiansPerSecond),
                                        THETA_MAX_ACCELERATION.in(RadiansPerSecondPerSecond)));

        private final ProfiledPIDController driveController = new ProfiledPIDController(XY_kP, XY_kI, XY_kD,
                        new TrapezoidProfile.Constraints(SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY.in(MetersPerSecond),
                                        SWERVE_CONSTANTS.MAX_DRIVING_ACCELERATION.in(MetersPerSecondPerSecond)));

        public static final SysIdRoutine.Config DRIVE_SYSID_CONFIG = new SysIdRoutine.Config(Volts.of(1).per(Second),
                        Volts.of(7), Seconds.of(10), null);

        public static final SysIdRoutine.Config STEER_SYSID_CONFIG = new SysIdRoutine.Config(Volts.of(1).per(Second),
                        Volts.of(7), Seconds.of(10), null);

        public static final RobotConfig ROBOT_CONFIG = new RobotConfig(ROBOT_MASS, ROBOT_MOI,
                        new ModuleConfig(WHEEL_RADIUS, SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY, WHEEL_COF,
                                        DCMotor.getKrakenX60(1), SWERVE_CONSTANTS.DRIVE_CURRENT_LIMIT, 1),
                        SWERVE_MODULE_LOCATIONS);

        @Log(groups = "modules")
        private final KrakenCoaxialSwerveModule frontLeft = new KrakenCoaxialSwerveModule(
                        FrontLeft.DRIVE_ID, FrontLeft.STEER_ID, FrontLeft.ENCODER_ID,
                        CAN_BUS, DRIVE_INVERTED, STEER_INVERTED, ENCODER_INVERTED,
                        FrontLeft.ENCODER_OFFSET, SWERVE_CONSTANTS);
        @Log(groups = "modules")
        private final KrakenCoaxialSwerveModule frontRight = new KrakenCoaxialSwerveModule(
                        FrontRight.DRIVE_ID, FrontRight.STEER_ID, FrontRight.ENCODER_ID,
                        CAN_BUS, DRIVE_INVERTED, STEER_INVERTED, ENCODER_INVERTED,
                        FrontRight.ENCODER_OFFSET, SWERVE_CONSTANTS);
        @Log(groups = "modules")
        private final KrakenCoaxialSwerveModule backLeft = new KrakenCoaxialSwerveModule(
                        BackLeft.DRIVE_ID, BackLeft.STEER_ID, BackLeft.ENCODER_ID,
                        CAN_BUS, DRIVE_INVERTED, STEER_INVERTED, ENCODER_INVERTED,
                        BackLeft.ENCODER_OFFSET, SWERVE_CONSTANTS);
        @Log(groups = "modules")
        private final KrakenCoaxialSwerveModule backRight = new KrakenCoaxialSwerveModule(
                        BackRight.DRIVE_ID, BackRight.STEER_ID, BackRight.ENCODER_ID,
                        CAN_BUS, DRIVE_INVERTED, STEER_INVERTED, ENCODER_INVERTED,
                        BackRight.ENCODER_OFFSET, SWERVE_CONSTANTS);
        @Log
        public final KrakenSwerveDrive drivetrain = new KrakenSwerveDrive(
                        frontLeft, frontRight, backLeft, backRight,
                        pigeon, driveMode, KINEMATICS, SWERVE_CONSTANTS, this,
                        DRIVE_SYSID_CONFIG, STEER_SYSID_CONFIG, 1);

        private SwerveModulePosition[] lastModulePositions = drivetrain.getModulePositions();
        private ChassisSpeeds lastFieldRelativeChassisSpeeds = drivetrain.getChassisSpeeds();

        @Log
        Pose2d goalPose = Pose2d.kZero;

        /** Initialize the drivetrain */
        public Drivetrain() {
                driveController.setTolerance(0.05, 0.05);

                rotationController.setTolerance(0.02,
                                0.05);
                rotationController.enableContinuousInput(0.0, 2.0 * Math.PI);

                isAtGoal = new Trigger(() -> rotationControllerAtGoal());

        }

        /** Draw the robot on a Field2d every 20ms */
        @Override
        public void periodic() {
                drivetrain.drawRobotOnField(AutoManager.getInstance().getField());

                lastFieldRelativeChassisSpeeds = drivetrain.getFieldRelativeSpeeds();
        }

        /** Update simulation specific variables every 20ms */
        @Override
        public void simulationPeriodic() {
                DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);

                SwerveModulePosition[] currentPositions = drivetrain.getModulePositions();
                SwerveModulePosition[] deltas = new SwerveModulePosition[4];

                for (int i = 0; i < 4; i++) {
                        deltas[i] = new SwerveModulePosition(
                                        currentPositions[i].distanceMeters - lastModulePositions[i].distanceMeters,
                                        currentPositions[i].angle);
                }

                pigeon.getSimState().setRawYaw(pigeon.getYaw().getValueAsDouble() +
                                Units.radiansToDegrees(KINEMATICS.toTwist2d(deltas).dtheta));

                lastModulePositions = currentPositions;
        }

        public Command turboDriveCommand(DoubleSupplier xSpeedSupplier, DoubleSupplier ySpeedSupplier,
                        DoubleSupplier thetaSpeedSupplier) {

                // Initiate speed limiter ojects from SlewRateLimiter
                // Add a lambda making local variables related to the values
                return run(() -> {
                        double xSpeed = xSpeedSupplier.getAsDouble();
                        double ySpeed = ySpeedSupplier.getAsDouble();
                        double thetaSpeed = thetaSpeedSupplier.getAsDouble();

                        xSpeed = MathUtil.applyDeadband(xSpeed, Controls.DEADBAND);
                        ySpeed = MathUtil.applyDeadband(ySpeed, Controls.DEADBAND);
                        thetaSpeed = MathUtil.applyDeadband(thetaSpeed, Controls.DEADBAND);

                        xSpeed = Math.copySign(Math.pow(xSpeed, Controls.CURVE), xSpeed);
                        ySpeed = Math.copySign(Math.pow(ySpeed, Controls.CURVE), ySpeed);
                        thetaSpeed = Math.copySign(Math.pow(thetaSpeed, Controls.CURVE), thetaSpeed);

                        // Values will show as between -1.0 and 1.0, so multiply by max driving velocity
                        // so values will be in m/s
                        xSpeed *= SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY.in(MetersPerSecond);
                        ySpeed *= SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY.in(MetersPerSecond);
                        thetaSpeed *= 100;

                        if (isControlledRotationEnabled) {
                                thetaSpeed = rotationController.calculate(drivetrain.getRotation().getRadians());
                        }
                        // if (isControlledRotationEnabled) {
                        // if (rotationController.atGoal()) {
                        // isControlledRotationEnabled = false;
                        // } else {
                        // thetaSpeed = rotationController
                        // .calculate(drivetrain.getRotation().getRadians());
                        // }
                        // }

                        drivetrain.drive(new ChassisSpeeds(xSpeed, ySpeed, thetaSpeed), driveMode);
                }).withName("drivetrain.turboDrive");
        }

        @Override
        public Command teleopDriveCommand(DoubleSupplier xSpeedSupplier, DoubleSupplier ySpeedSupplier,
                        DoubleSupplier thetaSpeedSupplier) {

                // Initiate speed limiter ojects from SlewRateLimiter
                SlewRateLimiter xSpeedLimiter = new SlewRateLimiter(Controls.DRIVE_SLEW);
                SlewRateLimiter ySpeedLimiter = new SlewRateLimiter(Controls.DRIVE_SLEW);
                SlewRateLimiter thetaSpeedLimiter = new SlewRateLimiter(Controls.STEER_SLEW);

                // Add a lambda making local variables related to the values
                return run(() -> {
                        double xSpeed = xSpeedSupplier.getAsDouble();
                        double ySpeed = ySpeedSupplier.getAsDouble();
                        double thetaSpeed = thetaSpeedSupplier.getAsDouble();

                        xSpeed = MathUtil.applyDeadband(xSpeed, Controls.DEADBAND);
                        ySpeed = MathUtil.applyDeadband(ySpeed, Controls.DEADBAND);
                        thetaSpeed = MathUtil.applyDeadband(thetaSpeed, Controls.DEADBAND);

                        xSpeed = Math.copySign(Math.pow(xSpeed, Controls.CURVE), xSpeed);
                        ySpeed = Math.copySign(Math.pow(ySpeed, Controls.CURVE), ySpeed);
                        thetaSpeed = Math.copySign(Math.pow(thetaSpeed, Controls.CURVE), thetaSpeed);

                        xSpeed = xSpeedLimiter.calculate(xSpeed);
                        ySpeed = ySpeedLimiter.calculate(ySpeed);
                        thetaSpeed = thetaSpeedLimiter.calculate(thetaSpeed);

                        // Values will show as between -1.0 and 1.0, so multiply by max driving velocity
                        // so values will be in m/s
                        xSpeed *= SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY.in(MetersPerSecond);
                        ySpeed *= SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY.in(MetersPerSecond);
                        thetaSpeed *= THETA_MAX_VELOCITY.in(RadiansPerSecond) * .75;

                        // if (isControlledRotationEnabled) {
                        // thetaSpeed =
                        // rotationController.calculate(drivetrain.getRotation().getRadians());
                        // }
                        if (isControlledRotationEnabled) {
                                if (rotationController.atGoal()) {
                                        isControlledRotationEnabled = false;
                                } else {
                                        thetaSpeed = rotationController
                                                        .calculate(drivetrain.getRotation().getRadians());
                                }
                        }

                        drivetrain.drive(new ChassisSpeeds(xSpeed, ySpeed, thetaSpeed), driveMode);
                }).withName("drivetrain.teleopDriveCommand");
        }

        @Override
        public Command controlledRotateCommand(Supplier<Angle> angle) {
                return Commands.run(() -> {
                        if (!isControlledRotationEnabled) {
                                rotationController.reset(drivetrain.getRotation().getRadians());
                        }
                        isControlledRotationEnabled = true;
                        if (Utils.isRobotRedAlliance())
                                rotationController.setGoal(angle.get().in(Radians) + Math.PI);
                        else
                                rotationController.setGoal(angle.get().in(Radians));
                }).withName("drivetrain.controlledRotateCommand");
        }

        /**
         * Command to take over drivetrain control and rotate the chassis to a specific
         * angle.
         * 
         * @param angle the angle to rotate to
         * @return the command
         */
        public Command standaloneControlledRotateCommand(Supplier<Angle> angle) {
                return Commands.run(() -> {
                        if (!isControlledRotationEnabled) {
                                rotationController.reset(drivetrain.getRotation().getRadians());
                        }

                        if (Utils.isRobotRedAlliance())
                                rotationController.setGoal(angle.get().in(Radians) + Math.PI);
                        else
                                rotationController.setGoal(angle.get().in(Radians));
                }).alongWith(run(() -> {
                        drivetrain.drive(new ChassisSpeeds(0, 0,
                                        rotationController
                                                        .calculate(drivetrain.getRotation().getRadians())));
                })).withName("drivetrain.standaloneControlledRotate");
        }

        @Override
        public Command disableControlledRotateCommand() {
                return Commands.runOnce(() -> {
                        isControlledRotationEnabled = false;
                }).withName("drivetrain.disableControlledRotateCommand");
        }

        @Override
        public Command wheelLockCommand() {
                return run(() -> {
                        drivetrain.setStates(new SwerveModuleState[] {
                                        new SwerveModuleState(0, Rotation2d.fromDegrees(45)),
                                        new SwerveModuleState(0, Rotation2d.fromDegrees(-45)),
                                        new SwerveModuleState(0, Rotation2d.fromDegrees(-45)),
                                        new SwerveModuleState(0, Rotation2d.fromDegrees(45))
                        });
                }).withName("drivetrain.wheelLock");
        }

        @Override
        public Command turnWheelsToAngleCommand(Angle angle) {
                return Commands.runOnce(() -> {
                        drivetrain.setStates(new SwerveModuleState[] {
                                        new SwerveModuleState(0, new Rotation2d(angle)),
                                        new SwerveModuleState(0, new Rotation2d(angle)),
                                        new SwerveModuleState(0, new Rotation2d(angle)),
                                        new SwerveModuleState(0, new Rotation2d(angle))
                        });
                }).withName("drivetrain.turnWheelsToAngle");
        }

        @Override
        public Command driveToPoseCommand(Supplier<Pose2d> poseSupplier) {
                return runOnce(() -> {
                        goalPose = poseSupplier.get();
                        Translation2d currentPosition = drivetrain.getPrecisePose().getTranslation();
                        Translation2d targetPosition = poseSupplier.get().getTranslation();

                        Translation2d toTarget = targetPosition.minus(currentPosition);
                        Rotation2d directionToTarget = toTarget.getAngle();

                        ChassisSpeeds currentSpeeds = drivetrain.getFieldRelativeSpeeds();
                        Translation2d currentVelocity = new Translation2d(currentSpeeds.vxMetersPerSecond,
                                        currentSpeeds.vyMetersPerSecond);

                        double velocityTarget = -currentVelocity.getNorm() * Math.cos(
                                        currentVelocity.getAngle().minus(directionToTarget).getRadians());

                        driveController.reset(toTarget.getNorm(), velocityTarget < 0 ? velocityTarget : 0);
                        rotationController.reset(drivetrain.getPrecisePose().getRotation().getRadians());
                }).andThen(run(() -> {
                        driveController.reset(
                                        drivetrain.getPrecisePose().getTranslation()
                                                        .getDistance(poseSupplier.get().getTranslation()),
                                        driveController.getSetpoint().velocity);
                        // using one controller (distance from pose) compared to two (x and y distance)
                        // so that we move in a straight line and not a curve
                        driveToPoseDistance = drivetrain.getPrecisePose().getTranslation()
                                        .getDistance(poseSupplier.get().getTranslation());

                        // prevents fast swapping of feedforward back and forth around setpoint
                        double ffScaler = MathUtil.clamp(
                                        (driveToPoseDistance - XY_FF_MIN_RANGE) / (XY_FF_MAX_RANGE - XY_FF_MIN_RANGE),
                                        0.0,
                                        1.0);

                        driveToPoseScalar = driveController.getSetpoint().velocity * ffScaler
                                        + driveController.calculate(
                                                        driveToPoseDistance, 0.0);
                        if (Utils.isRobotRedAlliance()) {
                                driveToPoseScalar *= -1;
                        }
                        if (driveController.atGoal())
                                driveToPoseScalar = 0.0;

                        double thetaVelocity = rotationController.getSetpoint().velocity * ffScaler
                                        + rotationController.calculate(
                                                        drivetrain.getPrecisePose().getRotation().getRadians(),
                                                        poseSupplier.get().getRotation().getRadians());

                        Translation2d driveVelocity = new Pose2d(
                                        new Translation2d(),
                                        drivetrain.getPrecisePose().getTranslation()
                                                        .minus(poseSupplier.get().getTranslation()).getAngle())
                                        .transformBy(new Transform2d(driveToPoseScalar, 0, Rotation2d.kZero))
                                        .getTranslation();

                        drivetrain.driveClosedLoop(
                                        new ChassisSpeeds(
                                                        driveVelocity.getX(),
                                                        driveVelocity.getY(),
                                                        thetaVelocity),
                                        DriveMode.FIELD_ORIENTED);
                })).withName("drivetrain.driveToPose");
        }

        @Override
        public Command followPathCommand(PathPlannerPath path) {
                return new FollowPathCommand(path, drivetrain::getPose, drivetrain::getChassisSpeeds,
                                drivetrain::driveClosedLoop,
                                new PPHolonomicDriveController(new PIDConstants(PATH_FOLLOWING_TRANSLATION_kP),
                                                new PIDConstants(PATH_FOLLOWING_ROTATION_kP)),
                                ROBOT_CONFIG, () -> Utils.isRobotRedAlliance(), this)
                                .andThen(() -> drivetrain.stop()).withName("drivetrain.followPathCommand");
        }

        @Override
        public Command driveDeltaCommand(Transform2d delta, PathConstraints constraints) {
                return new DeferredCommand(() -> followPathCommand(
                                new PathPlannerPath(
                                                PathPlannerPath.waypointsFromPoses(drivetrain.getPose(),
                                                                drivetrain.getPose().plus(delta)),
                                                constraints, new IdealStartingState(0.0, drivetrain.getRotation()),
                                                new GoalEndState(0.0,
                                                                drivetrain.getRotation().plus(delta.getRotation())))),
                                Set.of(this));
        }

        @Override
        public Command setDriveModeCommand(DriveMode driveMode) {
                return runOnce(() -> {
                        this.driveMode = driveMode;
                });
        }

        @Override //TODO QUESTIONABLE
        public Command resetGyroCommand() {
                return runOnce(() -> {
                        pigeon.setYaw(0);
                });
        }

        @Override
        public Command setDriveCurrentLimitCommand(Current currentLimit) {
                return Commands.runOnce(() -> {
                        drivetrain.setDriveCurrentLimits((int) currentLimit.in(Amps));
                }).withName("drivetrain.setDriveCurrentLimit");
        }

        @Override
        public Command coastMotorsCommand() {
                return runOnce(() -> {
                        drivetrain.stop();
                }).andThen(() -> {
                        drivetrain.setMotorNeutralModes(NeutralModeValue.Coast);
                }).finallyDo(() -> {
                        drivetrain.setMotorNeutralModes(NeutralModeValue.Brake);
                }).withInterruptBehavior(InterruptionBehavior.kCancelIncoming).withName("drivetrain.coastMotors");
        }

        @Override
        public Command sysIdDriveQuasistaticCommand(Direction direction) {
                return drivetrain.getSysIdDrive().quasistatic(direction).withName("drivetrain.sysIdDriveQuasistatic");
        }

        @Override
        public Command sysIdDriveDynamicCommand(Direction direction) {
                return drivetrain.getSysIdDrive().dynamic(direction).withName("drivetrain.sysIdDriveDynamic");
        }

        @Override
        public Command sysIdSteerQuasistaticCommand(Direction direction) {
                return drivetrain.getSysIdSteer().quasistatic(direction).withName("drivetrain.sysIdSteerQuasistatic");
        }

        @Override
        public Command sysIdSteerDynamicCommand(Direction direction) {
                return drivetrain.getSysIdSteer().dynamic(direction).withName("drivetrain.sysIdSteerDynamic");
        }

        public ChassisAccelerations getFieldRelativeAccelerations() {
                return new ChassisAccelerations(drivetrain.getFieldRelativeSpeeds(), lastFieldRelativeChassisSpeeds,
                                0.02);
        }

        public boolean rotationControllerAtGoal() {
                return rotationController.atGoal();
        }

        /**
         * Creates a command that drives the robot chassis to a specific pose. Will
         * self-cancel upon reaching the desired pose.
         * 
         * @param poseSupplier a supplier of the desired pose
         * @return the command
         */
        public Command driveToPoseUntilAtGoalCommand(Supplier<Pose2d> poseSupplier) {
                return driveToPoseCommand(poseSupplier)
                                .until(() -> Meters
                                                .of(poseSupplier.get().minus(drivetrain.getPrecisePose())
                                                                .getTranslation().getNorm())
                                                .isNear(Meters.zero(), 0.05))
                                .withName("drivetrain.driveToPoseUntilAtGoal");
        }

        @Override
        public void resetGyro() {
                // TODO Auto-generated method stub
                throw new UnsupportedOperationException("Unimplemented method 'resetGyro'");
        }

}
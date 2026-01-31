package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.FeetPerSecond;
import static edu.wpi.first.units.Units.FeetPerSecondPerSecond;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.techhounds.houndutil.houndlib.subsystems.BaseSwerveDrive;
import com.techhounds.houndutil.houndlib.swerve.KrakenCoaxialSwerveModule;
import com.techhounds.houndutil.houndlib.swerve.KrakenCoaxialSwerveModule.SwerveConstants;
import com.techhounds.houndutil.houndlib.swerve.KrakenSwerveDrive;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.system.plant.DCMotor;

import edu.wpi.first.units.measure.Angle;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;


import frc.robot.subsystems.Drivetrain.Constants.BackLeft;
import frc.robot.subsystems.Drivetrain.Constants.BackRight;
import frc.robot.subsystems.Drivetrain.Constants.FrontLeft;
import frc.robot.subsystems.Drivetrain.Constants.FrontRight;

import static frc.robot.subsystems.Drivetrain.Constants.*;



public class Drivetrain extends SubsystemBase implements BaseSwerveDrive{
    public static final class Constants {
        public static final SwerveConstants SWERVE_CONSTANTS = new SwerveConstants();
        static {
            SWERVE_CONSTANTS.DRIVE_kP = 0.0; // TODO
            SWERVE_CONSTANTS.DRIVE_kI = 0.0; // TODO
            SWERVE_CONSTANTS.DRIVE_kD = 0.0; // TODO
            SWERVE_CONSTANTS.DRIVE_kS = 0.0; // TODO
            SWERVE_CONSTANTS.DRIVE_kV = 0.0; // TODO
            SWERVE_CONSTANTS.DRIVE_kA = 0.0; // TODO

            SWERVE_CONSTANTS.STEER_kP = 0.0; // TODO
            SWERVE_CONSTANTS.STEER_kI = 0.0; // TODO
            SWERVE_CONSTANTS.STEER_kD = 0.0; // TODO
            SWERVE_CONSTANTS.STEER_kS = 0.0; // TODO
            SWERVE_CONSTANTS.STEER_kV = 0.0; // TODO
            SWERVE_CONSTANTS.STEER_kA = 0.0; // TODO

            SWERVE_CONSTANTS.DRIVE_GEARING = 675.0 / 112.0; // TODO
            SWERVE_CONSTANTS.STEER_GEARING = 287.0 / 11.0; // TODO
            SWERVE_CONSTANTS.COUPLING_RATIO = 54.0 / 16.0; // TODO
            SWERVE_CONSTANTS.DRIVE_ENCODER_ROTATIONS_TO_METERS = SWERVE_CONSTANTS.WHEEL_CIRCUMFERENCE.in(Meters) / SWERVE_CONSTANTS.DRIVE_GEARING;
            SWERVE_CONSTANTS.STEER_ENCODER_ROTATIONS_TO_RADIANS = 2.0 * Math.PI / SWERVE_CONSTANTS.STEER_GEARING;
            SWERVE_CONSTANTS.WHEEL_CIRCUMFERENCE = Inches.of(4.0).times(Math.PI);

            SWERVE_CONSTANTS.MAX_DRIVING_VELOCITY = FeetPerSecond.of(16.8); //TODO test
            SWERVE_CONSTANTS.MAX_DRIVING_ACCELERATION = FeetPerSecondPerSecond.of(0.0); // TODO test
            SWERVE_CONSTANTS.MAX_STEER_VELOCITY = RotationsPerSecond.of(0.0); // TODO test
            SWERVE_CONSTANTS.MAX_STEER_ACCELERATION = RotationsPerSecondPerSecond.of(0.0); // TODO test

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
            public static final int ENCODER_ID = 0;
            public static final Angle ENCODER_OFFSET = Degrees.of(0.0);
        }
        public static final class FrontRight {
            public static final int DRIVE_ID = 3;
            public static final int STEER_ID = 4;
            public static final int ENCODER_ID = 1;
            public static final Angle ENCODER_OFFSET = Degrees.of(0.0);
        }

        public static final class BackLeft {
            public static final int DRIVE_ID = 5;
            public static final int STEER_ID = 6;
            public static final int ENCODER_ID = 2;
            public static final Angle ENCODER_OFFSET = Degrees.of(0.0);
        }

        public static final class BackRight {
            public static final int DRIVE_ID = 7;
            public static final int STEER_ID = 8;
            public static final int ENCODER_ID = 3;
            public static final Angle ENCODER_OFFSET = Degrees.of(0.0);
        }
        

        public static final boolean DRIVE_INVERTED = true; // TODO
        public static final boolean STEER_INVERTED = true; // TODO
        public static final boolean ENCODER_INVERTED = true; //TODO

        public static final double TRACK_WIDTH = 0.0; //TODO
        public static final double WHEEL_BASE = 0.0;

        public static final Translation2d FRONT_LEFT_LOCATION =
            new Translation2d(WHEEL_BASE / 2.0,  TRACK_WIDTH / 2.0);
        public static final Translation2d FRONT_RIGHT_LOCATION =
            new Translation2d(WHEEL_BASE / 2.0, -TRACK_WIDTH / 2.0);
        public static final Translation2d BACK_LEFT_LOCATION =
            new Translation2d(-WHEEL_BASE / 2.0,  TRACK_WIDTH / 2.0);
        public static final Translation2d BACK_RIGHT_LOCATION =
            new Translation2d(-WHEEL_BASE / 2.0, -TRACK_WIDTH / 2.0);

        public static final SwerveDriveKinematics KINEMATICS =
            new SwerveDriveKinematics(
                FRONT_LEFT_LOCATION,
                FRONT_RIGHT_LOCATION,
                BACK_LEFT_LOCATION,
                BACK_RIGHT_LOCATION
            );

        public static final String CAN_BUS = ("canivore");
        public static final int PIGEON_ID = 0;
        
        
    }
        private final Pigeon2 pigeon = new Pigeon2(PIGEON_ID, CAN_BUS);
        private final DriveMode driveMode = DriveMode.FIELD_ORIENTED;



        private final SysIdRoutine.Config sysIdConfigDrive =
            new SysIdRoutine.Config();
        private final SysIdRoutine.Config sysIdConfigSteer =
            new SysIdRoutine.Config();

        private final KrakenCoaxialSwerveModule frontLeft = new KrakenCoaxialSwerveModule(
            FrontLeft.DRIVE_ID,
            FrontLeft.STEER_ID, 
            FrontLeft.ENCODER_ID, 
            CAN_BUS, 
            DRIVE_INVERTED, 
            STEER_INVERTED, 
            ENCODER_INVERTED, 
            FrontLeft.ENCODER_OFFSET, 
            SWERVE_CONSTANTS);
        private final KrakenCoaxialSwerveModule frontRight = new KrakenCoaxialSwerveModule(
            FrontRight.DRIVE_ID,
            FrontRight.STEER_ID, 
            FrontRight.ENCODER_ID, 
            CAN_BUS, 
            DRIVE_INVERTED, 
            STEER_INVERTED, 
            ENCODER_INVERTED, 
            FrontRight.ENCODER_OFFSET, 
            SWERVE_CONSTANTS);
        private final KrakenCoaxialSwerveModule backLeft = new KrakenCoaxialSwerveModule(
            BackLeft.DRIVE_ID,
            BackLeft.STEER_ID, 
            BackLeft.ENCODER_ID, 
            CAN_BUS, 
            DRIVE_INVERTED, 
            STEER_INVERTED, 
            ENCODER_INVERTED, 
            BackLeft.ENCODER_OFFSET, 
            SWERVE_CONSTANTS);
        private final KrakenCoaxialSwerveModule backRight = new KrakenCoaxialSwerveModule(
            BackRight.DRIVE_ID,
            BackRight.STEER_ID, 
            BackRight.ENCODER_ID, 
            CAN_BUS, 
            DRIVE_INVERTED, 
            STEER_INVERTED, 
            ENCODER_INVERTED, 
            BackRight.ENCODER_OFFSET, 
            SWERVE_CONSTANTS);
            
        private final KrakenSwerveDrive swerveDrive = new KrakenSwerveDrive(
            frontLeft, 
            frontRight, 
            backLeft, 
            backRight,
            pigeon,
            driveMode,
            KINEMATICS, 
            SWERVE_CONSTANTS, 
            this, 
            sysIdConfigDrive, 
            sysIdConfigSteer, 
            1
        );




    @Override
    public Command teleopDriveCommand(DoubleSupplier xSpeedSupplier, DoubleSupplier ySpeedSupplier,
            DoubleSupplier thetaSpeedSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'teleopDriveCommand'");
    }

    @Override
    public Command controlledRotateCommand(DoubleSupplier angle) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'controlledRotateCommand'");
    }

    @Override
    public Command disableControlledRotateCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'disableControlledRotateCommand'");
    }

    @Override
    public Command wheelLockCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'wheelLockCommand'");
    }

    @Override
    public Command turnWheelsToAngleCommand(double angle) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'turnWheelsToAngleCommand'");
    }

    @Override
    public Command driveToPoseCommand(Supplier<Pose2d> pose) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'driveToPoseCommand'");
    }

    @Override
    public Command followPathCommand(PathPlannerPath path) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'followPathCommand'");
    }

    @Override
    public Command driveDeltaCommand(Transform2d delta, PathConstraints constraints) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'driveDeltaCommand'");
    }

    @Override
    public Command setDriveModeCommand(DriveMode driveMode) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setDriveModeCommand'");
    }

    @Override
    public Command resetGyroCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'resetGyroCommand'");
    }

    @Override
    public Command setDriveCurrentLimitCommand(int currentLimit) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setDriveCurrentLimitCommand'");
    }

    @Override
    public Command coastMotorsCommand() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'coastMotorsCommand'");
    }

    @Override
    public Command sysIdDriveQuasistaticCommand(Direction direction) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'sysIdDriveQuasistaticCommand'");
    }

    @Override
    public Command sysIdDriveDynamicCommand(Direction direction) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'sysIdDriveDynamicCommand'");
    }

    @Override
    public Command sysIdSteerQuasistaticCommand(Direction direction) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'sysIdSteerQuasistaticCommand'");
    }

    @Override
    public Command sysIdSteerDynamicCommand(Direction direction) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'sysIdSteerDynamicCommand'");
    }


}

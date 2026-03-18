package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Volts;
import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.techhounds.houndutil.houndlib.oi.CommandVirpilConstellationAlpha;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.subsystems.*;
import static frc.robot.Constants.*;
import static frc.robot.subsystems.Pivot.*;

public class Controls {
        Supplier<Pose2d> targetPoseSupplier = () -> new Pose2d(
                        new Translation2d(Units.Meters.of(1.0), Units.Meters.of(1.0)),
                        new Rotation2d() // default rotation = 0 radians
        );

        public static void configureControls(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Climber climber, AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
                        ShotCalculator shotCalculator, Music music) {

                CommandVirpilConstellationAlpha joystick = new CommandVirpilConstellationAlpha(port);

                Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

                drivetrain.setDefaultCommand(
                                drivetrain.teleopDriveCommand(
                                                () -> -joystick.getY(),
                                                () -> -joystick.getX(),
                                                () -> -joystick.getTwist()));


                joystick.topRightHatDown().onTrue(drivetrain.resetGyroCommand());

                // When press on small joystick, aligns drivetrain using controlled rotate to
                // the vector
                joystick.stickButton().whileTrue(drivetrain.controlledRotateCommand(
                                () -> Units.Radians.of(Math.atan2(joystick.getY(), joystick.getX()))));

                joystick.redButton().toggleOnTrue(RobotCommands.prepShootBasicCommand(shooter,
                                hopper, intake));

                // Aligns to 0 or 180 degrees to align going under trench
                joystick.topRightHatUp().onTrue(
                                RobotCommands.alignTrenchCommand(drivetrain));

                joystick.pinkieButton().onTrue(drivetrain.disableControlledRotateCommand());

                joystick.centerTopHatDown().toggleOnTrue(feeder.setVoltageCommand(() -> Units.Volts.of(6)));

                joystick.blackThumbButton().onTrue(
                                drivetrain.driveToPoseCommand(() -> frc.robot.Constants.SHOOT_POSITION_RIGHT.SHOOT_POS));

                joystick.bottomHatUp().whileTrue(arm.setOverridenSpeedCommand(() -> -0.5));
                joystick.bottomHatDown().whileTrue(arm.setOverridenSpeedCommand(() -> 0.3));

                joystick.bottomHatRight().whileTrue(intake.setVoltageCommand(() -> Units.Volts.of(-9)));
                joystick.bottomHatLeft().whileTrue(feeder.setOverridenSpeedCommand(() -> -0.2));

                joystick.centerTopHatUp().toggleOnTrue(
                                Commands.sequence(
                                                hopper.setOverridenSpeedCommand(() -> 0.5).withTimeout(1),
                                                hopper.setOverridenSpeedCommand(() -> 0.5).withTimeout(1))
                                                .repeatedly());

                joystick.centerTopHatLeft().toggleOnTrue(intake.setVoltageCommand(() -> Units.Volts.of(1
                                * 12)));

                joystick.centerTopHatRight()
                                .toggleOnTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(55)));

        }

        public static void configureControlsXbox(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Climber climber, AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
                        Music music, ShotCalculator shotCalculator) {
                CommandXboxController controller = new CommandXboxController(port);

                // intake.setDefaultCommand(intake.setOverridenSpeedCommand(() ->
                // controller.getLeftY()));
                // controller.a().whileTrue(
                // shooter.spinAtVelocityCommand(
                // () -> Shooter.Constants.DISTANCE_TO_SHOT_SPEED
                // .get(shotCalculator.distanceTargetPosition())));

                // CONTROLLED ROTATE
                controller.b().whileTrue(drivetrain.controlledRotateCommand(() -> Degrees.of(135)));
                // controller.x().whileTrue(drivetrain.controlledRotateCommand(() ->
                // Degrees.of(270)));
                controller.y().onTrue(drivetrain.disableControlledRotateCommand());

                controller.x().whileTrue(
                                drivetrain.controlledRotateCommand(() -> shotCalculator.angleTargetPosition()));

                // controller.leftBumper().whileTrue(arm.setOverridenSpeedCommand(() -> 0.6));
                // controller.rightBumper().whileTrue(arm.setOverridenSpeedCommand(() -> -0.6));

                controller.leftBumper().whileTrue(arm.setVoltageCommand(()->Units.Volts.of(12*0.6)));
                                controller.rightBumper().whileTrue(arm.setVoltageCommand(()->Units.Volts.of(-12*0.6)));

                                // MUSIC
                // controller.a().onTrue(music.playCommand());
                // controller.leftBumper().onTrue(music.incrementSongCommand(-1));
                // controller.rightBumper().onTrue(music.incrementSongCommand(1));

                // ANGLE ADJUST CONTROL
                // controller.x().onTrue(
                
                pivot.resetPositionCommand();
                // controller.b().whileTrue(pivot.setOverridenSpeedCommand(() ->
                // controller.getRightY()/6));
                // controller.a().whileTrue(pivot.moveToArbitraryPositionCommand(() ->
                // Units.Degrees.of(64.75)));
                // controller.b().whileTrue(pivot.moveToArbitraryPositionCommand(() ->
                // Units.Degrees.of(75)));
                // controller.y().whileTrue(pivot.moveToArbitraryPositionCommand(() ->
                // Units.Degrees.of(87)));

                // HOPPER VOLTAGE TESTING
                controller.b().whileTrue(hopper.setOverridenSpeedCommand(() -> controller.getLeftY()));

                // ANGLE ADJUST TESTING
                // controller.a().whileTrue(pivot.moveToArbitraryPositionCommand(() -> {
                // Angle launchTarget = Units.Degrees.of(65);
                // Angle pivotTarget = pivot.convertLaunchToMotor(launchTarget);
                // System.out.println(pivotTarget.in(Units.Degrees));
                // return pivotTarget;
                // }));
                // controller.rightTrigger().whileTrue(pivot.setOverridenSpeedCommand(() ->
                // 0.05));

                controller.start().onTrue(Commands.runOnce(SignalLogger::start));
                controller.back().onTrue(Commands.runOnce(SignalLogger::stop));

                // DRIVETRAIN DRIVE
                // controller.a().whileTrue(drivetrain.sysIdDriveDynamicCommand(Direction.kForward));
                // controller.b().whileTrue(drivetrain.sysIdDriveDynamicCommand(Direction.kReverse));
                // controller.x().whileTrue(drivetrain.sysIdDriveQuasistaticCommand(Direction.kForward));
                // controller.y().whileTrue(drivetrain.sysIdDriveQuasistaticCommand(Direction.kReverse));

                // DRIVETRAIN STEER
                // controller.a().whileTrue(drivetrain.sysIdSteerDynamicCommand(Direction.kForward));
                // controller.b().whileTrue(drivetrain.sysIdSteerDynamicCommand(Direction.kReverse));
                // controller.x().whileTrue(drivetrain.sysIdSteerQuasistaticCommand(Direction.kForward));
                // controller.y().whileTrue(drivetrain.sysIdSteerQuasistaticCommand(Direction.kReverse));


        }

        public static void configureControlsOperator(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot,
                        Arm arm,
                        Climber climber, AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
                        ShotCalculator shotCalculator, Music music) {
                CommandXboxController controller = new CommandXboxController(port);

                controller.leftBumper().whileTrue(arm.setOverridenSpeedCommand(() -> 0.6));
                controller.rightBumper().whileTrue(arm.setOverridenSpeedCommand(() -> -0.6));

                controller.x().onTrue(drivetrain.resetGyroCommand());

                controller.a().whileTrue(
                                drivetrain.controlledRotateCommand(
                                                () -> Units.Radians.of(Math.atan2(controller.getLeftY(),
                                                                controller.getLeftX()))));
        }

        public static void configureControlsSim(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Climber climber, AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
                        ShotCalculator shotCalculator, Music music) {

                CommandVirpilConstellationAlpha joystick = new CommandVirpilConstellationAlpha(port);

                Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

                drivetrain.setDefaultCommand(
                                drivetrain.teleopDriveCommand(
                                                () -> -joystick.getY(),
                                                () -> -joystick.getX(),
                                                () -> -joystick.getTwist()));

                joystick.redButton().onTrue(drivetrain.controlledRotateCommand(() -> Units.Degrees.of(45)));
                joystick.blackThumbButton().whileTrue(drivetrain.disableControlledRotateCommand());
                joystick.pinkieButton().whileTrue(drivetrain.controlledRotateCommand(() -> Units.Degrees.of(150)));

        }
}
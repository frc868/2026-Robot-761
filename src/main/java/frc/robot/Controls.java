package frc.robot;

import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.techhounds.houndutil.houndlib.oi.CommandVirpilConstellationAlpha;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.*;

public class Controls {

        public static void configureControls(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        ShotCalculator shotCalculator, Music music) {

                CommandVirpilConstellationAlpha joystick = new CommandVirpilConstellationAlpha(port);

                Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

                drivetrain.setDefaultCommand(
                                drivetrain.teleopDriveCommand(
                                                () -> -joystick.getY(),
                                                () -> -joystick.getX(),
                                                () -> -joystick.getTwist()));
                // Experiental
                joystick.centerTopHatButton().whileTrue(
                                drivetrain.controlledRotateCommand(() -> shotCalculator.angleTargetPosition()));

                joystick.redButton().whileTrue(drivetrain.driveToPoseCommand(
                                () -> RobotCommands.getClosestPointOnShootingArc(drivetrain.drivetrain.getPose())));

                joystick.pinkieButton().onTrue(drivetrain.disableControlledRotateCommand());

                joystick.blackThumbButton().toggleOnTrue(
                                drivetrain.controlledRotateCommand(() -> RobotCommands.alignTrenchAngle(drivetrain)));

                joystick.triggerSoftPress()
                                .whileTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(45)));
                joystick.triggerHardPress()
                                .whileTrue(RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake, arm));

                // BREAK
                joystick.topRightHatDown().onTrue(drivetrain.resetGyroCommand().ignoringDisable(true));

                // BREAK
                joystick.centerTopHatLeft().toggleOnTrue(Commands.parallel(
                                intake.reverseRollersCommand(),
                                feeder.setVoltageCommand(() -> Units.Volts.of(-5)),
                                hopper.setVoltageCommand(() -> Units.Volts.of(-5))));

                joystick.centerTopHatUp()
                                .onTrue(RobotCommands.retractIntakeCommand(arm));

                joystick.centerTopHatDown()
                                .onTrue(RobotCommands.retractIntakeCommand(arm));

                // BREAK
                joystick.centerBottomHatDown()
                                .toggleOnTrue(RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake, arm));

                // BREAK
                joystick.bottomHatRight()
                                .whileTrue(drivetrain.controlledRotateCommand(
                                                () -> RobotCommands.alignTrenchAngle(drivetrain)));

                joystick.bottomHatLeft().toggleOnTrue(intake.setOverridenSpeedCommand(() -> 1.0));

                joystick.bottomHatButton().onTrue(RobotCommands.bobIntakeCommand(arm));

        }

        public static void configureControlsSim(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        ShotCalculator shotCalculator, Music music) {

                CommandVirpilConstellationAlpha joystick = new CommandVirpilConstellationAlpha(port);

                Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

                drivetrain.setDefaultCommand(
                                drivetrain.teleopDriveCommand(
                                                () -> -joystick.getY(),
                                                () -> -joystick.getX(),
                                                () -> -joystick.getTwist()));

                joystick.redButton().toggleOnTrue(
                                drivetrain.controlledRotateCommand(() -> shotCalculator.angleTargetPosition()));

                joystick.blackThumbButton().toggleOnTrue(
                                drivetrain.driveToPoseCommand(() -> RobotCommands.alignStaticShoot(drivetrain)));

                joystick.pinkieButton().whileTrue(
                                drivetrain.controlledRotateCommand(() -> RobotCommands.alignTrenchAngle(drivetrain)));

        }

        public static void configureControlsXbox(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Music music, ShotCalculator shotCalculator) {
                CommandXboxController controller = new CommandXboxController(port);
                // MATCH CONTROLS
                // controller.a().whileTrue(drivetrain.wheelLockCommand());
                // controller.x().whileTrue(arm.setOverridenSpeedCommand(() -> 0.3)); // up
                // controller.y().whileTrue(arm.setOverridenSpeedCommand(() -> -0.3)); // down

                controller.y().toggleOnTrue(intake.setVoltageCommand(() -> Units.Volts.of(1)));

                // controller.a().toggleOnTrue(intake.reverseRollersCommand());

                controller.b().toggleOnTrue(intake.setOverridenSpeedCommand(() -> 1.0));
                controller.x().toggleOnTrue(intake.setOverridenSpeedCommand(() -> 0.5));

                controller.a().whileTrue(intake.setOverridenSpeedCommand(() -> controller.getRightY() * 12));
                // intake.setDefaultCommand(intake.setOverridenSpeedCommand(() ->
                // controller.getLeftY()));
                // controller.a().whileTrue(
                // shooter.spinAtVelocityCommand(
                // () -> Shooter.Constants.DISTANCE_TO_SHOT_SPEED
                // .get(shotCalculator.distanceTargetPosition())));

                // controller.b().whileTrue(hopper.setOverridenSpeedCommand(() ->
                // controller.getLeftY()));

                // controller.leftBumper().whileTrue(arm.setOverridenSpeedCommand(() -> 0.6));
                // controller.rightBumper().whileTrue(arm.setOverridenSpeedCommand(() -> -0.6));

                // MUSIC
                // controller.a().onTrue(music.playCommand());
                // controller.leftBumper().onTrue(music.incrementSongCommand(-1));
                // controller.rightBumper().onTrue(music.incrementSongCommand(1));

                // ANGLE ADJUST CONTROL
                // controller.x().onTrue(

                // controller.b().whileTrue(pivot.setOverridenSpeedCommand(() ->
                // controller.getRightY()/6));
                // controller.a().whileTrue(pivot.moveToArbitraryPositionCommand(() ->
                // Units.Degrees.of(64.75)));
                // controller.b().whileTrue(pivot.moveToArbitraryPositionCommand(() ->
                // Units.Degrees.of(75)));
                // controller.y().whileTrue(pivot.moveToArbitraryPositionCommand(() ->
                // Units.Degrees.of(87)));

                // HOPPER VOLTAGE TESTING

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

        }
}
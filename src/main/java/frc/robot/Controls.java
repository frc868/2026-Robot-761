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
                                .whileTrue(shooter.spinAtVelocityCommand(() -> Shooter.Constants.NORMAL_SPEED));

                joystick.triggerSoftPress()
                                .whileTrue(feeder.setOverridenSpeedCommand(() -> -0.5));
                joystick.triggerHardPress()
                                .whileTrue(RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake, arm));

                // BREAK
                joystick.topRightHatDown().onTrue(drivetrain.resetGyroCommand().ignoringDisable(true));

                joystick.topRightHatUp().onTrue(drivetrain.disableControlledRotateCommand());

                // BREAK
                joystick.centerTopHatLeft().toggleOnTrue(Commands.parallel(
                                intake.reverseRollersCommand(),
                                feeder.setVoltageCommand(() -> Units.Volts.of(-5)),
                                hopper.setVoltageCommand(() -> Units.Volts.of(-5))));

                joystick.centerTopHatUp()
                                .onTrue(RobotCommands.retractIntakeCommand(arm));

                joystick.centerTopHatDown()
                                .onTrue(RobotCommands.deployIntakeCommand(arm));

                // BREAK
                joystick.centerBottomHatDown()
                                .toggleOnTrue(RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake, arm));

                // BREAK
                joystick.bottomHatRight()

                                .whileTrue(drivetrain.controlledRotateCommand(
                                                () -> RobotCommands.alignTrenchAngle(drivetrain)));

                joystick.bottomHatLeft().toggleOnTrue(intake.setOverridenSpeedCommand(() -> 0.6));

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

                // controller.a().whileTrue(
                //                 shooter.spinAtVelocityCommand(() -> Shooter.Constants.DISTANCE_TO_RPS
                //                                 .get(shotCalculator.distanceTargetPosition())));
                                                
                // controller.a().whileTru
                // e(shooter.spinAtVelocityCommand(()->Shooter.Constants.NORMAL_SPEED));
                // controller.b().whileTrue(shooter.setOverridenSpeedCommand(()->controller.getLeftY()/12));

                // MATCH CONTROLS
                // // controller.a().whileTrue(drivetrain.wheelLockCommand());
                // controller.x().whileTrue(arm.setOverridenSpeedCommand(() -> 0.3)); // up
                // controller.y().whileTrue(arm.setOverridenSpeedCommand(() -> -0.3)); // down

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

                controller.leftBumper().onTrue(pivot.resetPositionCommand().ignoringDisable(true));
                controller.rightBumper().whileTrue(pivot.setOverridenSpeedCommand(() -> 0.2));

                controller.x().whileTrue(pivot.setOverridenSpeedCommand(() -> controller.getRightY() * 1.5));

                controller.a().whileTrue(pivot.moveToArbitraryPositionCommand(()->Pivot.Constants.Position.MIN.value));
                controller.b().whileTrue(pivot.moveToArbitraryPositionCommand(() -> Units.Degrees.of(-20)));
                controller.y().whileTrue(pivot.moveToArbitraryPositionCommand(() -> Units.Degrees.of(controller.getLeftY() * -23)));
                
                controller.povLeft().whileTrue(pivot.moveToCurrentGoalCommand());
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
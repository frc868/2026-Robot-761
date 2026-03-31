package frc.robot;

import com.ctre.phoenix6.SignalLogger;
import com.techhounds.houndutil.houndlib.oi.CommandVirpilConstellationAlpha;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.*;

public class Controls {

        public static void configureControls(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Music music, Superstructure superstructure) {

                CommandVirpilConstellationAlpha joystick = new CommandVirpilConstellationAlpha(port);

                drivetrain.setDefaultCommand(
                                drivetrain.teleopDriveCommand(
                                                () -> -joystick.getY(),
                                                () -> -joystick.getX(),
                                                () -> -joystick.getTwist()));
                // Experiental
                joystick.centerTopHatButton().whileTrue(
                                drivetrain.controlledRotateCommand(() -> superstructure.getFaceHubAngle()));

                joystick.redButton().whileTrue(drivetrain.driveToPoseCommand(
                                () -> superstructure.getClosestPointOnShootingArc()));

                joystick.pinkieButton().onTrue(drivetrain.disableControlledRotateCommand());

                joystick.blackThumbButton().toggleOnTrue(
                                drivetrain.controlledRotateCommand(() -> superstructure.alignTrenchAngle()));

                joystick.triggerSoftPress()
                                .whileTrue(shooter.spinAtVelocityCommand(() -> Shooter.Constants.NORMAL_SPEED));

                joystick.triggerSoftPress()
                                .whileTrue(feeder.setOverridenSpeedCommand(() -> -0.5));

                joystick.triggerHardPress()
                                .whileTrue(superstructure.shootSequenceCommand());

                joystick.triggerSoftPress().toggleOnFalse(intake.runRollersCommand());
                

                // BREAK
                joystick.topRightHatDown().onTrue(drivetrain.resetGyroCommand().ignoringDisable(true));

                joystick.topRightHatUp().onTrue(drivetrain.disableControlledRotateCommand());

                // BREAK
                joystick.centerTopHatRight().whileTrue(superstructure.shootAnywhereCommand());

                joystick.centerTopHatLeft().toggleOnTrue(Commands.parallel(
                                intake.reverseRollersCommand(),
                                feeder.setVoltageCommand(() -> Units.Volts.of(-5)),
                                hopper.setVoltageCommand(() -> Units.Volts.of(-5))));

                joystick.centerTopHatUp()
                                .onTrue(superstructure.retractIntakeCommand());

                joystick.centerTopHatDown()
                                .onTrue(superstructure.deployIntakeCommand());

                // BREAK
                joystick.centerBottomHatDown()
                                .toggleOnTrue(superstructure.shootSequenceCommand());

                // BREAK
                joystick.bottomHatRight()

                                .whileTrue(drivetrain.controlledRotateCommand(
                                                () -> superstructure.alignTrenchAngle()));

                joystick.bottomHatLeft().toggleOnTrue(intake.setOverridenSpeedCommand(() -> 0.6));

                joystick.bottomHatButton().onTrue(superstructure.bobIntakeCommand());

        }

        public static void configureControlsSim(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Music music, Superstructure superstructure) {

                CommandVirpilConstellationAlpha joystick = new CommandVirpilConstellationAlpha(port);

                drivetrain.setDefaultCommand(
                                drivetrain.teleopDriveCommand(
                                                () -> -joystick.getY(),
                                                () -> -joystick.getX(),
                                                () -> -joystick.getTwist()));

                joystick.redButton().toggleOnTrue(
                                drivetrain.controlledRotateCommand(() -> superstructure.getFaceHubAngle()));

                joystick.blackThumbButton().toggleOnTrue(
                                drivetrain.driveToPoseCommand(() -> superstructure.alignStaticShoot()));

                joystick.pinkieButton().whileTrue(
                                drivetrain.controlledRotateCommand(() -> superstructure.alignTrenchAngle()));

        }

        public static void configureControlsXbox(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Music music, Superstructure superstructure) {
                CommandXboxController controller = new CommandXboxController(port);


                controller.a().onTrue(pivot.moveToArbitraryPositionCommand(()->Units.Degrees.of(-20)));
                controller.a().onTrue(pivot.moveToArbitraryPositionCommand(()->Units.Degrees.of(-3)));
                controller.a().onTrue(pivot.moveToArbitraryPositionCommand(()->Units.Degrees.of(-15)));
                controller.a().onTrue(pivot.moveToArbitraryPositionCommand(()->Units.Degrees.of(-10)));

                // shooter.setDefaultCommand(shooter.setOverridenSpeedCommand(()->controller.getLeftY()));

                // controller.a().whileTrue(
                // shooter.spinAtVelocityCommand(() -> Shooter.Constants.DISTANCE_TO_RPS
                // .get(shotCalculator.distanceTargetPosition())));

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

                // controller.leftBumper().onTrue(arm.resetPositionCommand().ignoringDisable(true));

                // controller.x().whileTrue(arm.setVoltageCommand(() ->
                // Units.Volts.of(-controller.getRightY() * 12)));

                // controller.leftBumper().whileTrue(arm.setVoltageCommand(() ->
                // Units.Volts.of(0.91)));
                // controller.rightBumper().whileTrue(arm.setVoltageCommand(() ->
                // Units.Volts.of(0.92)));

                // controller.a().whileTrue(arm.setVoltageCommand(() -> Units.Volts.of(0.93)));
                // controller.b().whileTrue(arm.setVoltageCommand(() -> Units.Volts.of(0.94)));
                // controller.x().whileTrue(arm.setVoltageCommand(() -> Units.Volts.of(0.95)));
                // controller.y().whileTrue(arm.setVoltageCommand(() -> Units.Volts.of(0.9)));

                // arm.setDefaultCommand(arm.setVoltageCommand(()->Units.Volts.of(controller.getLeftY())));

                // controller.b().whileTrue(arm.moveToArbitraryPositionCommand(() -> Units.Degrees.of(50)));

                // controller.a().whileTrue(arm.moveToArbitraryPositionCommand(() ->
                // Units.Degrees.of(0)));
                controller.povLeft().whileTrue(arm.moveToCurrentGoalCommand());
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
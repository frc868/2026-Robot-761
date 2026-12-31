package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.SignalLogger;
import com.techhounds.houndutil.houndlib.oi.CommandVirpilConstellationAlpha;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.*;

public class Controls {

        public static void configureOutreachControls(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot,
                        Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Music music, Superstructure superstructure, LEDs leds) {

                CommandVirpilConstellationAlpha joystick = new CommandVirpilConstellationAlpha(port);
                // CommandXboxController controller = new CommandXboxController(1);

                drivetrain.setDefaultCommand(
                                drivetrain.teleopDriveCommand(
                                                () -> -joystick.getY() * 0.55,
                                                () -> -joystick.getX() * 0.55,
                                                () -> -joystick.getTwist() * 0.55));

                joystick.redButton().toggleOnFalse(intake.setVoltageCommand(() -> Units.Volts.of(6)));

                joystick.triggerSoftPress()
                                .whileTrue(superstructure.shootSomewhereCommand(0.5));

                joystick.triggerHardPress()
                                .whileTrue(superstructure.prepShootSomewhereCommand(0.2));

                // GYRO RESET
                joystick.topRightHatDown().onTrue(drivetrain.resetGyroCommand().ignoringDisable(true));

                // BREAK

                joystick.centerTopHatDown().onTrue(music.playCommand().ignoringDisable(true));
                joystick.centerTopHatUp().onTrue(music.stopCommand().ignoringDisable(true));
                joystick.centerTopHatLeft().onTrue(music.incrementSongCommand(-1).ignoringDisable(true));
                joystick.centerTopHatRight().onTrue(music.incrementSongCommand(1).ignoringDisable(true));

                // joystick.redButton().onTrue(music.complexOrchestraTestCommand());

                // joystick.centerTopHatUp().whileTrue(arm.setVoltageCommand(()
                                                                         // ->
                // Units.Volts.of(4)));

                // joystick.bottomHatLeft().toggleOnTrue(intake.setVoltageCommand(()->Units.Volts.of(6)));

        }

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
                                drivetrain.controlledRotateCommand(
                                                () -> superstructure.getFaceHubAngle(
                                                                () -> joystick.getStickX() * 10.0)));

                joystick.redButton().whileTrue(drivetrain.driveToPoseCommand(
                                () -> superstructure.getClosestPointOnShootingArc()));

                joystick.blackThumbButton().whileTrue(superstructure.shootAnywhereAutoCommand());
                joystick.pinkieButton().whileTrue(superstructure.outTakeCommand());
                joystick.pinkieButton().toggleOnFalse(intake.runRollersCommand());
                joystick.triggerSoftPress()
                                .whileTrue(superstructure.prepShootCommand());

                joystick.dialSoftPress().whileTrue(superstructure.outTakeCommand());
                // run intake after shoot sequence
                joystick.triggerSoftPress().toggleOnFalse(intake.runRollersCommand());

                joystick.triggerHardPress()
                                .whileTrue(superstructure.shootAnywhereCommand(() -> joystick.getStickX()));
                joystick.triggerHardPress()
                                .onFalse(intake.setVoltageCommand(() -> Units.Volts.of(-3)).withTimeout(0.5));

                // BREAK
                joystick.topRightHatDown().onTrue(drivetrain.resetGyroCommand().ignoringDisable(true));

                joystick.topRightHatUp().onTrue(drivetrain.disableControlledRotateCommand());

                // BREAK

                joystick.centerTopHatRight().whileTrue(arm.setVoltageCommand(() -> Units.Volts.of(-12)));
                joystick.centerTopHatUp().whileTrue(arm.setVoltageCommand(() -> Units.Volts.of(12)));
                // joystick.centerTopHatUp()
                // .onTrue(superstructure.retractIntakeCommand());

                joystick.centerTopHatDown()
                                .onTrue(superstructure.deployIntakeCommand());

                // BREAK
                // joystick.bottomHatLeft().whileTrue(shooter.spinAtVelocityCommand(()->Units.RotationsPerSecond.of(35)));
                // joystick.bottomHatLeft()
                // .whileTrue(shooter.spinAtVelocityCommand(
                // () -> RotationsPerSecond.of(Shooter.shooterTestingVelocityRPS.get()))
                // .alongWith(pivot.moveToArbitraryPositionCommand(() -> Degrees
                // .of(Pivot.pivotTestingAngleDegrees.get()))));
                // joystick.bottomHatLeft().whileTrue(feeder.reverseRollersCommand());
                // joystick.bottomHatRight().whileTrue(feeder.runRollersCommand());
                // joystick.bottomHatRight().whileTrue(hopper.runRollersCommand());

                // joystick.centerBottomHatUp().onTrue(arm.moveToArbitraryPositionCommand(() ->
                // Units.Degrees.of(80)));
                // joystick.centerBottomHatLeft().onTrue(arm.moveToPositionCommand(() ->
                // Arm.Constants.Position.DEPLOY));
                // joystick.centerBottomHatDown().onTrue(superstructure.bobIntakeCommandClosed());

                // joystick.centerBottomHatRight()
                // .whileTrue(arm.setVoltageCommand(() -> Units.Volts.of(joystick.getStickX() *
                // 2)));

                // BREAK
                joystick.bottomHatUp().whileTrue(superstructure.passingCommand());
                joystick.bottomHatDown().whileTrue(superstructure.passingOldCommand());

                joystick.bottomHatRight()

                                .whileTrue(drivetrain.controlledRotateCommand(() -> Units.Degrees.of(180)));

                joystick.bottomHatLeft().toggleOnTrue(intake.runRollersCommand());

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

                joystick.redButton().onTrue(drivetrain.disableControlledRotateCommand());

                joystick.blackThumbButton().toggleOnTrue(
                                drivetrain.controlledRotateCommand(() -> superstructure.getFaceHubAngle()));

                joystick.triggerSoftPress()
                                .whileTrue(drivetrain.controlledRotateCommand(() -> superstructure.alignTrenchAngle()));

                // /** Dual-stage trigger second stage. */
                // kTriggerHardPress(5),
                // /** Flip trigger locked out. */
                // kFlipTriggerOut(6),
                // /** Flip trigger locked in against dual-stage trigger. */
                // kFlipTriggerIn(7),
                // /** Joystick button. */
                // kStick(8),
                // /** Press "in" on the HAT on the bottom left of the joystick. */
                // kBottomHat(9),
                // /**
                // * Press "in" on the HAT on the bottom left of the front face of the joystick.
                // */
                // kCenterBottomHat(10),

        }

        public static void configureControlsXbox(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Music music, Superstructure superstructure) {
                CommandXboxController controller = new CommandXboxController(port);

                
                // controller.a()
                //                 .whileTrue(shooter.spinAtVelocityCommand(
                //                                 () -> RotationsPerSecond.of(Shooter.shooterTestingVelocityRPS.get()))
                //                                 .alongWith(pivot.moveToArbitraryPositionCommand(() -> Degrees
                //                                                 .of(Pivot.pivotTestingAngleDegrees.get()))));
                // controller.a().whileTrue(feeder.reverseRollersCommand());
                // controller.b().whileTrue(feeder.runRollersCommand());
                // controller.b().whileTrue(hopper.runRollersCommand());

                // controller.x().whileTrue(shooter.setOverridenSpeedCommand(() -> 1.0));
                // controller.y().whileTrue(feeder.setOverridenSpeedCommand(() -> 1.0));

                // controller.x().whileTrue(arm.moveToPositionCommand(() ->
                // Arm.Constants.Position.STOW));

                // controller.y().whileTrue(arm.moveToPositionCommand(() ->
                // Arm.Constants.Position.DEPLOY));
                // controller.a().whileTrue(arm.moveToArbitraryPositionCommand(() ->
                // Degrees.of(50)));
                // controller.b().whileTrue(superstructure.bobIntakeCommandClosed());
                // controller.a().whileTrue(arm.setVoltageCommand(() ->
                // Units.Volts.of(controller.getRightY())));

                // c][\ontroller.a().whileTrue(arm.setVoltageCommand(() ->
                // Units.Volts.of(1.5)));
                // controller.y().whileTrue(arm.setVoltageCommand(() -> Units.Volts.of(-1.5)));
                // controller.leftTrigger().whileTrue(hopper.runRollersCommand());
                // controller.leftBumper().whileTrue(arm.setVoltageCommand(() ->
                // Units.Volts.of(12)));
                // controller.rightBumper().whileTrue(arm.setVoltageCommand(() ->
                // Units.Volts.of(-12)));

                // controller.start().onTrue(Commands.runOnce(SignalLogger::start));
                // controller.back().onTrue(Commands.runOnce(SignalLogger::stop));
                // controller.povLeft().onTrue(pivot.resetPositionCommand().ignoringDisable(true));
                // controller.povRight().onTrue(arm.resetPositionCommand().ignoringDisable(true));
                // controller.a().whileTrue(drivetrain.sysIdDriveDynamicCommand(Direction.kForward));
                // controller.b().whileTrue(drivetrain.sysIdDriveDynamicCommand(Direction.kReverse));
                // controller.x().whileTrue(drivetrain.sysIdDriveQuasistaticCommand(Direction.kForward));
                // controller.y().whileTrue(drivetrain.sysIdDriveQuasistaticCommand(Direction.kReverse));

        }
}
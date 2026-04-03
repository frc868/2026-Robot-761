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

                joystick.blackThumbButton().whileTrue(superstructure.shootAnywhereAutoCommand());
                joystick.pinkieButton().onTrue(drivetrain.disableControlledRotateCommand());

                joystick.triggerSoftPress()
                                .whileTrue(superstructure.prepShootCommand());

                // run intake after shoot sequence
                joystick.triggerSoftPress().toggleOnFalse(intake.runRollersCommand());

                joystick.triggerHardPress()
                                .whileTrue(superstructure.shootAnywhereCommand());

                joystick.flipTriggerIn().toggleOnTrue(drivetrain.turboDriveCommand(() -> -joystick.getY(),
                                () -> -joystick.getX(), () -> -joystick.getTwist()));

                // BREAK
                joystick.topRightHatDown().onTrue(drivetrain.resetGyroCommand().ignoringDisable(true));

                joystick.topRightHatUp().onTrue(drivetrain.disableControlledRotateCommand());

                // BREAK

                joystick.centerTopHatLeft().toggleOnTrue(superstructure.outTakeCommand());

                joystick.centerTopHatUp()
                                .onTrue(superstructure.retractIntakeCommand());

                joystick.centerTopHatDown()
                                .onTrue(superstructure.deployIntakeCommand());

                // BREAK

                joystick.centerBottomHatDown().toggleOnTrue(superstructure.outTakeCommand());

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

                controller.a().whileTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(50)));

                controller.b().whileTrue(intake.setOverridenSpeedCommand(() -> 1.0));
                controller.x().whileTrue(intake.setVoltageCommand(() -> Units.Volts.of(12.0)));

                // controller.a()
                // .whileTrue(
                // shooter.spinAtVelocityCommand(
                // () -> RotationsPerSecond.of(Shooter.shooterTestingVelocityRPS.get()))
                // .alongWith(pivot.moveToArbitraryPositionCommand(
                // () -> Degrees.of(
                // Pivot.pivotTestingAngleDegrees
                // .get()))));

                // controller.a().or(controller.b())
                // .whileTrue(shooter.spinAtVelocityCommand(
                // () -> RotationsPerSecond.of(Shooter.shooterTestingVelocityRPS.get()))
                // .alongWith(pivot.moveToArbitraryPositionCommand(
                // () ->
                // Pivot.Constants.DISTANCE_TO_ANGLE.get(superstructure.getHubDistance()))));

                controller.start().onTrue(Commands.runOnce(SignalLogger::start));
                controller.back().onTrue(Commands.runOnce(SignalLogger::stop));

        }
}
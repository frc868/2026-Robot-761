package frc.robot;

import static edu.wpi.first.units.Units.RotationsPerSecond;

import java.util.function.Supplier;

import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.subsystems.ShotCalculator.ShotData;
import frc.robot.subsystems.*;

public class Controls {

        public static void configureControls(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Climber climber, AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
                        ShotCalculator shotCalculator, Music music) {

                CommandVirpilJoystick joystick = new CommandVirpilJoystick(port);
                // joystick.topRightHatUp().whileTrue(climber.setOverridenSpeedCommand(() -> 1.0));
                // joystick.topRightHatDown().whileTrue(climber.setOverridenSpeedCommand(() -> -1.0));

                drivetrain.setDefaultCommand(
                                drivetrain.teleopDriveCommand(
                                                () -> joystick.getY(),
                                                () -> joystick.getX(),
                                                () -> joystick.getTwist()));

                // Bottom thingy
                joystick.centerTopHatUp().toggleOnTrue(
                                Commands.sequence(
                                                hopper.setOverridenSpeedCommand(() -> 0.8).withTimeout(1),
                                                hopper.setOverridenSpeedCommand(() -> 0.6).withTimeout(1))
                                                .repeatedly());

                joystick.centerTopHatLeft().toggleOnTrue(intake.setVoltageCommand(() -> Units.Volts.of(12)));

                joystick.centerTopHatRight()
                                .toggleOnTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(35)));

                joystick.redButton().onTrue(drivetrain.resetGyroCommand());
                
                joystick.centerTopHatDown().toggleOnTrue(feeder.setVoltageCommand(() -> Units.Volts.of(9)));

                
        }

        public static void configureControlsXbox(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Climber climber, AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
                        Music music) {
                CommandXboxController controller = new CommandXboxController(port);

                controller.leftBumper().whileTrue(arm.setOverridenSpeedCommand(() -> -1.3 / 12.0));
                controller.rightBumper().whileTrue(arm.setOverridenSpeedCommand(() -> -1.3 / 12.0));

                controller.x().onTrue(drivetrain.resetGyroCommand());
                controller.y().onTrue(RobotCommands.resetAllSubsystemsCommand(climber, autoClimber, arm, pivot));

                // shooter.setDefaultCommand(shooter
                //                 .spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(controller.getLeftY() * 50)));

                // controller.a().toggleOnTrue(climber.coastMotorsCommand());
                // controller.b().onTrue(drivetrain.wheelLockCommand());
                // controller.a().whileTrue(climber.setVoltageCommand(() -> Units.Volts.of(6)));
                // controller.b().whileTrue(climber.setVoltageCommand(() ->
                // Units.Volts.of(-6)));

                // controller.leftTrigger().whileTrue(autoClimber.setVoltageCommand(() ->
                // Units.Volts.of(9.0)));
                // controller.rightTrigger().whileTrue(autoClimber.setVoltageCommand(() ->
                // Units.Volts.of(-9.0)));

                // climber.setDefaultCommand(climber.setOverridenSpeedCommand(() ->
                // controller.getRightY()
                // * 3));

                // joystick.redButton().toggleOnTrue(Commands.parallel(
                // Commands.sequence(
                // intake.setVoltageCommand(() -> Units.Volts.of(9)),
                // shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(35))),
                // hopper.setOverridenSpeedCommand(() -> 0.8).withTimeout(1),
                // hopper.setOverridenSpeedCommand(() -> 0.6).withTimeout(1))
                // .repeatedly());
        }

        public static void configureControlsBackup(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot,
                        Arm arm,
                        Climber climber, AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
                        ShotCalculator shotCalculator, Music music) {

                CommandVirpilJoystick joystick = new CommandVirpilJoystick(port);

                // Supplier<ShotData> shotSupplier = () -> shootOnTheMove(true, drivetrain);
                // ShotData shotData = shotSupplier.get();

                joystick.triggerSoftPress().whileTrue(
                                Commands.parallel(
                                                shooter.spinAtVelocityCommand(
                                                                () -> shotCalculator.getLatestShotData().velocity()),
                                                pivot.moveToArbitraryPositionCommand(
                                                                () -> shotCalculator.getLatestShotData().angle()),
                                                drivetrain.controlledRotateCommand(
                                                                () -> shotCalculator.getLatestShotData().theta())));

                joystick.triggerHardPress().whileTrue(
                                Commands.parallel(
                                                shooter.spinAtVelocityCommand(
                                                                () -> shotCalculator.getLatestShotData().velocity()),
                                                pivot.moveToArbitraryPositionCommand(
                                                                () -> shotCalculator.getLatestShotData().angle()),
                                                drivetrain.controlledRotateCommand(
                                                                () -> shotCalculator.getLatestShotData().theta()),
                                                feeder.spinAtVelocityCommand(() -> Feeder.Constants.NORMAL)));
        }
}
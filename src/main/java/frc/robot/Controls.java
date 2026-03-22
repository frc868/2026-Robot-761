package frc.robot;

import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.techhounds.houndutil.houndlib.oi.CommandVirpilConstellationAlpha;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.*;
import static frc.robot.Constants.*;
import static frc.robot.subsystems.Pivot.*;

public class Controls {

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

                joystick.centerTopHatButton().whileTrue(drivetrain.sotmCommand(
                                () -> -joystick.getY(),
                                () -> -joystick.getX(),
                                () -> shotCalculator.angleTargetPosition()));

                joystick.redButton().toggleOnTrue(
                                drivetrain.driveToPoseCommand(() -> RobotCommands.alignStaticShoot(drivetrain)));

                joystick.blackThumbButton().toggleOnTrue(RobotCommands.shootSequenceCommand(shooter, feeder,
                                hopper, intake, arm));

                joystick.pinkieButton().onTrue(drivetrain.disableControlledRotateCommand());

                // BREAK
                joystick.topRightHatDown().onTrue(drivetrain.resetGyroCommand());

                // BREAK
                joystick.centerTopHatLeft().toggleOnTrue(Commands.parallel(
                                intake.reverseRollersCommand(),
                                feeder.setVoltageCommand(() -> Units.Volts.of(-5)),
                                hopper.setVoltageCommand(() -> Units.Volts.of(-5))));

                joystick.centerTopHatUp()
                                .toggleOnTrue(arm.setVoltageCommand(() -> Units.Volts.of(6)).withTimeout(0.6));
                joystick.centerTopHatDown()
                                .toggleOnTrue(arm.setVoltageCommand(() -> Units.Volts.of(-4)).withTimeout(0.37));

                // BREAK

                // BELOW CAN BE PUT SOMEWHERE ELSE
                joystick.centerBottomHatLeft().toggleOnTrue(shooter.setOverridenSpeedCommand(() -> 0.5));
                joystick.centerBottomHatUp().toggleOnTrue(feeder.setOverridenSpeedCommand(() -> 0.5));
                joystick.centerBottomHatRight().toggleOnTrue(intake.setOverridenSpeedCommand(() -> 0.5));

                joystick.centerBottomHatDown()
                                .toggleOnTrue(RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake, arm));
                // BREAK
                joystick.bottomHatRight()
                                .whileTrue(drivetrain.controlledRotateCommand(
                                                () -> shotCalculator.alignTrenchAngle(drivetrain)));
                joystick.bottomHatLeft().toggleOnTrue(intake.setVoltageCommand(() -> Units.Volts.of(1
                                * 12)));
                joystick.bottomHatUp()
                                .whileTrue(drivetrain.controlledRotateCommand(
                                                () -> Units.Degrees.of(180)));
                joystick.bottomHatDown()
                                .whileTrue(drivetrain.controlledRotateCommand(
                                                () -> Units.Degrees.of(0)));

                joystick.bottomHatButton().toggleOnTrue(
                                Commands.sequence(
                                                arm.setVoltageCommand(() -> Units.Volts.of(4))
                                                                .withTimeout(0.45),

                                                arm.setVoltageCommand(() -> Units.Volts.of(-0.1 * 12))
                                                                .withTimeout(0.7),
                                                                
                                                arm.setVoltageCommand(() -> Units.Volts.of(0))
                                                                .withTimeout(0.3))
                                                .repeatedly());

        }

        public static void configureControlsOperator(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot,
                        Arm arm,
                        Climber climber, AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
                        ShotCalculator shotCalculator, Music music) {
                CommandXboxController controller = new CommandXboxController(port);




                controller.a().onTrue(music.playCommand());
                controller.leftBumper().onTrue(music.incrementSongCommand(-1));
                controller.rightBumper().onTrue(music.incrementSongCommand(1));

                controller.leftTrigger().whileTrue(arm.setOverridenSpeedCommand(() -> 0.6));
                controller.rightTrigger().whileTrue(arm.setOverridenSpeedCommand(() -> -0.6));

                controller.b().onTrue(drivetrain.resetGyroCommand());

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

                joystick.redButton().toggleOnTrue(
                                drivetrain.driveToPoseCommand(() -> RobotCommands.alignStaticShoot(drivetrain)));

                joystick.blackThumbButton()
                                .onTrue(drivetrain.controlledRotateCommand(
                                                () -> shotCalculator.alignTrenchAngle(drivetrain)));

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

                // controller.b().whileTrue(hopper.setOverridenSpeedCommand(() ->
                // controller.getLeftY()));

                // controller.leftBumper().whileTrue(arm.setOverridenSpeedCommand(() -> 0.6));
                // controller.rightBumper().whileTrue(arm.setOverridenSpeedCommand(() -> -0.6));

                // MUSIC
                controller.a().onTrue(music.playCommand());
                controller.leftBumper().onTrue(music.incrementSongCommand(-1));
                controller.rightBumper().onTrue(music.incrementSongCommand(1));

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
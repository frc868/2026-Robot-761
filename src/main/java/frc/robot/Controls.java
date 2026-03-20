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

                // joystick.redButton().whileTrue(drivetrain.sotmCommand(
                // () -> -joystick.getY(),
                // () -> -joystick.getX(),
                // () -> Units.Degrees.of(joystick.getStickX() * 180)));

                // joystick.redButton().whileTrue(drivetrain.sotmCommand(
                // () -> -joystick.getY(),
                // () -> -joystick.getX(),
                // () -> Units.Radians.of(Math.atan2(joystick.getStickX(),
                // joystick.getStickY()))));

                // joystick.redButton().toggleOnTrue(RobotCommands.prepShootBasicCommand(shooter,
                // hopper, intake));
                joystick.redButton().toggleOnTrue(
                                drivetrain.driveToPoseCommand(() -> Constants.SHOOT_POSITION_RIGHT.SHOOT_POS));

                // joystick.blackThumbButton().onTrue(
                // drivetrain.driveToPoseCommand(
                // () -> frc.robot.Constants.SHOOT_POSITION_RIGHT));

                joystick.pinkieButton().onTrue(drivetrain.disableControlledRotateCommand());

                // BREAK
                joystick.topRightHatDown().onTrue(drivetrain.resetGyroCommand());

                // BREAK

                joystick.centerTopHatRight()
                                .toggleOnTrue(intake.reverseRollersCommand());
                joystick.centerTopHatLeft().toggleOnTrue(feeder.setVoltageCommand(() -> Units.Volts.of(-5)));
                joystick.centerTopHatLeft().toggleOnTrue(hopper.setVoltageCommand(() -> Units.Volts.of(-5)));

                joystick.centerTopHatUp().whileTrue(arm.setVoltageCommand(() -> Units.Volts.of(-6)));
                joystick.centerTopHatDown().whileTrue(arm.setVoltageCommand(() -> Units.Volts.of(4)));

                // BREAK
                joystick.centerBottomHatUp().toggleOnTrue(RobotCommands.alignShootCommand(drivetrain));

                joystick.centerBottomHatDown()
                                .toggleOnTrue(RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake, arm));
                // BREAK

                // joystick.bottomHatRight().whileTrue(RobotCommands.alignTrenchCommand(drivetrain));
                joystick.bottomHatRight()
                                .whileTrue(drivetrain.controlledRotateCommand(
                                                () -> shotCalculator.alignTrenchAngle(drivetrain)));

                joystick.bottomHatLeft().toggleOnTrue(intake.setVoltageCommand(() -> Units.Volts.of(1
                                * 12)));

                // joystick.centerBottomHatDown().toggleOnTrue(
                // Commands.sequence(
                // hopper.setOverridenSpeedCommand(() -> 0.5).withTimeout(1),
                // hopper.setOverridenSpeedCommand(() -> 0.5).withTimeout(1))
                // .repeatedly());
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
                // controller.x().whileTrue(drivetrain.controlledRotateCommand(() ->
                // Degrees.of(270)));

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
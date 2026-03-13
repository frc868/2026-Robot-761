package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Radians;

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
                                                () -> joystick.getTwist()));

                // joystick.triggerSoftPress().whileTrue(
                // drivetrain.sotmCommand(
                // () -> -joystick.getY(),

                // () -> -joystick.getX(),
                // () -> Units.Radians.of(-1)));

                // Bottom thingy
                joystick.centerTopHatUp().toggleOnTrue(
                                Commands.sequence(
                                                hopper.setOverridenSpeedCommand(() -> 0.8).withTimeout(1),
                                                hopper.setOverridenSpeedCommand(() -> 0.6).withTimeout(1))
                                                .repeatedly());

                joystick.centerTopHatLeft().toggleOnTrue(intake.setVoltageCommand(() -> Units.Volts.of(.9 * 12)));

                joystick.centerTopHatRight()
                                .toggleOnTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(35)));

                joystick.pinkieButton().onTrue(drivetrain.resetGyroCommand());

                joystick.centerTopHatDown().toggleOnTrue(feeder.setVoltageCommand(() -> Units.Volts.of(9)));

                joystick.redButton().toggleOnTrue(feeder.setOverridenSpeedCommand(() -> .75)
                                .alongWith(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(35)))
                                .alongWith(intake.setVoltageCommand(() -> Units.Volts.of(6))));

                joystick.bottomHatUp().whileTrue(arm.setOverridenSpeedCommand(() -> 0.3));
                joystick.bottomHatDown().whileTrue(arm.setOverridenSpeedCommand(() -> -0.3));

                joystick.blackThumbButton().whileTrue(intake.setVoltageCommand(() -> Units.Volts.of(-9)));

        }

        public static void configureControlsXbox(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Climber climber, AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
                        Music music) {
                CommandXboxController controller = new CommandXboxController(port);

                intake.setDefaultCommand(intake.setOverridenSpeedCommand(() -> controller.getLeftY()));
                controller.leftBumper().whileTrue(arm.setOverridenSpeedCommand(() -> 0.5));
                controller.rightBumper().whileTrue(arm.setOverridenSpeedCommand(() -> -0.5));

                // controller.b().whileTrue(drivetrain.controlledRotateCommand(()->Degrees.of(135)));
                // controller.x().whileTrue(drivetrain.controlledRotateCommand(()->Degrees.of(270)));
                // controller.y().onTrue(drivetrain.disableControlledRotateCommand());

                // controller.a().whileTrue(shooter.setOverridenSpeedCommand(() ->
                // controller.getLeftY()));
                controller.x().onTrue(pivot.resetPositionCommand());
                // controller.b().whileTrue(pivot.setOverridenSpeedCommand(() ->
                // controller.getRightY()/6));
                controller.b().whileTrue(pivot.moveToArbitraryPositionCommand(() -> Units.Degrees.of(0)));

                controller.y().whileTrue(pivot.moveToArbitraryPositionCommand(() -> Units.Degrees.of(15)));
                controller.a().whileTrue(pivot.moveToArbitraryPositionCommand(() -> {
                        Angle launchTarget=Units.Degrees.of(15);
                        Angle pivotTarget = pivot.convertMotorToLaunch(launchTarget);
                        return pivotTarget;
                }));
                        
                        
                controller.rightTrigger().whileTrue(pivot.setOverridenSpeedCommand(() -> 0.05));
                // controller.a().whileTrue(autoClmber.sysIdDynamicCommand(Direction.kForward));
                // controller.b().whileTrue(autoClimber.sysIdDynamicCommand(Direction.kReverse));
                // controller.x().whileTrue(autoClimber.sysIdQuasistaticCommand(Direction.kForward));
                // controller.y().whileTrue(autoClimber.sysIdQuasistaticCommand(Direction.kReverse));

                // controller.a().toggleOnTrue(feeder.setVoltageCommand(() ->
                // Units.Volts.of(0.1)));
                // controller.b().toggleOnTrue(feeder.setVoltageCommand(() ->
                // Units.Volts.of(0.15)));
                // controller.x().toggleOnTrue(feeder.setVoltageCommand(() ->
                // Units.Volts.of(0.2)));
                // controller.y().toggleOnTrue(feeder.setVoltageCommand(() ->
                // Units.Volts.of(0.25)));

                // feeder.setDefaultCommand(feeder.setOverridenSpeedCommand(() ->
                // controller.getRightY()));

                // controller.rightTrigger().onTrue(drivetrain.controlledRotateCommand(() ->
                // Radians.of(1)));

                // controller.a().whileTrue(autoClimber.setVoltageCommand(() ->
                // Units.Volts.of(-6)));
                // controller.b().whileTrue(autoClimber.setVoltageCommand(() ->
                // Units.Volts.of(6)));

                // controller.x().whileTrue(autoClimber.setOverridenSpeedCommand(() -> -0.5));
                // controller.y().whileTrue(autoClimber.setOverridenSpeedCommand(() -> 0.5));

                // DRIVETRAIN DRIVE
                // controller.povUp().whileTrue(drivetrain.sysIdDriveDynamicCommand(Direction.kForward));
                // controller.povDown().whileTrue(drivetrain.sysIdDriveDynamicCommand(Direction.kReverse));
                // controller.povRight().whileTrue(drivetrain.sysIdDriveQuasistaticCommand(Direction.kForward));
                // controller.povLeft().whileTrue(drivetrain.sysIdDriveQuasistaticCommand(Direction.kReverse));

                controller.start().onTrue(Commands.runOnce(SignalLogger::start));
                controller.back().onTrue(Commands.runOnce(SignalLogger::stop));

                // DRIVETRAIN STEER
                // controller.a().whileTrue(drivetrain.sysIdSteerDynamicCommand(Direction.kForward));
                // controller.b().whileTrue(drivetrain.sysIdSteerDynamicCommand(Direction.kReverse));
                // controller.x().whileTrue(drivetrain.sysIdSteerQuasistaticCommand(Direction.kForward));
                // controller.y().whileTrue(drivetrain.sysIdSteerQuasistaticCommand(Direction.kReverse));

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

                // joystick.triggerSoftPress().whileTrue(
                // drivetrain.sotmCommand(
                // () -> -joystick.getY(),
                // () -> -joystick.getX(),
                // () -> Units.Radians.of(Math.atan2(-joystick.getStickY(),
                // -joystick.getStickX()))));

                // // Bottom thingy'
                // joystick.redButton().whileTrue(drivetrain.controlledRotateCommand(() ->
                // Units.Degrees.of(45)));
                joystick.blackThumbButton().whileTrue(drivetrain.disableControlledRotateCommand());
                // joystick.pinkieButton().toggleOnTrue(
                // drivetrain.controlledRotateCommand(() -> {
                // double x = MathUtil.applyDeadband(joystick.getStickX(),
                // Constants.Controls.DEADBAND);
                // double y = MathUtil.applyDeadband(joystick.getStickY(),
                // Constants.Controls.DEADBAND);

                // double angle = Math.atan2(x, y);

                // double snapStep = Math.PI / 2; // 90°
                // double nearest = Math.round(angle / snapStep) * snapStep;

                // double tolerance = Math.toRadians(5);

                // if (Math.abs(angle - nearest) < tolerance) {
                // angle = nearest;
                // }

                // return Units.Radians.of(angle);
                // }));
                // joystick.redButton().onTrue(drivetrain.disableControlledRotateCommand());
                // joystick.blackThumbButton().onTrue(drivetrain.resetGyroCommand());
                // joystick.pinkieButton().onTrue(
                // drivetrain.driveToPoseCommand(() ->
                // Constants.CLIMB_LEFT_POSITION.CLIMB_POS));
                // joystick.redButton().whileTrue(drivetrain.controlledRotateCommand(()->Units.Radians.of(1)));

                joystick.redButton().whileTrue(shooter.setOverridenSpeedCommand(() -> (1.0)));

                joystick.blackThumbButton().whileTrue(shooter.setOverridenSpeedCommand(() -> (0.8)));
                joystick.pinkieButton().whileTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(50)));
                // joystick.centerBottomHatDown().whileTrue(drivetrain.controlledRotateCommand(()->Units.Degrees.of(0)));

        }
}
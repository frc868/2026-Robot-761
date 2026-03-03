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

                drivetrain.setDefaultCommand(
                                drivetrain.teleopDriveCommand(
                                                () -> -joystick.getY(),
                                                () -> -joystick.getX(),
                                                () -> -joystick.getTwist()));

                // Bottom thingy
                joystick.centerTopHatUp().toggleOnTrue(
                                Commands.sequence(
                                                hopper.setOverridenSpeedCommand(() -> 0.8).withTimeout(0.5),
                                                hopper.setOverridenSpeedCommand(() -> 0.3).withTimeout(0.125))
                                                .repeatedly());

                joystick.centerTopHatLeft().toggleOnTrue(intake.setVoltageCommand(() -> Units.Volts.of(6)));

                joystick.centerTopHatDown().whileTrue(feeder.setVoltageCommand(() -> Units.Volts.of(6)));

                joystick.centerTopHatRight()
                                .whileTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(15)));

                // Top
                joystick.bottomHatUp().whileTrue(feeder.setOverridenSpeedCommand(() -> 1.0));

                joystick.bottomHatLeft().whileTrue(autoClimber.setOverridenSpeedCommand(() -> 1.0));

                joystick.bottomHatRight().whileTrue(autoClimber.setOverridenSpeedCommand(() -> -1.0));

        }

        public static void configureControlsXbox(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Climber climber, AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
                        Music music) {
                CommandXboxController controller = new CommandXboxController(port);

                // controller.a().whileTrue(climber.setOverridenSpeedCommand(() -> -0.7));
                // controller.b().whileTrue(climber.setOverridenSpeedCommand(() -> 0.7));

                controller.leftBumper().whileTrue(arm.setVoltageCommand(() -> Units.Volts.of(1.2)));
                controller.rightBumper().whileTrue(arm.setVoltageCommand(() -> Units.Volts.of(-1.2)));

                shooter.setDefaultCommand(shooter.setOverridenSpeedCommand(() -> controller.getLeftY()));

                controller.a().whileTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(35)));

                controller.b().whileTrue(feeder.setOverridenSpeedCommand(() -> 1.0));
                controller.x().whileTrue(feeder.setOverridenSpeedCommand(() -> -0.8));

                controller.y().toggleOnTrue(
                                Commands.sequence(
                                                hopper.setOverridenSpeedCommand(() -> 0.8).withTimeout(0.5),
                                                hopper.setOverridenSpeedCommand(() -> 0.3).withTimeout(0.125))
                                                .repeatedly());

                // controller.povLeft().whileTrue(autoClimber.setOverridenSpeedCommand(() ->
                // 1.0));
                // controller.povRight().whileTrue(autoClimber.setOverridenSpeedCommand(() ->
                // -1.0));

                // controller.y().whileTrue(autoClimber.setVoltageCommand(()->Units.Volts.of(2)));
                // If this works that would be nice

                // Add both forward and reverse for directions when actually testing
                // controller.povLeft().whileTrue(drivetrain.sysIdDriveDynamicCommand(Direction.kForward));
                // controller.povRight().whileTrue(drivetrain.sysIdDriveQuasistaticCommand(Direction.kForward));

        }

        public static void configureControlsBackup(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot,
                        Arm arm,
                        Climber climber, AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
                        ShotCalculator shotCalculator, Music music) {

                CommandVirpilJoystick joystick = new CommandVirpilJoystick(port);

                // Supplier<ShotData> shotSupplier = () -> shootOnTheMove(true, drivetrain);
                // ShotData shotData = shotSupplier.get();

                drivetrain.teleopDriveCommand(
                                () -> -joystick.getY(),
                                () -> -joystick.getX(),
                                () -> {
                                        new Trigger(() -> (Math.abs(joystick.getTwist()) > 0.05))
                                                        .whileTrue(drivetrain.disableControlledRotateCommand());

                                        // If red button for sotm is on, run shot calculations and return theta
                                        // If joystick is being used use that for theta instead of twist
                                        if (joystick.triggerSoftPress().getAsBoolean()
                                                        || joystick.triggerHardPress().getAsBoolean()) {
                                                ShotData shotData = shotCalculator.getLatestShotData();
                                                double theta = shotData.theta().in(Units.Rotations);
                                                return theta;
                                        }
                                        // Control for theta based on the smaller joystick over twist of main

                                        if ((joystick.getStickX() > 0.05 || joystick.getStickY() > 0.05)) {
                                                // double x = joystick.getStickX();
                                                // double y = joystick.getStickY();
                                                // double theta = Math.atan2(y, x); // result in radians
                                                return -joystick.getTwist();
                                        } else {
                                                return -joystick.getTwist();
                                        }

                                });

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
                                                feeder.runRollersCommand()));

                // Deploy hooks for climb
                joystick.bottomHatRight().onTrue(
                                climber.deployHooksCommand());
                // Align to climb position
                joystick.bottomHatLeft().onTrue(
                                drivetrain.driveToPoseCommand(() -> Constants.CLIMB_LEFT_POSITION.CLIMB_POS));
                // Run climb sequence
                joystick.bottomHatUp().onTrue(
                                Commands.parallel(
                                                drivetrain.wheelLockCommand(),
                                                climber.ClimbToL3Command()));

                joystick.bottomHatButton().onTrue(
                                drivetrain.resetGyroCommand());

                joystick.centerTopHatRight().onTrue(
                                drivetrain.controlledRotateCommand(() -> Units.Degrees.of(90)));

                joystick.centerTopHatUp().onTrue(
                                arm.moveToPositionCommand(() -> Arm.Constants.POSITION.DEPLOY));

                joystick.centerTopHatDown().onTrue(
                                arm.moveToPositionCommand(() -> Arm.Constants.POSITION.STOW));

                joystick.centerBottomHatUp().whileTrue(
                                intake.runRollersCommand());

                joystick.centerBottomHatDown().whileTrue(
                                intake.reverseRollersCommand());

                // This only work if the intake is linked to the hopper, if not then I'll fix
                // it.
                joystick.centerBottomHatUp().whileTrue(
                                hopper.runRollersCommand());

                joystick.centerBottomHatDown().whileTrue(
                                hopper.flipVoltagesCommand());

                joystick.centerTopHatLeft().whileTrue(
                                autoClimber.declimbCommad());

                // joystick.centerBottomHatUpLeft().onTrue(

                // );
                // joystick.centerBottomHatDownLeft().onTrue(

                // );
        }
}
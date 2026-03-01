package frc.robot;

import java.util.function.Supplier;

import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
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
                joystick.centerTopHatUp().toggleOnTrue(hopper.setVoltageCommand(() -> Units.Volts.of(3)));

                joystick.centerTopHatLeft().toggleOnTrue(intake.setVoltageCommand(() -> Units.Volts.of(6)));

                joystick.centerTopHatDown().whileTrue(feeder.setVoltageCommand(() -> Units.Volts.of(6)));

                joystick.centerTopHatRight()
                                .whileTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(15)));

                // Top
                joystick.bottomHatUp().whileTrue(feeder.setVoltageCommand(() -> Units.Volts.of(12)));

        }

        public static void configureControlsBackup(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot,
                        Arm arm,
                        Climber climber, AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
                        ShotCalculator shotCalculator, Music music) {

                CommandVirpilJoystick joystick = new CommandVirpilJoystick(port);

                // Supplier<ShotData> shotSupplier = () -> shootOnTheMove(true, drivetrain,
                // shooter, pivot);
                // ShotData shotData = shotSupplier.get();

                // drivetrain.teleopDriveCommand(
                // () -> -joystick.getY(),
                // () -> -joystick.getX(),
                // () -> {
                // new Trigger(() -> (Math.abs(joystick.getTwist()) > 0.05))
                // .whileTrue(drivetrain.disableControlledRotateCommand());

                // // If red button for sotm is on, run shot calculations and return theta
                // // If joystick is being used use that for theta instead of twist
                // if (joystick.triggerSoftPress().getAsBoolean()
                // || joystick.triggerHardPress().getAsBoolean()) {
                // ShotData shotData = shotCalculator.getLatestShotData();
                // double theta = shotData.theta().in(Units.Rotations);
                // return theta;
                // }
                // // Control for theta based on the smaller joystick over twist of main
                // joystick

                // if ((joystick.getStickX() > 0.05 || joystick.getStickY() > 0.05)) {
                // // double x = joystick.getStickX();
                // // double y = joystick.getStickY();
                // // double theta = Math.atan2(y, x); // result in radians
                // return -joystick.getTwist();
                // } else {
                // return -joystick.getTwist();
                // }

                // });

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

        public static void configureControlsXbox(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Climber climber, AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder) {
                CommandXboxController controller = new CommandXboxController(port);

                // controller.x().whileTrue(pivot.setOverridenSpeedCommand(() -> 0.3));
                // controller.y().whileTrue(pivot.setOverridenSpeedCommand(() -> -0.3));

                // controller.leftTrigger().whileTrue(autoClimber.setOverridenSpeedCommand(() ->
                // 0.99));
                // controller.rightTrigger().whileTrue(autoClimber.setOverridenSpeedCommand(()
                // -> -0.99));

                // autoClimber.setDefaultCommand(autoClimber.setOverridenSpeedCommand(()->controller.getLeftY()));
                controller.a().whileTrue(climber.setOverridenSpeedCommand(() -> -0.7));

                controller.b().whileTrue(climber.setOverridenSpeedCommand(() -> 0.7));

                // controller.b().whileTrue(autoClimber.setVoltageCommand(() ->
                // Units.Volts.of(0.35)));
                // controller.x().whileTrue(autoClimber.setVoltageCommand(() ->
                // Units.Volts.of(1)));
                // controller.y().whileTrue(autoClimber.setVoltageCommand(() ->
                // Units.Volts.of(0.3)));

                // controller.leftBumper().whileTrue(climber.setOverridenSpeedCommand(() ->
                // 0.7));
                // controller.rightBumper().whileTrue(climber.setOverridenSpeedCommand(() ->
                // -0.7));

                // controller.povLeft().whileTrue(shooter.spinAtVelocityCommand(() ->
                // Units.RotationsPerSecond.of(50)));
                // controller.povLeft().whileTrue(shooter.spinAtVelocityCommand(() ->
                // Units.RotationsPerSecond.of(50)));

                // shooter.setDefaultCommand(shooter
                // .spinAtVelocityCommand(() ->
                // Units.RotationsPerSecond.of(controller.getLeftY())));

                // controller.povUp().whileTrue(intake.runRollersCommand());
                // controller.povDown().whileTrue(intake.reverseRollersCommand());

                // controller.a().whileTrue(intake.setVoltageCommand(() -> Units.Volts.of(6)));
                // controller.b().whileTrue(hopper.setVoltageCommand(() -> Units.Volts.of(6)));
                // controller.x().whileTrue(feeder.setVoltageCommand(() -> Units.Volts.of(12)));
                // controller.y().whileTrue(shooter.setOverridenSpeedCommand(() -> (0.7)));

                // // controller.a().whileTrue(pivot.setOverridenSpeedCommand(() -> 0.3));
                // // controller.b().whileTrue(pivot.setOverridenSpeedCommand(() -> -0.3));

                // controller.leftBumper().whileTrue(arm.setOverridenSpeedCommand(() -> 0.3));
                // controller.rightBumper().whileTrue(arm.setOverridenSpeedCommand(() -> -0.3));

                // drivetrain.setDefaultCommand(drivetrain.basicTeleopCommand(() ->
                // controller.getLeftY(),
                // () -> controller.getRightY()));

        }
}
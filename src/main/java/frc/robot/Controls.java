package frc.robot;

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
                        ShotCalculator shotCalculator) {

                CommandVirpilJoystick joystick = new CommandVirpilJoystick(port);

                // Supplier<ShotData> shotSupplier = () -> shootOnTheMove(true, drivetrain,
                // shooter, pivot);
                // ShotData shotData = shotSupplier.get();

                drivetrain.setDefaultCommand(
                                drivetrain.teleopDriveCommand(
                                                () -> -joystick.getY(),
                                                () -> -joystick.getX(),
                                                () -> -joystick.getTwist()));

                new Trigger(() -> (Math.abs(joystick.getTwist()) > 0.05))
                                .whileTrue(drivetrain.disableControlledRotateCommand());

                joystick.redButton().whileTrue(
                                Commands.run(() -> {
                                        ShotData shotData = shotCalculator.getLatestShotData();
                                        shooter.spinAtVelocityCommand(() -> shotData.velocity());
                                        pivot.moveToArbitraryPositionCommand(() -> shotData.angle());
                                        drivetrain.controlledRotateCommand(() -> shotData.theta());
                                }, shooter, pivot));

                // Deploy hooks for climb
                joystick.bottomHatRight().onTrue(
                                Commands.runOnce(() -> {
                                        climber.deployHooksCommand();
                                }));
                // Align to climb position
                joystick.bottomHatLeft().onTrue(
                                Commands.runOnce(() -> {
                                        drivetrain.driveToPoseCommand(() -> Constants.CLIMB_LEFT_POSITION.CLIMB_POS);
                                }));
                // Run climb sequence
                joystick.bottomHatUp().onTrue(
                                Commands.runOnce(() -> {
                                        drivetrain.wheelLockCommand();
                                        climber.ClimbToL3Command();
                                }));
                // Reset gyro
                // Will fix after find I find purpose of this gyro.
                joystick.bottomHatButton().onTrue(
                                Commands.runOnce(() -> {
                                        drivetrain.resetGyroCommand();
                                }));

                // Rando buttons
                joystick.centerTopHatRight().onTrue(
                                Commands.runOnce(() -> {
                                        drivetrain.controlledRotateCommand(() -> Units.Degrees.of(90));
                                }));

                joystick.centerTopHatUp().onTrue(
                                Commands.runOnce(() -> {
                                        arm.moveToPositionCommand(() -> Arm.Constants.POSITION.DEPLOY);
                                }));

                joystick.centerTopHatDown().onTrue(
                                Commands.run(() -> {
                                        arm.moveToPositionCommand(() -> Arm.Constants.POSITION.STOW);
                                }));

                joystick.centerBottomHatUp().onTrue(
                                Commands.run(() -> {
                                        intake.runRollersCommand();
                                }));

                joystick.centerBottomHatDown().onTrue(
                                Commands.run(() -> {
                                        intake.reverseRollersCommand();
                                }));

                // This only work if the intake is linked to the hopper, if not then I'll fix
                // it.
                joystick.centerBottomHatUp().whileTrue(
                                Commands.run(() -> {
                                        hopper.runRollersCommand();
                                }));
                joystick.centerBottomHatDown().whileTrue(
                                Commands.run(() -> {
                                        hopper.reverseRollersCommand();
                                }));
                joystick.centerTopHatLeft().onTrue(
                                Commands.runOnce(() -> {
                                        autoClimber.declimbCommad();
                                }));
                // Will change after its purpose is finalized:
                joystick.centerBottomHatUpLeft().onTrue(
                                Commands.run(() -> {

                                }));
                joystick.centerBottomHatDownLeft().onTrue(
                                Commands.run(() -> {

                                }));

        }

        public static void configureControlsXbox(int port, Shooter shooter, Pivot pivot, Intake intake, Arm arm) {
                CommandXboxController controller = new CommandXboxController(port);

                controller.a().whileTrue(intake.setVoltageCommand(() -> Units.Volts.of(3)));
                controller.b().whileTrue(intake.setVoltageCommand(() -> Units.Volts.of(5)));
                controller.x().whileTrue(intake.setVoltageCommand(() -> Units.Volts.of(7)));
                controller.y().whileTrue(intake.setVoltageCommand(() -> Units.Volts.of(9)));

                arm.setDefaultCommand(arm.setOverridenSpeedCommand(() -> controller.getLeftY() * 7));

        }
}
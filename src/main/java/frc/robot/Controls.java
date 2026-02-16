package frc.robot;

import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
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

        drivetrain.teleopDriveCommand(
                () -> -joystick.getY(),
                () -> -joystick.getX(),
                () -> {
                    // If red button for sotm is on, run shot calculations and return theta
                    // If joystick is being used use that for theta instead of twist
                    if (joystick.redButton().getAsBoolean()) {
                        ShotData shotData = shotCalculator.getLatestShotData();
                        double theta = shotData.theta().in(Units.Rotations);
                        return theta;
                    }
                    if ((joystick.getStickX() > 0.05 || joystick.getStickY() > 0.05)) {
                        double x = joystick.getStickX();
                        double y = joystick.getStickX();
                        double theta = Math.atan2(y, x); // result in radians
                        return theta;
                    } else {
                        return -joystick.getTwist();
                    }
                });

        joystick.redButton().whileTrue(
                Commands.run(() -> {
                    ShotData shotData = shotCalculator.getLatestShotData();
                    shooter.spinAtVelocityCommand(() -> shotData.velocity());
                    pivot.moveToArbitraryPositionCommand(() -> shotData.angle());
                }, shooter, pivot));

        // Deploy hooks for climb
        joystick.bottomHatUp().onTrue(
                Commands.runOnce(() -> {
                    climber.prepareClimbCommand();
                }));
        // Align to climb position
        joystick.bottomHatRight().onTrue(
                Commands.run(() -> {
                    drivetrain.driveToPoseCommand(() -> Constants.CLIMB_POSITION.CLIMB_POS);
                }));
        // Run climb sequence
        joystick.bottomHatDown().onTrue(
                Commands.run(() -> {
                    drivetrain.wheelLockCommand();
                    climber.ClimbToL3Command();
                }));

        joystick.bottomHatLeft().onTrue(
                Commands.run(() -> {

                }));

        // Rando buttons
        joystick.centerTopHatUp().onTrue(
                Commands.runOnce(() -> {
                    drivetrain.controlledRotateCommand(() -> Units.Degrees.of(90)); // TODO
                }));

        joystick.centerTopHatRight().onTrue(
                Commands.runOnce(() -> {
                    arm.moveToPositionCommand(() -> Arm.Constants.POSITION.DEPLOY);
                }));

        joystick.centerTopHatDown().onTrue(
                Commands.run(() -> {
                    arm.moveToPositionCommand(() -> Arm.Constants.POSITION.STOW);
                }));

        joystick.centerTopHatLeft().onTrue(
                Commands.run(() -> {
                    intake.runRollersCommand();
                }));

        joystick.centerTopHatUpRight().whileTrue(
                Commands.run(() -> {
                    hopper.runRollersCommand();
                }));
        joystick.centerBottomHatDownRight().whileTrue(
                Commands.run(() -> {
                    hopper.reverseRollersCommand();
                }));
        joystick.centerBottomHatDownLeft().onTrue(
                Commands.runOnce(() -> {
                    autoClimber.declimbCommad();
                }));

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
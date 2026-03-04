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
                                                () -> joystick.getY(),
                                                () -> joystick.getX(),
                                                () -> joystick.getTwist()));

                // Bottom thingy
                joystick.centerTopHatUp().toggleOnTrue(
                                Commands.sequence(
                                                hopper.setOverridenSpeedCommand(() -> 0.8).withTimeout(1),
                                                hopper.setOverridenSpeedCommand(() -> 0.6).withTimeout(1))
                                                .repeatedly());

                joystick.centerTopHatLeft().toggleOnTrue(intake.setVoltageCommand(() -> Units.Volts.of(9)));
                joystick.centerTopHatDown().toggleOnTrue(feeder.setOverridenSpeedCommand(() -> 0.75));
                joystick.centerTopHatRight()
                                .toggleOnTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(35)));

                // joystick.redButton().toggleOnTrue(Commands.parallel(
                //                                         Commands.sequence(
      
                //                                 intake.setVoltageCommand(()->Units.Volts.of(9)),
                //                                 shooter.spinAtVelocityCommand(()->Units.RotationsPerSecond.of(35))),
                //                                 hopper.setOverridenSpeedCommand(() -> 0.8).withTimeout(1),
                //                                 hopper.setOverridenSpeedCommand(() -> 0.6).withTimeout(1)
                //                                 .repeatedly())
                //                                 );
                // Top

                joystick.topRightHatUp().whileTrue(climber.setOverridenSpeedCommand(() -> 1.0));
                joystick.topRightHatDown().whileTrue(climber.setOverridenSpeedCommand(() -> -1.0));

       
        }

        public static void configureControlsXbox(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Climber climber, AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
                        Music music) {
                CommandXboxController controller = new CommandXboxController(port);

                controller.leftBumper().whileTrue(arm.setOverridenSpeedCommand(() -> -1.3 / 12.0));
                controller.leftBumper().whileTrue(arm.setOverridenSpeedCommand(() -> -1.3 / 12.0));



                controller.a().toggleOnTrue(climber.coastMotorsCommand());
                controller.b().onTrue(drivetrain.wheelLockCommand());
                controller.x().onTrue(drivetrain.resetGyroCommand());
                controller.y().onTrue(RobotCommands.resetAllSubsystemsCommand(climber, autoClimber, arm, pivot));

                // climber.setDefaultCommand(climber.setVoltageCommand(()->controller.getRightY()
                // * 3));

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
                                                feeder.spinAtVelocityCommand(()->Feeder.Constants.NORMAL)));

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
                                arm.moveToPositionCommand(() -> Arm.Constants.Position.DEPLOY));

                joystick.centerTopHatDown().onTrue(
                                arm.moveToPositionCommand(() -> Arm.Constants.Position.STOW));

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
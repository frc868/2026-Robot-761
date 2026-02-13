package frc.robot;

import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.ShotCalculator;
import frc.robot.subsystems.ShotCalculator.ShotData;
import frc.robot.subsystems.Drivetrain;

import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Pivot;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.Intake;

public class Controls {

    public static void configureControls(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot,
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
                    if (joystick.redButton().getAsBoolean()) {
                        ShotData shotData = shotCalculator.getLatestShotData();
                        double theta = shotData.theta().in(Units.Rotations);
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

    }

    public static void configureControlsShooterTesting(int port, Shooter shooter, Pivot pivot, Intake intake, Arm arm) {
        CommandXboxController controller = new CommandXboxController(port);

        controller.a().whileTrue(intake.setVoltageCommand(() -> Units.Volts.of(3)));
        controller.b().whileTrue(intake.setVoltageCommand(() -> Units.Volts.of(5)));
        controller.x().whileTrue(intake.setVoltageCommand(() -> Units.Volts.of(7)));
        controller.y().whileTrue(intake.setVoltageCommand(() -> Units.Volts.of(9)));


        arm.setDefaultCommand(arm.setOverridenSpeedCommand(() -> controller.getLeftY() * 7));

    }

    public static void configureControlsDriveTesting(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot) {
        CommandXboxController controller = new CommandXboxController(port);

        drivetrain.setDefaultCommand(drivetrain.teleopDriveCommand(
                () -> controller.getLeftX(),
                () -> controller.getLeftY(),
                () -> controller.getRightY()));

        // controller.x().toggleOnTrue(drivetrain.coastMotorsCommand());

        // TELEOP ON XBOX

        // drivetrain.basicTeleopCommand(
        // () -> -controller.getLeftY(),
        // () -> -controller.getLeftX(),
        // () -> -controller.getRightY()));

        // SYSID

        // controller.x().whileTrue(drivetrain.sysIdDriveQuasistaticCommand(Direction.kForward));
        // controller.y().whileTrue(drivetrain.sysIdDriveDynamicCommand(Direction.kReverse));
        // controller.b().whileTrue(drivetrain.sysIdSteerQuasistaticCommand(Direction.kReverse));
        // controller.a().whileTrue(drivetrain.sysIdSteerDynamicCommand(Direction.kForward));
    }
}

package frc.robot;

import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.subsystems.*;
import frc.robot.subsystems.ShotCalculator.ShotData;
import frc.robot.subsystems.ShotCalculator;

public class Controls {

    public static void configureControls(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, ShotCalculator shotCalculator) {
        CommandVirpilJoystick joystick = new CommandVirpilJoystick(port);

        ShotData shotCalculations = shootOnTheMove(true, drivetrain, shooter, pivot);

        drivetrain.teleopDriveCommand(
                () -> -joystick.getY(),
                () -> -joystick.getX(),
                    () -> {
        if (joystick.getRedButtonPressed()) {


            return shotCalculations.theta().in(Units.Radians);
        } else {
            return -joystick.getTwist();
        }
    }
);
    }

    public static void configureControlsShooterTesting(int port, Shooter shooter, Pivot pivot) {
        CommandXboxController controller = new CommandXboxController(port);

        
        shooter.setDefaultCommand(shooter.setOverridenSpeedCommand(() -> controller.getLeftY()));

        controller.a().whileTrue(pivot.setOverridenSpeedCommand(() -> controller.getRightY()));
        
        controller.x().whileTrue(shooter.sysIdDynamic(Direction.kForward));
        controller.y().whileTrue(shooter.sysIdQuasistatic(Direction.kReverse));
        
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

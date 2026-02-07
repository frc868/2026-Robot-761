package frc.robot;

import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.Drivetrain;

public class Controls {

    public static void configureControls(int port, Drivetrain drivetrain) {
        CommandVirpilJoystick joystick = new CommandVirpilJoystick(port);
        drivetrain.teleopDriveCommand(
                () -> -joystick.getY(),
                () -> -joystick.getX(),
                () -> -joystick.getTwist());
    }

    public static void configureControlsTesting(int port, Drivetrain drivetrain) {
        CommandXboxController controller = new CommandXboxController(port);
        controller.a().onTrue(drivetrain.wheelLockCommand());

        drivetrain.setDefaultCommand(drivetrain.teleopDriveCommand(
        () -> controller.getLeftX(),
        () -> controller.getLeftY(),
        () -> controller.getRightY()));
        // controller.x().toggleOnTrue(drivetrain.coastMotorsCommand());

        // drivetrain.setDefaultCommand(drivetrain.driveMotorsCommand(() ->
        // -controller.getLeftY() * 1.5));

        // drivetrain.setDefaultCommand(
        // drivetrain.teleopDriveXboxCommand(
        // () -> -controller.getLeftY(),
        // () -> -controller.getLeftX(),
        // () -> -controller.getRightY()));

        // drivetrain.setDefaultCommand(drivetrain.driveMotorsCommand(() ->
        // controller.getLeftY()));

        // drivetrain.setDefaultCommand(drivetrain.basicTeleopCommand(() ->
        // controller.getLeftY(),() -> -controller.getLeftX()*90));

        // drivetrain.setDefaultCommand(drivetrain.steerMotorsCommand((() ->
        // -controller.getLeftY() * 180)));

        // controller.x().whileTrue(drivetrain.sysIdDriveQuasistaticCommand(Direction.kForward));
        // controller.y().whileTrue(drivetrain.sysIdDriveDynamicCommand(Direction.kReverse));
        // controller.b().whileTrue(drivetrain.sysIdSteerQuasistaticCommand(Direction.kReverse));
        // controller.a().whileTrue(drivetrain.sysIdSteerDynamicCommand(Direction.kForward));
    }
}

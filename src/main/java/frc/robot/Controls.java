package frc.robot;


import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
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
        // controller.a().onTrue(drivetrain.wheelLockCommand());
        // controller.x().toggleOnTrue(drivetrain.coastMotorsCommand());

        // drivetrain.setDefaultCommand(drivetrain.driveMotorsCommand(() -> -controller.getLeftY() * 1.5));
        // controller.x().whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        // controller.y().whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));
        // controller.a().whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        // controller.b().whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));

    }
}

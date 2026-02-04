package frc.robot;

import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;

import frc.robot.subsystems.Drivetrain;

public class Controls {
    
    public static void configureControls(int port, Drivetrain drivetrain) {
        CommandVirpilJoystick joystick = new CommandVirpilJoystick(port);

        drivetrain.setDefaultCommand(
        drivetrain.teleopDriveCommand(
                () -> -joystick.getY(),
                () -> -joystick.getX(),
                () -> -joystick.getTwist()));
    }
}

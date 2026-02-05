package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;

import frc.robot.subsystems.Drivetrain;

public class Controls {

    public static void configureControls(int port, Drivetrain drivetrain) {
        CommandVirpilJoystick joystick = new CommandVirpilJoystick(port);
        drivetrain.teleopDriveCommand(
                () -> MetersPerSecond.of(-joystick.getX()),
                () -> MetersPerSecond.of(-joystick.getY()),
                () -> RadiansPerSecond.of(-joystick.getTwist()));
    }
}

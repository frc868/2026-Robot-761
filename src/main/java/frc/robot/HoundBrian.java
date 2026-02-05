package frc.robot;

import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import frc.robot.subsystems.Drivetrain;


@LoggedObject
public class HoundBrian {

    @Log
    private final DigitalInput drivetrainButton = new DigitalInput(0);
    @Log
    private final DigitalInput testButton = new DigitalInput(1);

    public HoundBrian(Drivetrain drivetrain) {

        new Trigger(drivetrainButton::get).negate()
                .and(DriverStation::isDisabled)
                .onTrue(drivetrain.resetGyroCommand().ignoringDisable(true));

        new Trigger(testButton::get).negate()
                .and(DriverStation::isDisabled)
                .onTrue(Commands.runOnce(() -> System.out.println("Trigger activated")));


    }
}

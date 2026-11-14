package frc.robot;

import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import frc.robot.subsystems.*;

@LoggedObject
public class HoundBrian {

        @Log
        private final DigitalInput drivetrainButton = new DigitalInput(0);
        @Log
        private final DigitalInput pivotButton = new DigitalInput(1);
        @Log
        private final DigitalInput armButton = new DigitalInput(2);
        @Log
        private final DigitalInput ledButton = new DigitalInput(3);

        private final DigitalInput coastSwitch = new DigitalInput(6);

        public HoundBrian(Drivetrain drivetrain, Arm arm, Pivot pivot, LEDs leds) {
                // triggers that reset position of x subsystem with an led flash

                new Trigger(drivetrainButton::get).negate().and(DriverStation::isDisabled).onTrue(
                                drivetrain.resetGyroCommand().ignoringDisable(true));

                new Trigger(pivotButton::get).negate().and(DriverStation::isDisabled).onTrue(
                                pivot.resetPositionCommand().ignoringDisable(true));

                new Trigger(armButton::get).negate().and(DriverStation::isDisabled)
                                .onTrue(arm.resetPositionCommand().alongWith(
                                                Commands.runOnce(() -> leds.setSolid(0, 255, 0), leds).withTimeout(0.75)
                                                                .ignoringDisable(true)));

                new Trigger(ledButton::get)
                                .negate()
                                .and(DriverStation::isDisabled)
                                .whileTrue(leds.rainbowCommand());
        }
}

package frc.robot;

import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import frc.robot.subsystems.*;
import frc.robot.subsystems.LEDs.LEDState;

@LoggedObject
public class HoundBrian {

        @Log
        private final DigitalInput drivetrainButton = new DigitalInput(0);
        @Log
        private final DigitalInput climberButton = new DigitalInput(1);
        @Log
        private final DigitalInput testButton = new DigitalInput(2);

        public HoundBrian(Drivetrain drivetrain, Arm arm, Pivot pivot, Climber climber, LEDs leds) {

                new Trigger(drivetrainButton::get).negate()
                                .and(DriverStation::isDisabled)
                                .onTrue(drivetrain.resetGyroCommand().ignoringDisable(true));

                new Trigger(testButton::get).negate()
                                .and(DriverStation::isDisabled)
                                .onTrue(Commands.runOnce(() -> System.out.println("Trigger activated")));

                new Trigger(testButton::get).negate()
                                .and(DriverStation::isDisabled)
                                .onTrue(drivetrain.wheelLockCommand().ignoringDisable(true)
                                                .alongWith(leds.requestStateCommand(LEDState.HOUNDBRIAN_CLICK)
                                                                .withTimeout(0.5)));

        }
}

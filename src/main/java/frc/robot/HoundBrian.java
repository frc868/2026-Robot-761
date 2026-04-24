package frc.robot;

import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import frc.robot.subsystems.*;
import frc.robot.subsystems.LEDs.LEDState;

@LoggedObject
public class HoundBrian {

        @Log
        private final DigitalInput drivetrainButton = new DigitalInput(0);
        @Log
        private final DigitalInput pivotButton = new DigitalInput(1);
        @Log
        private final DigitalInput armButton = new DigitalInput(2);
        @Log
        private final DigitalInput coastSwitch = new DigitalInput(6);

        public HoundBrian(Drivetrain drivetrain, Arm arm, Pivot pivot, LEDs leds) {
                //triggers that reset position of x subsystem with an led flash

                new Trigger(drivetrainButton::get).negate().and(DriverStation::isDisabled).onTrue(
                                drivetrain.resetGyroCommand().ignoringDisable(true).alongWith(leds.requestStateCommand(LEDState.HOUNDBRIAN_CLICK).withTimeout(0.5)));

                new Trigger(pivotButton::get).negate().and(DriverStation::isDisabled).onTrue(
                                pivot.resetPositionCommand().ignoringDisable(true).alongWith(leds.requestStateCommand(LEDState.HOUNDBRIAN_CLICK).withTimeout(0.5)));

                new Trigger(armButton::get).negate().and(DriverStation::isDisabled).onTrue(
                                arm.resetPositionCommand().ignoringDisable(true).alongWith(leds.requestStateCommand(LEDState.HOUNDBRIAN_CLICK).withTimeout(0.5)));

        }
}

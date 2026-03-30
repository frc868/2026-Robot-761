package frc.robot;

import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Commands;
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
        private final DigitalInput coastSwitch = new DigitalInput(6);

        public HoundBrian(Drivetrain drivetrain, Arm arm, Pivot pivot, LEDs leds) {

                new Trigger(drivetrainButton::get).negate().and(DriverStation::isDisabled).onTrue(
                                drivetrain.resetGyroCommand().ignoringDisable(true));

                new Trigger(pivotButton::get).negate().and(DriverStation::isDisabled).onTrue(
                                pivot.resetPositionCommand().ignoringDisable(true));

                new Trigger(armButton::get).negate().and(DriverStation::isDisabled).onTrue(
                                arm.resetPositionCommand().ignoringDisable(true));

                new Trigger(coastSwitch::get).negate().and(DriverStation::isDisabled).whileTrue(
                                Commands.parallel(
                                                drivetrain.coastMotorsCommand(),
                                                pivot.coastMotorsCommand(),
                                                arm.coastMotorsCommand()).ignoringDisable(true));
        }
}

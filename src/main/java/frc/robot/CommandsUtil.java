package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;

import frc.robot.subsystems.Arm.Constants.Position;

public class CommandsUtil {

    public static Command climbCommand(Drivetrain drivetrain, Shooter shooter, Climber climber, AutoClimber autoClimber,
            Arm arm, Pivot pivot, Intake intake, Hopper hopper, Feeder feeder) {
        return Commands.sequence(
                Commands.parallel(
                // I feel like something has to go here
                ),
                drivetrain.wheelLockCommand(),
                climber.ClimbToL3());
    }

    public static Command prepareClimbCommand(Drivetrain drivetrain, Shooter shooter, Climber climber, AutoClimber autoClimber,
            Arm arm, Pivot pivot, Intake intake, Hopper hopper, Feeder feeder) {
        return Commands.parallel(
                //Stow arm
                climber.ClimbToL3());
    }
}

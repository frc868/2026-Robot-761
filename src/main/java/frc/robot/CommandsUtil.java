package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;

import frc.robot.subsystems.Arm.Constants.POSITION;

public class CommandsUtil {

    /**
     * When robot is at climber spot and aligned
     */
    public static Command climbCommand(Drivetrain drivetrain, Climber climber) {
        return Commands.sequence(
                drivetrain.wheelLockCommand(),
                climber.ClimbToL3Command());
    }

    public static Command prepareClimbCommand(Drivetrain drivetrain, Climber climber, Arm arm) {
        return Commands.sequence(
                Commands.parallel(
                        arm.moveToPositionCommand(() -> POSITION.DEPLOY),
                        drivetrain.driveToPoseCommand(null)));
    }




}

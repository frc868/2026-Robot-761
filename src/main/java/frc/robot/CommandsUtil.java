package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;

import frc.robot.subsystems.Arm.Constants.Position;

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
                        arm.moveToPositionCommand(() -> Position.HARD_STOP),
                        drivetrain.driveToPoseCommand(null)),
                climber.ClimbToL3Command());
    }




}

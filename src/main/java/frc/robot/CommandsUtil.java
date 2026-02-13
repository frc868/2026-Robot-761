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

    public static Command shootonTheMoveCommand(Drivetrain drivetrain, Shooter shooter, Feeder feeder, Hopper hopper) {
        return Commands.parallel(
            hopper.runRollersCommand()
            //use shotCalculator to calculate
            //Velocity shooter
            //Angle pivot
            //Theta drivetrain
            
            //Set subsystems to all those values
            //drivetrain should probably have some command for teleop drive without rotating
        );
    }



}

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;

import frc.robot.subsystems.Pivot.Constants.Position;


public class RobotCommands {

    //example command for future
    public static Command alignTrenchCommand(Drivetrain drivetrain) {
        return Commands.sequence(
                    drivetrain.driveToPoseCommand(null));
 
    }

    public static Command resetAllSubsystemsCommand(Climber climber, AutoClimber autoClimber, Arm arm, Pivot pivot){
        return Commands.sequence(
            climber.resetPositionCommand(),
            autoClimber.resetPositionCommand(),
            arm.resetPositionCommand(),
            pivot.resetPositionCommand());
    }


    }



package frc.robot;

import java.io.IOException;
import java.util.List;

import com.pathplanner.lib.path.PathPlannerPath;
import com.techhounds.houndutil.houndauto.AutoRoutine;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.util.struct.parser.ParseException;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;

public class Autos {

    // public static AutoRoutine FDC(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
    //         AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder)
    //         throws IOException, ParseException {
    //     PathPlannerPath pathStartToF = PathPlannerPath.fromChoreoTrajectory("FDCB", 0);

    //     Pose2d startingPose = pathStartToF.getStartingHolonomicPose().get();

    //     Command command = Commands.sequence(
    //     // path here
    //     );

    //     return new AutoRoutine("FDC", command, List.of(pathStartToF), startingPose);
    // }

    // public static AutoRoutine test(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
    //         AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder)
    //         throws IOException, ParseException {


    //     Command command = Commands.sequence(
    //     // path here
    //     );

    //     return new AutoRoutine("FDC", command, List.of(), startingPose);
    // }

}

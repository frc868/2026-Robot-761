package frc.robot;

import java.io.IOException;
import java.util.List;

import com.pathplanner.lib.path.PathPlannerPath;
import com.techhounds.houndutil.houndauto.AutoRoutine;
import com.techhounds.houndutil.houndlib.BooleanContainer;
import com.techhounds.houndutil.houndlib.subsystems.BaseSwerveDrive.DriveMode;
import org.json.simple.parser.ParseException;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;

public class Autos {
    //H = Human
    //D = Depot
    //C = climber
    public static AutoRoutine HC(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
            AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder)
            throws IOException, ParseException {
        PathPlannerPath path1 = PathPlannerPath.fromChoreoTrajectory("path1");

        Pose2d startingPose = path1.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
            drivetrain.followPathCommand(path1)
        );

        return new AutoRoutine("path1", command, List.of(path1), startingPose);
    }



    public static AutoRoutine test(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
            AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder)
            throws IOException, ParseException {
        PathPlannerPath path1 = PathPlannerPath.fromChoreoTrajectory("path1");

        Pose2d startingPose = path1.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
            drivetrain.followPathCommand(path1)
        );

        return new AutoRoutine("path1", command, List.of(path1), startingPose);
    }


}

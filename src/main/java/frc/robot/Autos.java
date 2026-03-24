package frc.robot;

import java.io.IOException;
import java.util.List;
import java.util.function.Supplier;

import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.GeometryUtil;
import com.techhounds.houndutil.houndauto.AutoRoutine;
import com.techhounds.houndutil.houndauto.Reflector;
import com.techhounds.houndutil.houndlib.DoubleContainer;
import com.techhounds.houndutil.houndlib.Utils;

import org.json.simple.parser.ParseException;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.*;
import frc.robot.subsystems.*;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Rotations;
import static frc.robot.subsystems.Arm.Constants.*;

public class Autos {
    // LeftNeutral2x
    // H = Human
    // D = Depot
    // C = Climb
    // S = Shoot

    // ST = Start
    // SS = StartShoot
    // ES = EndShoot
    // H = HumanPlayer
    // D = Depot

    public static AutoRoutine LeftNeutral2x(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
            Intake intake, Hopper hopper, Feeder feeder,
            ShotCalculator shotCalculator)
            throws IOException, ParseException {
        PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("LeftCycle1", 0);
        PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("LeftCycle1", 1);
        PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("LeftCycle1", 2);

        PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("LeftCycle2", 0);
        PathPlannerPath five = PathPlannerPath.fromChoreoTrajectory("LeftCycle2", 1);

        Pose2d STPose = one.getStartingHolonomicPose().get();
        Command command = Commands.sequence(
                Commands.deadline(
                        drivetrain.followPathCommand(one),
                        RobotCommands.deployIntakeCommand(arm)),

                Commands.deadline(
                        drivetrain.followPathCommand(two),
                        intake.runRollersCommand()),

                Commands.deadline(
                        drivetrain.followPathCommand(three),
                        shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(45))),

                RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake, arm)
                        .withTimeout(5),

                Commands.deadline(
                        drivetrain.followPathCommand(four),
                        intake.runRollersCommand()),

                Commands.deadline(
                        drivetrain.followPathCommand(five),
                        shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(45))),

                RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake, arm));

        return new AutoRoutine("LeftNeutral2x", command,
                List.of(one, two, three, four, five),
                STPose);
    }

    public static AutoRoutine RIGHTADVANCED(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
            Intake intake, Hopper hopper, Feeder feeder,
            ShotCalculator shotCalculator)
            throws IOException, ParseException {
        PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("RIGHTADVANCED", 0);
        PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("RIGHTADVANCED", 1);
        PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("RIGHTADVANCED", 2);
        PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("RIGHTADVANCED", 3);

        Pose2d STPose = one.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                arm.setVoltageCommand(() -> Units.Volts.of(-6)).withTimeout(0.5), // intake out
                RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake, arm)
                        .withTimeout(5),
                arm.setVoltageCommand(() -> Units.Volts.of(4)).withTimeout(0.6), // intake in
                drivetrain.followPathCommand(one),
                Commands.parallel(
                        drivetrain.followPathCommand(two),
                        arm.setVoltageCommand(() -> Units.Volts.of(-6)).withTimeout(0.5)), // intake
                                                                                           // out
                Commands.deadline(
                        drivetrain.followPathCommand(three),
                        intake.setOverridenSpeedCommand(() -> 1.0)),
                Commands.deadline(
                        drivetrain.followPathCommand(four),
                        intake.setOverridenSpeedCommand(() -> 1.0)));

        return new AutoRoutine("RIGHTADVANCED", command,
                List.of(one, two, three, four),
                STPose);
    }

    public static AutoRoutine LEFTADVANCED(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
            Intake intake, Hopper hopper, Feeder feeder,
            ShotCalculator shotCalculator)
            throws IOException, ParseException {
        PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 0);
        PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 1);
        PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 2);
        PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 3);
        PathPlannerPath five = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 4);

        // dont shoot preload
        // add lockwheelcommand
        Pose2d STPose = one.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                drivetrain.followPathCommand(one),
                Commands.parallel(
                        drivetrain.followPathCommand(two),
                        arm.setVoltageCommand(() -> Units.Volts.of(-6)).withTimeout(0.5)), // intake
                                                                                           // out
                Commands.deadline(
                        drivetrain.followPathCommand(three),
                        intake.setOverridenSpeedCommand(() -> 1.0)),

                Commands.deadline(
                        drivetrain.followPathCommand(four),
                        intake.setOverridenSpeedCommand(() -> 1.0)),

                drivetrain.followPathCommand(five),
                drivetrain.driveToPoseCommand(() -> RobotCommands.alignStaticShoot(drivetrain))
                        .withTimeout(3),
                RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake, arm));

        return new AutoRoutine("LEFTADVANCED", command,
                List.of(one, two, three, four, five),
                STPose);
    }

    public static AutoRoutine LEFT(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Intake intake,
            Hopper hopper, Feeder feeder,
            ShotCalculator shotCalculator)
            throws IOException, ParseException {
        PathPlannerPath ST_SS = PathPlannerPath.fromChoreoTrajectory("LEFT", 0);

        Pose2d STPose = ST_SS.getStartingHolonomicPose().get();

        Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

        // Gets end pose of path
        // Pose2d SS_ES_ENDPOSE = SS_ES.getPathPoses().get(SS_ES.getPathPoses().size() -
        // 1);

        Command command = Commands.sequence(
                arm.setVoltageCommand(() -> Units.Volts.of(-6)).withTimeout(0.5),
                RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake, arm).withTimeout(5)

        );
        return new AutoRoutine("LEFT", command,
                List.of(ST_SS),
                STPose);
    }

    public static AutoRoutine RIGHT(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Intake intake,
            Hopper hopper, Feeder feeder,
            ShotCalculator shotCalculator)
            throws IOException, ParseException {
        PathPlannerPath ST_SS = PathPlannerPath.fromChoreoTrajectory("RIGHT", 0);

        Pose2d STPose = ST_SS.getStartingHolonomicPose().get();

        Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

        // Gets end pose of path
        // Pose2d SS_ES_ENDPOSE = SS_ES.getPathPoses().get(SS_ES.getPathPoses().size() -
        // 1);

        Command command = Commands.sequence(
                arm.setVoltageCommand(() -> Units.Volts.of(-6)).withTimeout(0.5),
                RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake, arm).withTimeout(5)

        );
        return new AutoRoutine("RIGHT", command,
                List.of(ST_SS),
                STPose);
    }

}
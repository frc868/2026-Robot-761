package frc.robot;

import java.io.IOException;
import java.util.List;

import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import com.techhounds.houndutil.houndauto.AutoRoutine;

import org.json.simple.parser.ParseException;

import edu.wpi.first.math.geometry.Pose2d;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;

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

        public static AutoRoutine RightNeutral2x(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {

                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 0).mirrorPath();
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 1).mirrorPath();
                PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 2).mirrorPath();
                PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("CycleNeutral", 0).mirrorPath();
                PathPlannerPath five = PathPlannerPath.fromChoreoTrajectory("CycleNeutral", 1).mirrorPath();

                Pose2d STPose = one.getStartingHolonomicPose().get();
                Command command = Commands.sequence(
                                Commands.deadline(
                                                drivetrain.followPathCommand(one),
                                                superstructure.deployIntakeCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(two),
                                                intake.runRollersCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(three),
                                                superstructure.prepAutoShootCommand()),
                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand())
                                                .withTimeout(6.5),

                                Commands.deadline(
                                                drivetrain.followPathCommand(four),
                                                intake.runRollersCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(five),
                                                superstructure.prepAutoShootCommand(),
                                                Commands.waitSeconds(0.05)),

                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand()));

                return new AutoRoutine("RightNeutral2x", command,
                                List.of(one, two, three, four, five),
                                STPose);
        }

        public static AutoRoutine LeftNeutral2x(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {

                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 0);
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 1);
                PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 2);

                PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("CycleNeutral", 0);
                PathPlannerPath five = PathPlannerPath.fromChoreoTrajectory("CycleNeutral", 1);


                Pose2d STPose = one.getStartingHolonomicPose().get();
                Command command = Commands.sequence(
                                Commands.deadline(
                                                drivetrain.followPathCommand(one),
                                                superstructure.deployIntakeCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(two),
                                                intake.runRollersCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(three),
                                                superstructure.prepAutoShootCommand()),
                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand())
                                                .withTimeout(6.5),
                                intake.reverseRollersCommand().withTimeout(0.25),

                                Commands.deadline(
                                                drivetrain.followPathCommand(four),
                                                intake.runRollersCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(five),
                                                superstructure.prepAutoShootCommand(),
                                                Commands.waitSeconds(0.05)),

                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand()));

                return new AutoRoutine("LeftNeutral2x", command,
                                List.of(one, two, three, four, five),
                                STPose);
        }

        // public static AutoRoutine RIGHTADVANCED(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
        //                 Intake intake, Hopper hopper, Feeder feeder,
        //                 Superstructure superstructure)
        //                 throws IOException, ParseException {
        //         PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 0);
        //         PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 1);
        //         PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 2);
        //         PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 3);
        //         PathPlannerPath five = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 4);

        // one.mirrorPath();
        // two.mirrorPath();
        // three.mirrorPath();
        // four.mirrorPath();
        // five.mirrorPath();

        // Pose2d STPose = one.getStartingHolonomicPose().get();

        // Command command = Commands.sequence(
        // drivetrain.followPathCommand(one),
        // Commands.parallel(
        // drivetrain.followPathCommand(two),
        // arm.setVoltageCommand(() -> Units.Volts.of(-6)).withTimeout(0.5)),

        // Commands.deadline(
        // drivetrain.followPathCommand(three),
        // intake.setOverridenSpeedCommand(() -> 1.0)),

        // Commands.deadline(
        // drivetrain.followPathCommand(four),
        // intake.setOverridenSpeedCommand(() -> 1.0)),

        // drivetrain.followPathCommand(five),
        // drivetrain.driveToPoseCommand(() -> superstructure.alignStaticShoot())
        // .withTimeout(3),
        // superstructure.shootSequenceCommand());

        // return new AutoRoutine("RIGHTADVANCED", command,
        // List.of(one, two, three, four, five),
        // STPose);
        // }

        // public static AutoRoutine LEFTADVANCED(Drivetrain drivetrain, Shooter
        // shooter, Pivot pivot, Arm arm,
        // Intake intake, Hopper hopper, Feeder feeder,
        // Superstructure superstructure)
        // throws IOException, ParseException {
        // PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED",
        // 0);
        // PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED",
        // 1);
        // PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED",
        // 2);
        // PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED",
        // 3);
        // PathPlannerPath five = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED",
        // 4);

        // // dont shoot preload
        // // add lockwheelcommand
        // Pose2d STPose = one.getStartingHolonomicPose().get();

        // Command command = Commands.sequence(
        // drivetrain.followPathCommand(one),
        // Commands.parallel(
        // drivetrain.followPathCommand(two),
        // arm.setVoltageCommand(() -> Units.Volts.of(-6)).withTimeout(0.5)), // intake
        // // out
        // Commands.deadline(
        // drivetrain.followPathCommand(three),
        // intake.setOverridenSpeedCommand(() -> 1.0)),

        // Commands.deadline(
        // drivetrain.followPathCommand(four),
        // intake.setOverridenSpeedCommand(() -> 1.0)),

        // drivetrain.followPathCommand(five),
        // drivetrain.driveToPoseCommand(() -> superstructure.alignStaticShoot())
        // .withTimeout(3),
        // superstructure.shootSequenceCommand());

        // return new AutoRoutine("LEFTADVANCED", command,
        // List.of(one, two, three, four, five),
        // STPose);
        // }

        public static AutoRoutine StaticShoot(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake,
                        Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {
                PathPlannerPath ST_SS = PathPlannerPath.fromChoreoTrajectory("StaticShoot", 0);

                Pose2d STPose = ST_SS.getStartingHolonomicPose().get();

                Command command = Commands.sequence(
                                superstructure.prepAutoShootCommand().withTimeout(1),
                                superstructure.shootAnywhereAutoCommand().withTimeout(5));
                return new AutoRoutine("StaticShoot", command,
                                List.of(ST_SS),
                                STPose);
        }

        public static AutoRoutine Depot(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake,
                        Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {
                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("Depot", 0);
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("Depot", 1);

                Pose2d STPose = one.getStartingHolonomicPose().get();

                Command command = Commands.sequence(
                                superstructure.prepShootCommand().withTimeout(0.5),
                                superstructure.shootAnywhereAutoCommand().withTimeout(5),
                                Commands.deadline(
                                                drivetrain.followPathCommand(one),
                                                intake.runRollersCommand()),
                                Commands.deadline(
                                                drivetrain.followPathCommand(two),
                                                superstructure.prepAutoShootCommand()),
                                superstructure.shootAnywhereAutoCommand()

                );
                return new AutoRoutine("Depot", command,
                                List.of(one, two),
                                STPose);
        }

}
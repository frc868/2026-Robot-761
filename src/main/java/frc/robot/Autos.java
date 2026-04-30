package frc.robot;

import java.io.IOException;
import java.util.List;

import org.json.simple.parser.ParseException;

import com.pathplanner.lib.path.PathPlannerPath;
import com.techhounds.houndutil.houndauto.AutoRoutine;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Feeder;
import frc.robot.subsystems.Hopper;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Pivot;
import frc.robot.subsystems.Shooter;

public class Autos {
        /**
         * Go out from left trench and goes back over bump to shoot
         * Then goes to depot and shoots
         */
        public static AutoRoutine NeutralDepot(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {

                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 0);
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 1);
                PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 2);

                PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("DepotCycle2", 0);
                PathPlannerPath five = PathPlannerPath.fromChoreoTrajectory("DepotCycle2", 1);

                Pose2d STPose = one.getStartingHolonomicPose().get();
                Command command = Commands.sequence(
                                Commands.deadline(
                                                drivetrain.followPathCommand(one),
                                                superstructure.deployIntakeCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(two),
                                                intake.runRollersAutoCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(three),

                                                superstructure.prepAutoShootCommand()),
                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand())
                                                .withTimeout(Constants.MechanismConstants.AUTO_SHOOT_TIME),

                                Commands.deadline(
                                                drivetrain.followPathCommand(four),
                                                intake.runRollersCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(five),

                                                superstructure.prepAutoShootCommand(),
                                                Commands.waitSeconds(0.05)),

                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand()));

                return new AutoRoutine("NeutralDepot", command,
                                List.of(one, two, three, four, five),
                                STPose);
        }

        /** I believe thi sis outdated */
        public static AutoRoutine LeftNeutral2xDelay(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {

                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 0);
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 1);
                PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 2);

                PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED2", 0);
                PathPlannerPath five = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED2", 1);

                Pose2d STPose = one.getStartingHolonomicPose().get();
                Command command = Commands.sequence(
                                Commands.waitSeconds(3),
                                Commands.deadline(
                                                drivetrain.followPathCommand(one),
                                                superstructure.deployIntakeCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(two),
                                                intake.runRollersAutoCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(three),

                                                superstructure.prepAutoShootCommand()),
                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand())
                                                .withTimeout(Constants.MechanismConstants.AUTO_SHOOT_TIME),

                                Commands.deadline(
                                                drivetrain.followPathCommand(four),
                                                intake.runRollersCommand(),
                                                arm.setVoltageCommand(() -> Units.Volts.of(-2)).withTimeout(1)),

                                Commands.deadline(
                                                drivetrain.followPathCommand(five),

                                                superstructure.prepAutoShootCommand(),
                                                Commands.waitSeconds(0.05)),

                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand()));

                return new AutoRoutine("LeftNeutral2xDelay", command,
                                List.of(one, two, three, four, five),
                                STPose);
        }

        /**
         * Start in delay posiiton and go out to swipe and come back through trench and
         * then go to tower to shoot
         * then collect depot if theres time (probably not)
         */
        public static AutoRoutine DelayNeutralTrenchLeft(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {

                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("DelayNeutralTrench", 0);
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("DelayNeutralTrench", 1);
                PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("DelayNeutralTrench", 2);
                PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("DelayNeutralTrench", 3);

                Pose2d STPose = one.getStartingHolonomicPose().get();
                Command command = Commands.sequence(
                                Commands.waitSeconds(1),
                                Commands.deadline(
                                                drivetrain.followPathCommand(one),
                                                superstructure.deployIntakeCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(two),
                                                intake.runRollersAutoCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(three),

                                                superstructure.prepAutoShootCommand()),
                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand())
                                                .withTimeout(Constants.MechanismConstants.AUTO_SHOOT_TIME),

                                Commands.deadline(
                                                drivetrain.followPathCommand(four),
                                                intake.runRollersCommand(),
                                                arm.setVoltageCommand(() -> Units.Volts.of(-3)).withTimeout(1)));

                return new AutoRoutine("DelayNeutralTrenchLeft", command,
                                List.of(one, two, three, four),
                                STPose);
        }

        /**
         * Start in delay posiiton and go out to swipe and come back through trench and
         * then go to tower to shoot
         * then collect depot if theres time (probably not)
         */
        public static AutoRoutine DelayNeutralTrenchRight(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {

                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("DelayNeutralTrench", 0).mirrorPath();
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("DelayNeutralTrench", 1).mirrorPath();
                PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("DelayNeutralTrench", 2).mirrorPath();
                PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("DelayNeutralTrench", 3).mirrorPath();

                Pose2d STPose = one.getStartingHolonomicPose().get();
                Command command = Commands.sequence(
                                Commands.waitSeconds(1),
                                Commands.deadline(
                                                drivetrain.followPathCommand(one),
                                                superstructure.deployIntakeCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(two),
                                                intake.runRollersAutoCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(three),

                                                superstructure.prepAutoShootCommand()),
                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand())
                                                .withTimeout(Constants.MechanismConstants.AUTO_SHOOT_TIME),

                                Commands.deadline(
                                                drivetrain.followPathCommand(four),
                                                intake.runRollersCommand(),
                                                arm.setVoltageCommand(() -> Units.Volts.of(-3)).withTimeout(1)));

                return new AutoRoutine("DelayNeutralTrenchRight", command,
                                List.of(one, two, three, four),
                                STPose);
        }

        /**
         * Swipe from delay position that goes back over bump
         * shoots statically for a while and then goes back through trench for another
         * swipe
         * expected to end right before bump
         */
        public static AutoRoutine FollowTurretLeft(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {

                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCEDDELAY", 0);
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCEDDELAY", 1);
                PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCEDDELAY", 2);

                PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("FollowTurret2", 0);
                PathPlannerPath five = PathPlannerPath.fromChoreoTrajectory("FollowTurret2", 1);

                Pose2d STPose = one.getStartingHolonomicPose().get();
                Command command = Commands.sequence(
                                Commands.waitSeconds(1),
                                Commands.deadline(
                                                drivetrain.followPathCommand(one),
                                                superstructure.deployIntakeCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(two),
                                                intake.runRollersAutoCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(three),

                                                superstructure.prepAutoShootCommand()),
                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand())
                                                .withTimeout(Constants.MechanismConstants.AUTO_SHOOT_TIME),

                                Commands.deadline(
                                                drivetrain.followPathCommand(four),
                                                intake.runRollersCommand(),
                                                arm.setVoltageCommand(() -> Units.Volts.of(-2)).withTimeout(1)),

                                Commands.deadline(
                                                drivetrain.followPathCommand(five),

                                                superstructure.prepAutoShootCommand(),
                                                Commands.waitSeconds(0.05)),

                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand()));

                return new AutoRoutine("FollowTurretLeft", command,
                                List.of(one, two, three, four, five),
                                STPose);
        }

        /**
         * Swipe from delay position that goes back over bump
         * shoots statically for a while and then goes back through trench for another
         * swipe
         * expected to end right before bump
         */
        public static AutoRoutine FollowTurretRight(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {

                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCEDDELAY", 0).mirrorPath();
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCEDDELAY", 1).mirrorPath();
                PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCEDDELAY", 2).mirrorPath();

                PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("FollowTurret2", 0).mirrorPath();
                PathPlannerPath five = PathPlannerPath.fromChoreoTrajectory("FollowTurret2", 1).mirrorPath();

                Pose2d STPose = one.getStartingHolonomicPose().get();
                Command command = Commands.sequence(
                                Commands.waitSeconds(1),
                                Commands.deadline(
                                                drivetrain.followPathCommand(one),
                                                superstructure.deployIntakeCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(two),
                                                intake.runRollersAutoCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(three),

                                                superstructure.prepAutoShootCommand()),
                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand())
                                                .withTimeout(Constants.MechanismConstants.AUTO_SHOOT_TIME),

                                Commands.deadline(
                                                drivetrain.followPathCommand(four),
                                                intake.runRollersCommand(),
                                                arm.setVoltageCommand(() -> Units.Volts.of(-2)).withTimeout(1)),

                                Commands.deadline(
                                                drivetrain.followPathCommand(five),

                                                superstructure.prepAutoShootCommand(),
                                                Commands.waitSeconds(0.05)),

                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand()));

                return new AutoRoutine("FollowTurretRight", command,
                                List.of(one, two, three, four, five),
                                STPose);
        }

        /** Generic over the bump double swipe */
        public static AutoRoutine LeftNeutral2x(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {

                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 0);
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 1);
                PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 2);

                PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED2", 0);
                PathPlannerPath five = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED2", 1);

                Pose2d STPose = one.getStartingHolonomicPose().get();
                Command command = Commands.sequence(

                                Commands.deadline(
                                                drivetrain.followPathCommand(one),
                                                superstructure.deployIntakeCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(two),
                                                intake.runRollersAutoCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(three),

                                                superstructure.prepAutoShootCommand()),
                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand())
                                                .withTimeout(Constants.MechanismConstants.AUTO_SHOOT_TIME),

                                Commands.deadline(
                                                drivetrain.followPathCommand(four),
                                                intake.runRollersCommand(),
                                                arm.setVoltageCommand(() -> Units.Volts.of(-2)).withTimeout(1)),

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

        /** Generic over the bump double swipe */
        public static AutoRoutine RightNeutral2x(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {

                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 0).mirrorPath();
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 1).mirrorPath();
                PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 2).mirrorPath();

                PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED2", 0).mirrorPath();
                PathPlannerPath five = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED2", 1).mirrorPath();

                Pose2d STPose = one.getStartingHolonomicPose().get();
                Command command = Commands.sequence(
                                Commands.deadline(
                                                drivetrain.followPathCommand(one),
                                                superstructure.deployIntakeCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(two),
                                                intake.runRollersAutoCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(three),

                                                superstructure.prepAutoShootCommand()),
                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand())
                                                .withTimeout(Constants.MechanismConstants.AUTO_SHOOT_TIME),

                                Commands.deadline(

                                                drivetrain.followPathCommand(four),
                                                intake.runRollersCommand(),
                                                arm.setVoltageCommand(() -> Units.Volts.of(-2)).withTimeout(1)),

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

        /** Static shoot, starts center then goes back */
        public static AutoRoutine StaticShoot(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake,
                        Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {
                PathPlannerPath ST_SS = PathPlannerPath.fromChoreoTrajectory("StaticShoot", 0);

                Pose2d STPose = ST_SS.getStartingHolonomicPose().get();

                Command command = Commands.sequence(
                                drivetrain.followPathCommand(ST_SS),
                                superstructure.prepAutoShootCommand().withTimeout(1),
                                superstructure.shootAnywhereAutoCommand().withTimeout(5));
                return new AutoRoutine("StaticShoot", command,
                                List.of(ST_SS),
                                STPose);
        }

        /**
         * Start and collect depot, then go by the trench and shoot there, go through
         * trench to then sit at neutral for end of auto
         */
        public static AutoRoutine DepotTrenchNeutral(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake,
                        Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {
                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("CDT", 0);
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("CDT", 1);
                PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("CDT", 2);
                PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("CDT", 3);

                PathPlannerPath five = PathPlannerPath.fromChoreoTrajectory("TrenchNeutral2", 0);

                Pose2d STPose = one.getStartingHolonomicPose().get();

                Command command = Commands.sequence(
                                Commands.deadline(
                                                drivetrain.followPathCommand(one),
                                                superstructure.deployIntakeCommand()),
                                Commands.deadline(drivetrain.followPathCommand(two),
                                                intake.runRollersCommand()),
                                Commands.deadline(
                                                drivetrain.followPathCommand(three),
                                                superstructure.prepAutoShootCommand()),
                                superstructure.shootAnywhereAutoCommand().withTimeout(4),

                                Commands.deadline(
                                                drivetrain.followPathCommand(four),
                                                intake.runRollersCommand()),
                                Commands.deadline(
                                                drivetrain.followPathCommand(five),
                                                intake.runRollersCommand()));

                return new AutoRoutine("DepotTrenchNeutral", command,
                                List.of(one, two, three, four, five),
                                STPose);
        }

        /**
         * Goes to depot and shoots there, then go over bump and try to go for a swipe,
         * in theory it makes it back
         */
        public static AutoRoutine DepotBumpNeutral(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake,
                        Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {
                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("CenterDepot", 0);
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("CenterDepot", 1);
                PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("CenterDepot", 2);

                PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("BumpNeutral2", 0);
                PathPlannerPath five = PathPlannerPath.fromChoreoTrajectory("BumpNeutral2", 1);

                Pose2d STPose = one.getStartingHolonomicPose().get();

                Command command = Commands.sequence(
                                Commands.deadline(
                                                drivetrain.followPathCommand(one),
                                                superstructure.deployIntakeCommand()),
                                Commands.deadline(drivetrain.followPathCommand(two),
                                                intake.runRollersCommand()),
                                Commands.deadline(
                                                drivetrain.followPathCommand(three),
                                                superstructure.prepAutoShootCommand()),
                                superstructure.shootAnywhereAutoCommand().withTimeout(5),

                                Commands.deadline(
                                                drivetrain.followPathCommand(four),
                                                intake.runRollersCommand()),
                                Commands.deadline(
                                                drivetrain.followPathCommand(five),
                                                superstructure.prepAutoShootCommand()),
                                superstructure.shootAnywhereAutoCommand());

                return new AutoRoutine("DepotBumpNeutral", command,
                                List.of(one, two, three, four, five),
                                STPose);
        }
        /**Just a normal double swipe except it stays at neutral collecting for longer and then attempt second swipe */
        public static AutoRoutine SingleSwipeLeft(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {

                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("SingleSwipe", 0);
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("SingleSwipe", 1);
                PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("SingleSwipe", 2);

                PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED2", 0);
                PathPlannerPath five = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED2", 1);

                Pose2d STPose = one.getStartingHolonomicPose().get();
                Command command = Commands.sequence(

                                Commands.deadline(
                                                drivetrain.followPathCommand(one),
                                                superstructure.deployIntakeCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(two),
                                                intake.runRollersAutoCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(three),

                                                superstructure.prepAutoShootCommand()),
                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand())
                                                .withTimeout(Constants.MechanismConstants.AUTO_SHOOT_TIME),

                                Commands.deadline(
                                                drivetrain.followPathCommand(four),
                                                intake.runRollersCommand(),
                                                arm.setVoltageCommand(() -> Units.Volts.of(-2)).withTimeout(1)),

                                Commands.deadline(
                                                drivetrain.followPathCommand(five),

                                                superstructure.prepAutoShootCommand(),
                                                Commands.waitSeconds(0.05)),

                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand()));

                return new AutoRoutine("SingleSwipeLeft", command,
                                List.of(one, two, three, four, five),
                                STPose);
        }
        /**Just a normal double swipe except it stays at neutral collecting for longer and then attempt second swipe */
        public static AutoRoutine SingleSwipeRight(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {

                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("SingleSwipe", 0).mirrorPath();
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("SingleSwipe", 1).mirrorPath();
                PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("SingleSwipe", 2).mirrorPath();

                PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED2", 0).mirrorPath();
                PathPlannerPath five = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED2", 1).mirrorPath();

                Pose2d STPose = one.getStartingHolonomicPose().get();
                Command command = Commands.sequence(

                                Commands.deadline(
                                                drivetrain.followPathCommand(one),
                                                superstructure.deployIntakeCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(two),
                                                intake.runRollersAutoCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(three),

                                                superstructure.prepAutoShootCommand()),
                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand())
                                                .withTimeout(Constants.MechanismConstants.AUTO_SHOOT_TIME),

                                Commands.deadline(
                                                drivetrain.followPathCommand(four),
                                                intake.runRollersCommand(),
                                                arm.setVoltageCommand(() -> Units.Volts.of(-2)).withTimeout(1)),

                                Commands.deadline(
                                                drivetrain.followPathCommand(five),

                                                superstructure.prepAutoShootCommand(),
                                                Commands.waitSeconds(0.05)),

                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand()));

                return new AutoRoutine("SingleSwipeRight", command,
                                List.of(one, two, three, four, five),
                                STPose);
        }
        /**Pain */
        public static AutoRoutine SingleSwipeDelayLeft(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Intake intake, Hopper hopper, Feeder feeder,
                        Superstructure superstructure)
                        throws IOException, ParseException {

                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("SingleSwipeDelay", 0);
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("SingleSwipeDelay", 1);
                PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("SingleSwipeDelay", 2);
                PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("SingleSwipeDelay", 3);

                Pose2d STPose = one.getStartingHolonomicPose().get();
                Command command = Commands.sequence(
                                Commands.waitSeconds(1),
                                Commands.deadline(
                                                drivetrain.followPathCommand(one),
                                                superstructure.deployIntakeCommand()),

                                Commands.deadline(
                                                drivetrain.followPathCommand(two),
                                                intake.runRollersAutoCommand()),
                                // Finish intaking after auto
                                Commands.deadline(
                                                drivetrain.followPathCommand(three),
                                                intake.setVoltageCommand(() -> Units.Volts.of(5))),
                                // NEED TO CHANGE AUTO FOR ACTUAL MATCH
                                Commands.deadline(
                                                drivetrain.followPathCommand(four),
                                                superstructure.prepAutoShootCommand()),

                                Commands.parallel(
                                                superstructure.shootAnywhereAutoCommand()));

                return new AutoRoutine("DelayNeutralTrenchRight", command,
                                List.of(one, two, three, four),
                                STPose);
        }

}
// package frc.robot;

// import java.io.IOException;
// import java.util.List;
// import java.util.function.Supplier;

// import com.pathplanner.lib.path.PathPlannerPath;
// import com.pathplanner.lib.util.GeometryUtil;
// import com.techhounds.houndutil.houndauto.AutoRoutine;
// import com.techhounds.houndutil.houndauto.Reflector;
// import com.techhounds.houndutil.houndlib.Utils;

// import org.json.simple.parser.ParseException;

// import edu.wpi.first.math.geometry.Pose2d;
// import edu.wpi.first.math.geometry.Rotation2d;
// import edu.wpi.first.math.geometry.Translation2d;
// import edu.wpi.first.math.kinematics.ChassisSpeeds;
// import edu.wpi.first.units.Units;
// import edu.wpi.first.wpilibj2.command.Command;
// import edu.wpi.first.wpilibj2.command.Commands;
// import frc.robot.subsystems.*;

// import frc.robot.subsystems.Arm.Constants.Position;

// import frc.robot.subsystems.AutoClimber.Constants.*;

// import static frc.robot.subsystems.AutoClimber.Constants.*;
// import static frc.robot.subsystems.Arm.Constants.*;

// public class Autos {

//     // H = Human
//     // D = Depot
//     // C = Climb
//     // S = Shoot

//     // ST = Start
//     // SS = StartShoot
//     // ES = EndShoot
//     // H = HumanPlayer
//     // D = Depot

//     public static AutoRoutine Test(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
//             AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
//             ShotCalculator shotCalculator)
//             throws IOException, ParseException {
//         PathPlannerPath ST_SS = PathPlannerPath.fromChoreoTrajectory("Test", 0);
//         PathPlannerPath SS_ES = PathPlannerPath.fromChoreoTrajectory("Test", 1);

//         Pose2d STPose = ST_SS.getStartingHolonomicPose().get();

//         Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

//         //Gets end pose of path
//         //Pose2d SS_ES_ENDPOSE = SS_ES.getPathPoses().get(SS_ES.getPathPoses().size() - 1);


//         Command command = Commands.sequence(
//                 drivetrain.followPathCommand(ST_SS),

//                 Commands.parallel(
//                         Commands.deadline(
//                                 //drivetrain.driveToPoseCommand(()-> SS_ES_ENDPOSE),
//                                 drivetrain.followPathCommand(SS_ES),
//                                 hopper.flipVoltagesCommand(),
//                                 feeder.runRollersCommand(),
//                                 shooter.spinAtVelocityCommand(() -> shotSupplier.get().velocity()),
//                                 pivot.moveToArbitraryPositionCommand(() -> shotSupplier.get().angle()))),
//                 autoClimber.moveToPositionCommand(() -> AutoClimber.Position.TOP));

//         return new AutoRoutine("Test", command,
//                 List.of(ST_SS, SS_ES),
//                 STPose);
//     }

//     public static AutoRoutine HSCl(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
//             AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
//             ShotCalculator shotCalculator)
//             throws IOException, ParseException {
//         PathPlannerPath pathStartToHuman = PathPlannerPath.fromChoreoTrajectory("HSC", 0);
//         PathPlannerPath pathHumanToAlignShoot = PathPlannerPath.fromChoreoTrajectory("HSC", 1);
//         PathPlannerPath pathAlignShootToEndShoot = PathPlannerPath.fromChoreoTrajectory("HSC", 2);
//         PathPlannerPath pathEndShootToClimb = PathPlannerPath.fromChoreoTrajectory("HSC", 3);

//         Pose2d startingPose = pathStartToHuman.getStartingHolonomicPose().get();

//         Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

//         Command command = Commands.sequence(
//                 // Start position to human player, deploy intake
//                 Commands.parallel(
//                         drivetrain.followPathCommand(pathStartToHuman),
//                         arm.moveToPositionCommand(() -> Position.DEPLOY)),
//                 // Let human player deloy balls
//                 Commands.waitSeconds(1.5),
//                 // drive to hub with preset 2d translation, shotcalculator for theta
//                 // shoot on the move during for velocity and angle of shooter
//                 // Move autoclimber to top
//                 drivetrain.followPathCommand(pathHumanToAlignShoot),

//                 Commands.deadline(
//                         drivetrain.followPathCommand(pathAlignShootToEndShoot),
//                         hopper.flipVoltagesCommand(),
//                         feeder.runRollersCommand(),
//                         shooter.spinAtVelocityCommand(() -> shotSupplier.get().velocity()),
//                         pivot.moveToArbitraryPositionCommand(() -> shotSupplier.get().angle()),
//                         autoClimber.moveToPositionCommand(() -> Climber.Position.MAX)),
//                 // Move drivetrain to autoclimb position then climb
//                 Commands.sequence(
//                         drivetrain.followPathCommand(pathEndShootToClimb),
//                         drivetrain.wheelLockCommand(),
//                         autoClimber.moveToPositionCommand(() -> Position.HOLDCLIMB))

//         );

//         return new AutoRoutine("HSC", command,
//                 List.of(pathStartToHuman, pathHumanToAlignShoot, pathAlignShootToEndShoot, pathEndShootToClimb),
//                 startingPose);
//     }

//     public static AutoRoutine DSCr(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
//             AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
//             ShotCalculator shotCalculator)
//             throws IOException, ParseException {
//         PathPlannerPath pathStartToDepot = PathPlannerPath.fromChoreoTrajectory("DSC", 0);
//         PathPlannerPath pathDepotToAlignShoot = PathPlannerPath.fromChoreoTrajectory("DSC", 1);
//         PathPlannerPath pathAlignShootToEndShoot = PathPlannerPath.fromChoreoTrajectory("DSC", 2);
//         PathPlannerPath pathEndShootToClimb = PathPlannerPath.fromChoreoTrajectory("DSC", 3);

//         Pose2d startingPose = pathStartToDepot.getStartingHolonomicPose().get();

//         Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

//         Command command = Commands.sequence(
//                 // Start position to human player, deploy intake
//                 Commands.parallel(
//                         drivetrain.followPathCommand(pathStartToDepot),
//                         arm.moveToPositionCommand(() -> Arm.Constants.Position.DEPLOY)),
//                 // Let human player deloy balls
//                 Commands.waitSeconds(1.5),

//                 drivetrain.followPathCommand(pathDepotToAlignShoot),
//                 // drive to hub with preset 2d translation, shotcalculator for theta
//                 // shoot on the move during for velocity and angle of shooter
//                 // Move autoclimber to top
//                 Commands.deadline(
//                         drivetrain.followPathCommand(pathAlignShootToEndShoot),
//                         hopper.flipVoltagesCommand(),
//                         feeder.runRollersCommand(),
//                         shooter.spinAtVelocityCommand(() -> shotSupplier.get().velocity()),
//                         pivot.moveToArbitraryPositionCommand(() -> shotSupplier.get().angle()),
//                         autoClimber.moveToPositionCommand(() -> Position.TOP)),
//                 // Move drivetrain to autoclimb position then climb
//                 Commands.sequence(
//                         drivetrain.followPathCommand(pathEndShootToClimb),
//                         autoClimber.moveToPositionCommand(() -> Position.HOLDCLIMB))

//         );

//         return new AutoRoutine("DSC", command,
//                 List.of(pathStartToDepot, pathDepotToAlignShoot, pathAlignShootToEndShoot, pathEndShootToClimb),
//                 startingPose);
//     }

//     public static AutoRoutine SC(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
//             AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
//             ShotCalculator shotCalculator)
//             throws IOException, ParseException {
//         PathPlannerPath pathsS = PathPlannerPath.fromChoreoTrajectory("SC", 0);
//         PathPlannerPath pathES = PathPlannerPath.fromChoreoTrajectory("SC", 1);
//         PathPlannerPath pathSC = PathPlannerPath.fromChoreoTrajectory("SC", 2);

//         Pose2d startingPose = pathsS.getStartingHolonomicPose().get();

//         Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

//         Command command = Commands.sequence(
//                 // Start position to human player, deploy intake

//                 Commands.deadline(

//                         drivetrain.followPathCommand(pathsS),
//                         hopper.flipVoltagesCommand(),
//                         feeder.runRollersCommand(),
//                         shooter.spinAtVelocityCommand(() -> shotSupplier.get().velocity()),
//                         pivot.moveToArbitraryPositionCommand(() -> shotSupplier.get().angle()),
//                         autoClimber.moveToPositionCommand(() -> Position.UNDERBAR)),
//                 // Move drivetrain to autoclimb position then climb
//                 Commands.sequence(
//                         drivetrain.followPathCommand(pathES),

//                         autoClimber.moveToPositionCommand(() -> Position.HOLDCLIMB)) // TOMMY WAS HERE AND CODED
//                                                                                              // SO MUCH
//         );

//         return new AutoRoutine("SC", command, List.of(pathsS, pathES, pathSC),
//                 startingPose);
//     }

//     public static AutoRoutine SCl(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
//             AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
//             ShotCalculator shotCalculator)
//             throws IOException, ParseException {
//         PathPlannerPath pathStartToShoot = PathPlannerPath.fromChoreoTrajectory("SCl", 0);
//         PathPlannerPath pathShootToClimb = PathPlannerPath.fromChoreoTrajectory("SCr", 1);

//         Pose2d startingPose = pathStartToShoot.getStartingHolonomicPose().get();

//         Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

//         Command command = Commands.sequence(
//                 // Start position to human player, deploy intake

//                 Commands.deadline(
//                         drivetrain.followPathCommand(pathStartToShoot),
//                         hopper.flipVoltagesCommand(),
//                         feeder.runRollersCommand(),
//                         shooter.spinAtVelocityCommand(() -> shotSupplier.get().velocity()),
//                         pivot.moveToArbitraryPositionCommand(() -> shotSupplier.get().angle()),
//                         autoClimber.moveToPositionCommand(() -> Position.UNDERBAR)),
//                 // Move drivetrain to autoclimb position then climb
//                 Commands.sequence(
//                         drivetrain.followPathCommand(pathShootToClimb),

//                         autoClimber.moveToPositionCommand(() -> Position.HOLDCLIMB)) // TOMMY WAS HERE AND CODED
//                                                                                              // SO MUCH
//         );

//         return new AutoRoutine("SCl", command, List.of(pathStartToShoot, pathShootToClimb),
//                 startingPose);
//     }
// }

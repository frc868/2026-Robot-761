package frc.robot;

import java.io.IOException;
import java.util.List;
import java.util.function.Supplier;

import com.pathplanner.lib.path.PathPlannerPath;
import com.techhounds.houndutil.houndauto.AutoRoutine;
import com.techhounds.houndutil.houndlib.BooleanContainer;
import com.techhounds.houndutil.houndlib.subsystems.BaseSwerveDrive.DriveMode;
import org.json.simple.parser.ParseException;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;
import static frc.robot.Autos.Constants.*;
import frc.robot.subsystems.ShotCalculator.ShotData;

public class Autos {
    public static final class Constants {
        public static final Pose2d AUTOCLIMB_XY = new Pose2d(
                Units.Meters.of(1.5252141952514648).in(Units.Meters),
                Units.Meters.of(3.201230525970459).in(Units.Meters),
                Rotation2d.fromDegrees(270));

        public static final Pose2d HC_POSE2D = new Pose2d(
                Units.Meters.of(2.2132718563079834).in(Units.Meters),
                Units.Meters.of(2.222071647644043).in(Units.Meters),
                Rotation2d.fromDegrees(0));
    }

    // H = Human
    // D = Depot
    // C = climber
    public static AutoRoutine HC(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
            AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder, ShotCalculator shotCalculator)
            throws IOException, ParseException {
        PathPlannerPath path1 = PathPlannerPath.fromChoreoTrajectory("path1");

        Pose2d startingPose = path1.getStartingHolonomicPose().get();

        Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

        Command command = Commands.sequence(
                // Start position to human player, deploy intake
                Commands.parallel(
                        drivetrain.followPathCommand(path1),
                        arm.moveToPositionCommand(() -> Arm.Constants.POSITION.DEPLOY)),
                // Let human player deloy balls
                Commands.waitSeconds(1.5),
                // drive to hub with preset 2d translation, shotcalculator for theta
                // shoot on the move during for velocity and angle of shooter
                // Move autoclimber to top
                Commands.parallel(
                        drivetrain.driveToPoseCommand(() -> {
                            return new Pose2d(
                                    HC_POSE2D.getTranslation(),
                                    Rotation2d.fromRadians(
                                            shotSupplier.get().theta().in(Units.Radians)));
                        }),

                        shooter.spinAtVelocityCommand(() -> shotSupplier.get().velocity()),
                        pivot.moveToArbitraryPositionCommand(() -> shotSupplier.get().angle()),
                        autoClimber.moveToPositionCommand(() -> AutoClimber.Constants.CLIMBER_POSITION.TOP)),
                // Move drivetrain to autoclimb position then climb
                Commands.sequence(
                        drivetrain.driveToPoseCommand(() -> AUTOCLIMB_XY),
                        autoClimber.moveToPositionCommand(() -> AutoClimber.Constants.CLIMBER_POSITION.HOLDCLIMB))

        );

        return new AutoRoutine("path1", command, List.of(path1), startingPose);
    }

    public static AutoRoutine test(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
            AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder)
            throws IOException, ParseException {
        PathPlannerPath path1 = PathPlannerPath.fromChoreoTrajectory("path1");

        Pose2d startingPose = path1.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                drivetrain.followPathCommand(path1));

        return new AutoRoutine("path1", command, List.of(path1), startingPose);
    }

}

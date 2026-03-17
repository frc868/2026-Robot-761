package frc.robot;

import java.util.function.Supplier;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;

public class RobotCommands {

    /**Runs everything needed except feeder for shooting using shot calculated values */
    public static Command prepSotmCommand(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Intake intake,
            Hopper hopper,
            ShotCalculator shotCalculator) {
        Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();
            
        return Commands.parallel(
                drivetrain.controlledRotateCommand(() -> shotSupplier.get().getTheta()),
                shooter.spinAtVelocityCommand(() -> shotSupplier.get().getVelocity()),
                pivot.moveToArbitraryPositionCommand(() -> shotSupplier.get().getAngle()),
                intake.runRollersCommand(),
                Commands.sequence(
                        hopper.setOverridenSpeedCommand(() -> 0.8).withTimeout(1),
                        hopper.setOverridenSpeedCommand(() -> 0.6).withTimeout(1)).repeatedly());

    }
    /**Runs shooter, intake, and hopper mostly used for testing purposes */
    public static Command prepShootBasicCommand(Shooter shooter, Hopper hopper, Intake intake) {
        return Commands.parallel(
                shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(40)),
                intake.runRollersCommand(),
                Commands.sequence(
                        hopper.setOverridenSpeedCommand(() -> 0.8).withTimeout(1),
                        hopper.setOverridenSpeedCommand(() -> 0.6).withTimeout(1)).repeatedly());
    }

    public static Command resetAllSubsystemsCommand(Climber climber, AutoClimber autoClimber, Arm arm, Pivot pivot) {
        return Commands.sequence(
                autoClimber.resetPositionCommand(),
                arm.resetPositionCommand(),
                pivot.resetPositionCommand());
    }

public static Command alignTrenchCommand(Drivetrain drivetrain) {
    return Commands.runOnce(() -> {
        double rotation = drivetrain.drivetrain.getRotation().getDegrees();

        // Normalize
        rotation = ((rotation % 360) + 360) % 360;

        double distTo0 = Math.min(rotation, 360 - rotation);
        double distTo180 = Math.abs(rotation - 180);

        double target = (distTo0 <= distTo180) ? 0.0 : 180.0;

        drivetrain.controlledRotateCommand(() -> Units.Degrees.of(target)).schedule();
    });
}

}

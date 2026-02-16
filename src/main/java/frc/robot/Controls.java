package frc.robot;

import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.ShotCalculator.ShotData;
import frc.robot.subsystems.*;

public class Controls {

    public static void configureControls(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
            Climber climber, AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
            ShotCalculator shotCalculator) {

        CommandVirpilJoystick joystick = new CommandVirpilJoystick(port);

        // Supplier<ShotData> shotSupplier = () -> shootOnTheMove(true, drivetrain,
        // shooter, pivot);
        // ShotData shotData = shotSupplier.get();

        drivetrain.teleopDriveCommand(
                () -> -joystick.getY(),
                () -> -joystick.getX(),
                () -> {
                    // If red button for sotm is on, run shot calculations and return theta
                    //If joystick is being used use that for theta instead of twist
                    if (joystick.redButton().getAsBoolean()) {
                        ShotData shotData = shotCalculator.getLatestShotData();
                        double theta = shotData.theta().in(Units.Rotations);
                        return theta;
                    } if ((joystick.getStickX() > 0.05 || joystick.getStickY() > 0.05)){
                        double x = joystick.getStickX();
                        double y = joystick.getStickX();
                        double theta = Math.atan2(y, x); // result in radians
                        return theta;
                     }
                        else {
                        return -joystick.getTwist();
                    }
                });

        joystick.redButton().whileTrue(
                Commands.run(() -> {
                    ShotData shotData = shotCalculator.getLatestShotData();
                    shooter.spinAtVelocityCommand(() -> shotData.velocity());
                    pivot.moveToArbitraryPositionCommand(() -> shotData.angle());
                }, shooter, pivot));



        // Example command cuz im skill issue
        // joystick.flipTriggerIn().onTrue(shooter.spinAtVelocityCommand(() ->
        // Units.RPM.of(40)));

    }

    public static void configureControlsXbox(int port, Shooter shooter, Pivot pivot, Intake intake, Arm arm) {
        CommandXboxController controller = new CommandXboxController(port);

        controller.a().whileTrue(intake.setVoltageCommand(() -> Units.Volts.of(3)));
        controller.b().whileTrue(intake.setVoltageCommand(() -> Units.Volts.of(5)));
        controller.x().whileTrue(intake.setVoltageCommand(() -> Units.Volts.of(7)));
        controller.y().whileTrue(intake.setVoltageCommand(() -> Units.Volts.of(9)));

        arm.setDefaultCommand(arm.setOverridenSpeedCommand(() -> controller.getLeftY() * 7));

    }
}
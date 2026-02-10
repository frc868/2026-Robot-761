
package frc.robot.subsystems;


import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.Tunable;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Velocity;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.FieldConstants;
import frc.robot.subsystems.Drivetrain;
import com.techhounds.houndutil.houndlib.swerve.KrakenSwerveDrive;

public class ShotCalculator extends SubsystemBase {

    private final Drivetrain drivetrain;

    // Numbers needed for shotCalculator
    @Log
    private Pose3d yawPose3d;
    @Log
    private double chassisSpeeds;
    @Log
    private Pose3d pose3d;
    @Log
    private double distanceToGoal;

    

    public ShotCalculator(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
    }

    public Command calculateShot() {
        //targetPosition
        //shootervalues of shooter
        //rotation of robot/

        //return targetLaunchAngle targetlaunchspseed and targetrobottheta


        throw new UnsupportedOperationException("fdsa");
    }
    /**
     * 
     * @param robotPosition
     * @param goalPosition
     * @param robotVelocity
     * @return
     */
    public Translation2d targetPosition(Translation2d robotPosition, Translation2d goalPosition, 
    Translation2d robotVelocity) {
        


        // parameters
        // Robot posiiton 2d
        // xy velocities of robot
        //targetGoal

        // returns xy spot on field
        throw new UnsupportedOperationException("Unimplemented method 'targetPosition'");
 
    }

    public record ShooterOutput(Angle angleRadians, AngularVelocity rotationsPerSecond) {
    }

    /**
     * 
     * @param targetPosition
     * @param velocity
     * @param position
     * @return
     */
    public ShooterOutput shooterValues(
        Translation3d targetPosition, Distance targetDistance, AngularVelocity velocity, Angle position) {

        
        Angle newAngle = computeAngle(targetPosition);

        AngularVelocity newVelocity = computeVelocity(targetDistance, newAngle);

        //AngularVelocity newVelocity = Units.RotationsPerSecond.of(0.0);
        // double newVelocity = computeRpm(targetPosition, velocity);

        return new ShooterOutput(newAngle, newVelocity);
    }

    public Angle computeAngle(Translation3d targetPosition) {
        double calculatedAngle = 0;
        // MATH STUFFS HERE
        return Units.Degrees.of(calculatedAngle);
    }

    /**
     * 
     * @param targetDistance distance to target from robot
     * @param calculatedAngle calculated angle of pivot
     * @return velocity in rps
     */
    public AngularVelocity computeVelocity(Distance targetDistance, Angle calculatedAngle) {
        double angle = calculatedAngle.in(Units.Degrees);
        double distance = targetDistance.in(Units.Meters);

        // DO CALCULATIONS

        double calculatedVelocity = 0;
        // MATH STUFFS HERE
        return Units.RotationsPerSecond.of(calculatedVelocity);
    }

    /**
     * 
     * @param targetPosition Translation 2d of target position
     * @param robotPosition Translation 2d of robot 
     * @return distance from the 2 positions in meters
     */
    public Distance distanceTargetPosition(Translation2d targetPosition, Translation2d robotPosition) {
        double dx = targetPosition.getX() - robotPosition.getX();
        double dy = targetPosition.getY() - robotPosition.getY();

        double distanceTargetPosition = Math.hypot(dx, dy);

        return Units.Meters.of(distanceTargetPosition);
    }

    /**
     * 
     * @param targetPosition Target goal position
     * @param robotPosition  Robot position
     * @return angle in radians that robot should turn
     */
    public double rotationOfRobot(Translation2d targetPosition, Translation2d robotPosition) {

        double dx = targetPosition.getX() - robotPosition.getX();
        double dy = targetPosition.getY() - robotPosition.getY();

        return Math.toRadians(Math.atan2(dy, dx));

    }

    @Override
    public void periodic() {

        // Runs each cycle every 20ms, should have all shot calculations within here,
        // not sure where to return numbers though

        // Set all variables to whatever they have to be

        // Pose2d drivetrainPose = drivetrain.drivetrain.getPose();

        // targetDistance =
        // drivetrainPose.getTranslation().getDistance(targetLocation.toPose2d().getTranslation());
        // targetSpeedRps = DISTANCE_TO_SHOT_SPEED.get(targetDistance);

        // Pose3d shooterPose = new Pose3d(drivetrainPose).plus(BALL_TRANSFORM_CENTER);

        // ChassisSpeeds drivetrainSpeeds = drivetrain.swerve.getFieldRelativeSpeeds();
        // ChassisAccelerations drivetrainAccelerations =
        // drivetrain.getFieldRelativeAccelerations();

    }

}

package frc.robot.subsystems;

import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.geometry.Translation2d;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

@LoggedObject
public class ShotCalculator extends SubsystemBase {

    /**
     * Calculates shot stuff
     * 
     * @param robotPosition
     * @param robotVelocity
     * @param goalPosition
     * @return object list of values needed
     *         Shooter Angle, Shooter Velocity, Drivetrain Theta
     */
    public Object[] calculateShot(Translation2d robotPosition, Translation2d robotVelocity,
            Translation2d goalPosition) {

        Translation2d targetPosition = targetPosition(robotPosition, goalPosition, robotVelocity);

        Distance targetDistance = distanceTargetPosition(targetPosition, robotPosition);

        Angle newAngle = computeAngle(targetDistance);

        AngularVelocity newVelocity = computeVelocity(targetDistance, newAngle);

        Angle theta = computeTheta(targetPosition, robotPosition);

        return new Object[] { newAngle, newVelocity, theta };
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
        // TODO PARAMETERS
        // parameters
        // Robot posiiton 2d
        // xy velocities of robot
        // targetGoal

        // returns xy spot on field
        throw new UnsupportedOperationException("Unimplemented method 'targetPosition'");

    }

    /**
     * Computes Angle of shooter
     * 
     * @param targetDistance distance of robot to target
     * @return Angle of shooter
     */
    public Angle computeAngle(Distance targetDistance) {
        double distance = targetDistance.in(Units.Meters);

        // TODO MATH
        Angle newAngle = Units.Degrees.of(0);

        return newAngle;
    }

    /**
     * Computes AngularVelocity of shooter
     * 
     * @param targetDistance distance of robot to target
     * @param newAngle       calculated angle of shooter
     * @return AngularVelocity of shooter
     */
    public AngularVelocity computeVelocity(Distance targetDistance, Angle newAngle) {
        double distance = targetDistance.in(Units.Meters);
        double angle = newAngle.in(Units.Radians);
        // TODO MATH
        AngularVelocity newVelocity = Units.RPM.of(0);

        return newVelocity;
    }

    /**
     * 
     * @param targetPosition Translation 2d of target position
     * @param robotPosition  Translation 2d of robot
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
     * @return Angle robot should turn
     */
    public Angle computeTheta(Translation2d targetPosition, Translation2d robotPosition) {

        double dx = targetPosition.getX() - robotPosition.getX();
        double dy = targetPosition.getY() - robotPosition.getY();

        // return Units.Radians.of(Math.atan2(dy, dx));
        return Units.Radians.of(Math.atan2(dy, dx));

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

package frc.robot.subsystems;

import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.geometry.Translation2d;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Acceleration;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.Time;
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
            Translation2d goalPosition, boolean shootOnTheMove) {

        Distance goalHeight = Units.Inches.of(60);
        Distance goalDistance = distanceGoalPosition(goalPosition, robotPosition);


        Translation2d targetPosition;

        if (shootOnTheMove = true) {
            //set intitial adjustedGoal
            Translation2d adjustedGoal = goalPosition;
            //Loop recursively 5 times
            for (int i = 0; i < 5; i++) {
            //set distance as double
            double d = adjustedGoal.getDistance(adjustedGoal);

            //Angle based on distance
            double a = (Math.PI / 2 - d / 10);
            Angle angle = Units.Radians.of(a);

            //Find time
            Time time = computeTime(goalDistance, goalHeight, angle);
            double t = time.in(Units.Seconds);

            //I totally know what this does
            Translation2d shift = robotVelocity.times(t);
            adjustedGoal = goalPosition.minus(shift);

            }
            //set targetPosition
            targetPosition = adjustedGoal;

        } else {
            //If sotm is disabled, it doesn't adjust goal position
            targetPosition = goalPosition;
        }

        //Calculate for velocity and rotations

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
            Translation2d robotVelocity, Distance goalDistance, Distance goalHeight, Angle angle) {

        double linearVelocity = Math.hypot(robotVelocity.getX(), robotVelocity.getY());

        Time time = computeTime(goalDistance, goalHeight, angle);

        // negative Velocity times time

        // returns xy spot on field
        throw new UnsupportedOperationException("Unimplemented method 'targetPosition'");

    }

    /*
     * input the known goal position into the top equation (with angle as you've
     * modeled it with distance) to solve for T
     * change the goal position by -VT (robot's velocity * -1 * time)
     * 
     * recalculate T using the new goal position
     * if you do this a few times it should give a good enough approximat
     * ion for the target position which can then be used for all of the other
     * important calculations
     */
    /*
     * if shoot on the move is enabled, it will use the actual
     * goal pos and a few loops of calculating the shoot time and plugging it back
     * into the change by the robot's velocity (4-6 or so is good) to calculate the
     * target pos
     * if shoot on the move is disabled, it will just use the initial pos and move
     * on immediately
     * 
     */

    /**
     * Finds time for ball to reach goal i think
     * 
     * @param goalDistance distance to goal in meters
     * @return time
     */
    public Time computeTime(Distance goalDistance, Distance goalHeight, Angle newAngle) {
        LinearAcceleration gravity = Units.MetersPerSecondPerSecond.of(9.8);

        // Height is 60 inches, value in meters
        double h = goalHeight.in(Units.Meters);// height of goal
        double d = goalDistance.in(Units.Meters); // distance from goal
        double a = newAngle.in(Units.Radians); // calculated launch angle
        double g = gravity.in(Units.MetersPerSecondPerSecond); // gravity

        double time = Math.sqrt((d * Math.tan(a) - h) / g);

        return Units.Seconds.of(time);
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

    public Distance distanceGoalPosition(Translation2d goalPosition, Translation2d robotPosition) {
        double dx = goalPosition.getX() - robotPosition.getX();
        double dy = goalPosition.getY() - robotPosition.getY();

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
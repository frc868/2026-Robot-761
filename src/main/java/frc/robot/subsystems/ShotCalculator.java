
package frc.robot.subsystems;

import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Acceleration;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


@LoggedObject
public class ShotCalculator extends SubsystemBase {

    /**
     * 
     * @param sotm boolean for if shoot on the move is enabled
     * @param drivetrain drivetrain subsystem
     * @param shooter shooter subsystem
     * @param pivot pivot subsystem
     * @return Commands.parallel setings shooter, and pivot angle/velocity
     * drivetrain controlledRotate
     */
    public Command shootOnTheMove(boolean sotm, Drivetrain drivetrain, Shooter shooter, Pivot pivot) {
        Pose2d robotPose2d = drivetrain.drivetrain.getPose();
        ChassisSpeeds currentSpeeds = drivetrain.drivetrain.getFieldRelativeSpeeds();

        double xGoal = 182.11 * 0.0254;
        double yGoal = (317.69 / 2) * 0.0254;
        double zGoal = 72 * 0.0254;

        Translation2d robotPosition = robotPose2d.getTranslation();
        Translation2d robotVelocity = new Translation2d(currentSpeeds.vxMetersPerSecond,
                currentSpeeds.vyMetersPerSecond);
        Translation2d goalPosition = new Translation2d(xGoal, yGoal);
        Distance goalHeight = Units.Meters.of(zGoal);

        ShotData shotCalculations = calculateShot(robotPosition, robotVelocity, goalPosition, goalHeight, sotm);

        AngularVelocity shooterVelocity = shotCalculations.velocity();
        Angle pivotAngle = shotCalculations.angle();
        Angle driveTheta = shotCalculations.theta();

        return Commands.parallel (
                shooter.spinAtVelocityCommand(() -> shooterVelocity),
                pivot.moveToArbitraryPositionCommand(() -> pivotAngle),
                drivetrain.controlledRotateCommand(()-> driveTheta));
    }

    public record ShotData(
            Angle angle,
            AngularVelocity velocity,
            Angle theta) {
    }

    /**
     * Calculates shot stuff
     * 
     * @param robotPosition  Translation2d
     * @param robotVelocity  Translation2d
     * @param goalPosition   Translation2d
     * @param goalHeight     Distance of height goal
     * @param shootOnTheMove boolean
     * @return object list of values needed
     *         Shooter Angle, Shooter Velocity, Drivetrain Theta
     */
    public ShotData calculateShot(Translation2d robotPosition, Translation2d robotVelocity,
            Translation2d goalPosition, Distance goalHeight, boolean shootOnTheMove) {

        Translation2d targetPosition;
        // if sotm is enabled adjusts targetPosition
        // If sotm is disabled, it doesn't adjust goal position

        if (shootOnTheMove) {
            targetPosition = calculateTargetPosition(goalPosition, robotPosition, robotVelocity, goalHeight, 5);
        } else {
            targetPosition = goalPosition;
        }

        // Calculate for velocity and rotations

        Distance targetDistance = distanceTargetPosition(targetPosition, robotPosition);

        Angle newAngle = computeAngle(targetDistance);

        AngularVelocity newVelocity = computeVelocity(targetDistance, newAngle);

        Angle theta = computeTheta(targetPosition, robotPosition);

        return new ShotData(newAngle, newVelocity, theta);
    }

    /**
     * Finds targetPosition if sotm is enabled
     * 
     * @param goalPosition  Translation2d
     * @param robotPosition Translation2d
     * @param robotVelocity Translation2d
     * @param goalHeight    Distance
     * @param iterations    int
     * @return adjustedGoal
     */
    public Translation2d calculateTargetPosition(Translation2d goalPosition, Translation2d robotPosition,
            Translation2d robotVelocity, Distance goalHeight, int iterations) // number of loops
    {
        // Initialize adjusted goal
        Translation2d adjustedGoal = goalPosition;

        for (int i = 0; i < iterations; i++) {

            // Distance from robot to the adjusted goal
            double d = robotPosition.getDistance(adjustedGoal);
            Distance dMeters = Units.Meters.of(d);

            // Angle based on distance
            double a = Math.PI / 2 - d / 10.0;
            Angle angle = Units.Radians.of(a);

            // Compute flight time
            Time time = computeTime(dMeters, goalHeight, angle);
            double t = time.in(Units.Seconds);

            // Totally know what this does
            Translation2d shift = robotVelocity.times(t);
            adjustedGoal = goalPosition.minus(shift);
        }

        // return final adjusted goal
        return adjustedGoal;
    }

    /**
     * Finds time for ball to reach goal
     * 
     * @param goalDistance Distance to goal
     * @param goalHeight   Height of goal
     * @param newAngle     Angle of shot
     * @return Time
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
     * @param targetDistance Distance of robot to target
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
     * @param targetPosition Target goal position
     * @param robotPosition  Robot position
     * @return Angle robot should turn
     */
    public Angle computeTheta(Translation2d targetPosition, Translation2d robotPosition) {

        double dx = targetPosition.getX() - robotPosition.getX();
        double dy = targetPosition.getY() - robotPosition.getY();

        return Units.Radians.of(Math.atan2(dy, dx));

    }

    /**
     * 
     * @param targetPosition Translation 2d of target position
     * @param robotPosition  Translation 2d of robot
     * @return distance from the 2 positions as Distance
     */
    public Distance distanceTargetPosition(Translation2d targetPosition, Translation2d robotPosition) {
        double dx = targetPosition.getX() - robotPosition.getX();
        double dy = targetPosition.getY() - robotPosition.getY();

        double distanceTargetPosition = Math.hypot(dx, dy);

        return Units.Meters.of(distanceTargetPosition);
    }

    /**
     * 
     * @param goalPosition  Translation 2d of target position
     * @param robotPosition Translation 2d of robot
     * @return distance from the 2 positions as Distance
     */
    public Distance distanceGoalPosition(Translation2d goalPosition, Translation2d robotPosition) {
        double dx = goalPosition.getX() - robotPosition.getX();
        double dy = goalPosition.getY() - robotPosition.getY();

        double distanceTargetPosition = Math.hypot(dx, dy);

        return Units.Meters.of(distanceTargetPosition);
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
    }

}
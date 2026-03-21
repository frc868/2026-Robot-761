
package frc.robot.subsystems;

import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static edu.wpi.first.units.Units.RadiansPerSecond;
import static frc.robot.subsystems.ShotCalculator.Constants.*;
import static frc.robot.Constants.FIELD_CONSTANTS.*;
// @SuppressWarnings("unused")

@LoggedObject
public class ShotCalculator extends SubsystemBase {
    public final class Constants {
        // (x,y,z) of the goal on the field
        // Note: X is length Y is width from a top down view with blue on right
        // Z is height
        public static final Pose3d HUB_POSE = Utils.shouldFlipValueToRed()
                ? frc.robot.Constants.FIELD_CONSTANTS.RED_HUB_POSE
                : frc.robot.Constants.FIELD_CONSTANTS.BLUE_HUB_POSE;

        public static final Distance XGOAL = Units.Meters.of(HUB_POSE.getX());
        public static final Distance YGOAL = Units.Meters.of(HUB_POSE.getY());
        public static final Distance ZGOAL = Units.Meters.of(HUB_POSE.getZ());

        // Prevents the loop that finds the target position from lasting forever
        public static final int ITERATION_MAX = 5;

        // Offset to the center of the shooters from the center of the robot
        public static final Distance SHOOTERX_OFFSET = Units.Inches.of(7.9013);
        public static final Distance SHOOTERY_OFFSET = Units.Inches.of(0.4375);
        public static final Distance SHOOTERZ_OFFSET = Units.Inches.of(16.953);
        public static final Distance WHEEL_RADIUS = Units.Inches.of(1.5);
    }

    // Add all subsystems needed for shot calculating
    private final Drivetrain drivetrain;
    // Typically only drivetrain would be here, but need angleadjust cuz of linkage
    private final Pivot pivot;

    public ShotCalculator(Drivetrain drivetrain, Pivot pivot) {
        this.drivetrain = drivetrain;
        this.pivot = pivot;
    }

    @Log
    private Angle goalAngle = Units.Degrees.of(0);
    @Log
    private Angle goalTheta = Units.Degrees.of(0);
    @Log
    private AngularVelocity goalVelocity = Units.RotationsPerSecond.of(0);

    // initialize latestshotdata variable
    @Log
    public ShotData latestShotData = new ShotData(Units.Degrees.of(10), Units.RadiansPerSecond.of(50),
            Units.Degrees.of(15));

    @Override
    public void periodic() {
        // Every 20ms, calculate a new shot for the robot to aim for
        latestShotData = shootOnTheMove(true, drivetrain);

        goalAngle = latestShotData.getAngle();
        goalTheta = latestShotData.getTheta();
        goalVelocity = latestShotData.getVelocity();

    }

    // Class for shotdata
    public static class ShotData {

        private Angle angle;
        private AngularVelocity velocity;
        private Angle theta;

        public ShotData(Angle angle, AngularVelocity velocity, Angle theta) {
            this.angle = angle;
            this.velocity = velocity;
            this.theta = theta;
        }

        public Angle getAngle() {
            return angle;
        }

        public AngularVelocity getVelocity() {
            return velocity;
        }

        public Angle getTheta() {
            return theta;
        }

        public void setAngle(Angle angle) {
            this.angle = angle;
        }

        public void setVelocity(AngularVelocity velocity) {
            this.velocity = velocity;
        }

        public void setTheta(Angle theta) {
            this.theta = theta;
        }
    }

    Angle theta = Units.Degrees.of(0);
    Angle angle = Units.Degrees.of(7);
    AngularVelocity velocity = Units.RotationsPerSecond.of(20);
    ShotData placeHolder = new ShotData(angle, velocity, theta);

    @Log
    public ShotData getLatestShotData() {
        return latestShotData;

        // Placeholder so the robot doesnt crash when we run stuff.
        // return placeHolder;

    }

    /**
     * 
     * @param sotm       boolean for if shoot on the move is enabled
     * @param drivetrain drivetrain subsystem
     * @param shooter    shooter subsystem
     * @param pivot      pivot subsystem
     * @return Commands.parallel setings shooter, and pivot angle/velocity
     *         drivetrain controlledRotate
     */
    public ShotData shootOnTheMove(boolean sotm, Drivetrain drivetrain) {
        // Get drivetrain info
        Pose2d robotPosition = drivetrain.drivetrain.getPose();
        ChassisSpeeds currentSpeeds = drivetrain.drivetrain.getFieldRelativeSpeeds();

        // Prepares needed positions/variables for the calculations

        Distance xGoal = Units.Meters.of(XGOAL.in(Units.Meters));
        Distance yGoal = Units.Meters.of(YGOAL.in(Units.Meters));
        Distance zGoal = Units.Meters.of(ZGOAL.in(Units.Meters));

        // If on red flip goalPosition to other side
        if (DriverStation.getAlliance()
                .map(a -> a == Alliance.Red)
                .orElse(false)) {
            xGoal = Units.Meters
                    .of(frc.robot.Constants.FIELD_CONSTANTS.FIELD_LENGTH.in(Units.Meters) - xGoal.in(Units.Meters));
        }

        Translation2d robotVelocity = new Translation2d(currentSpeeds.vxMetersPerSecond,
                currentSpeeds.vyMetersPerSecond);
        Translation2d goalPosition = new Translation2d(xGoal.in(Units.Meters), yGoal.in(Units.Meters));
        Distance goalHeight = zGoal;

        // Send everything needed to the calculator and get the requested pose back
        ShotData shotCalculations = calculateShot(robotPosition, robotVelocity, goalPosition, goalHeight, sotm);

        return (shotCalculations);
    }

    /**
     * Does all of the calculations and returns the pose that will make the shot.
     * 
     * @param robotPosition  Translation2d
     * @param robotVelocity  Translation2d
     * @param goalPosition   Translation2d
     * @param goalHeight     Distance of height goal
     * @param shootOnTheMove boolean
     * @return object list of values needed
     *         Shooter Angle, Shooter Velocity, Drivetrain Theta
     */
    public ShotData calculateShot(Pose2d robotPosition, Translation2d robotVelocity,
            Translation2d goalPosition, Distance goalHeight, boolean shootOnTheMove) {
        // Does all computation for calculating shot from start to finish

        // Makes targetPosition exist as a variable
        Translation2d targetPosition;
        goalHeight = goalHeight.minus(SHOOTERZ_OFFSET);

        // if sotm is enabled adjusts targetPosition based on the speed of the robot
        // If sotm is disabled, it doesn't adjust its position (cannot make shots while
        // moving)
        if (shootOnTheMove) {
            targetPosition = calculateTargetPosition(robotPosition, goalPosition, robotVelocity, goalHeight,
                    ITERATION_MAX);
        } else {
            targetPosition = goalPosition;
        }

        // The ball's arc will begin from the output of the shooter in the calculations,
        // so we want to make sure the target position is relative to the shooter rather
        // than the robot.

        // Create shift for shooter offset
        Translation2d shooterOffset = new Translation2d(
                SHOOTERX_OFFSET.in(Units.Meters),
                SHOOTERY_OFFSET.in(Units.Meters));

        // Ground angle to the target
        Angle theta = computeTheta(targetPosition, robotPosition);

        // Adjust the target by the shooter position, assuming the robot is already
        // aimed at it
        Translation2d rotatedOffset = shooterOffset.rotateBy(Rotation2d.fromRadians(theta.in(Units.Radians)));
        Translation2d shooterPosition = robotPosition.getTranslation().plus(rotatedOffset);

        targetPosition = targetPosition.minus(rotatedOffset);

        // Calculates what to give the robot
        Distance targetDistance = distanceTargetPosition(targetPosition, shooterPosition);

        Angle newAngle = computeAngle(targetDistance);

        // Time isn't nessacarily needed, but it helps to calculate the velocity needed
        Time time = computeTime(targetDistance, goalHeight, newAngle);

        AngularVelocity newVelocity = computeVelocity(targetDistance, newAngle, time);

        // convert actual shoot angle to motor angle to account for linkage
        newAngle = pivot.convertLaunchToMotor(newAngle);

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
    @SuppressWarnings("unused")
    public Translation2d calculateTargetPosition(Pose2d robotPosition, Translation2d goalPosition,
            Translation2d robotVelocity, Distance goalHeight, int iterations) // number of loops
    {
        // It's hard to find the adjusted target position, since the position you need
        // to
        // aim for and the speed you launch it at both change on eachother.

        // An iteration that repeatedly calculates the time the ball will spend in the
        // air
        // and then adjusts the target position by the distance the robot will travel in
        // that time will almost always converge quickly to the correct position to aim
        // for.

        // Initialize adjusted goal
        Translation2d adjustedGoal = goalPosition;

        for (int i = 0; i < iterations; i++) {
            Translation2d oldAdjustedGoal = adjustedGoal;

            // Distance from robot to the adjusted goal
            double d = robotPosition.getTranslation().getDistance(adjustedGoal) - SHOOTERX_OFFSET.in(Units.Meters);
            Distance dMeters = Units.Meters.of(d);

            // Angle based on distance
            double a = Math.PI / 2 - d / 10.0;
            Angle angle = Units.Radians.of(a);

            // Compute flight time
            Time time = computeTime(dMeters, goalHeight, angle);
            double t = time.in(Units.Seconds);

            // Adjusts for how much the robot will move in the time that the ball is in the
            // air
            // aka the extra distance the ball will travel due to the robot's speed
            Translation2d shift = robotVelocity.times(t);
            adjustedGoal = goalPosition.minus(shift);

            // Difference between old and new adjusted goals
            double delta = oldAdjustedGoal.getDistance(adjustedGoal);

            // If difference is less than 0.02 meters, it must have finished converging and
            // can return
            if (delta < 0.02) {
                return adjustedGoal;
            } else {
                return oldAdjustedGoal;
            }

        }
        // in theory the code never gets here but it has to be here to compile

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
        LinearAcceleration gravity = Units.MetersPerSecondPerSecond.of(9.80665);

        // Height is 60 inches, value in meters
        double h = goalHeight.in(Units.Meters); // height of goal
        double d = goalDistance.in(Units.Meters); // distance from goal
        double a = newAngle.in(Units.Radians); // calculated launch angle
        double g = gravity.in(Units.MetersPerSecondPerSecond); // gravity

        // This equation calculates how long the shot will ideally take-
        // It's not nessacary for this to be separate from the angular velocity
        // calculation because this is just part of it.
        double t = Math.sqrt((d * Math.tan(a) - h) / g);

        Time time = Units.Seconds.of(t);

        return time;
    }

    /**
     * Computes Angle of shooter
     * 
     * @param targetDistance Distance of robot to target
     * @return Angle of shooter
     */
    public Angle computeAngle(Distance targetDistance) {
        double d = targetDistance.in(Units.Meters);

        // This is an arbitrary model- models the launch angle linearly to the distance
        // Can be changed in the future
        double a = Math.PI / 2 - d / 10;

        Angle newAngle = Units.Radians.of(a);

        return newAngle;
    }

    /**
     * Computes AngularVelocity of shooter
     * 
     * @param targetDistance distance of robot to target
     * @param newAngle       calculated angle of shooter
     * @return AngularVelocity of shooter
     */
    public AngularVelocity computeVelocity(Distance targetDistance, Angle newAngle, Time time) {
        double d = targetDistance.in(Units.Meters);
        double a = newAngle.in(Units.Radians);
        double t = time.in(Units.Seconds);

        // This equations calculates what ideal velocity we need to shoot at
        double v = (d * (1.0 / Math.cos(a))) / t;
        v = v / WHEEL_RADIUS.in(Units.Meters);
        AngularVelocity newVelocity = Units.RadiansPerSecond.of(v);

        return newVelocity;
    }

    /**
     * 
     * @param targetPosition Target goal position
     * @param robotPosition  Robot position
     * @return Angle robot should turn
     */
    public Angle computeTheta(Translation2d targetPosition, Pose2d robotPosition) {
        // These aren't differentials, they are the difference in x and y
        // Calculates the angle on the field from the robot to the target
        double dx = Math.abs(targetPosition.getX() - robotPosition.getX());
        double dy = Math.abs(targetPosition.getY() - robotPosition.getY());

        return Units.Radians.of(Math.atan2(dy, dx));

    }

    /**
     * 
     * @param targetPosition Translation 2d of target position
     * @param robotPosition  Translation 2d of robot
     * @return distance from the 2 positions as Distance
     */
    public Distance distanceTargetPosition(Translation2d targetPosition, Translation2d shooterPosition) {
        // Does the same thing as computeTheta but for the distance from shooter to goal
        double dx = Math.abs(targetPosition.getX() - shooterPosition.getX());
        double dy = Math.abs(targetPosition.getY() - shooterPosition.getY());

        double distanceTargetPosition = Math.hypot(dx, dy);

        return Units.Meters.of(distanceTargetPosition);
    }

    public Angle angleTargetPosition() {
        Pose2d robotPosition = drivetrain.drivetrain.getPose();
        Translation2d targetPosition = new Translation2d(XGOAL, YGOAL);

        double dx = targetPosition.getX() - robotPosition.getX();
        double dy = targetPosition.getY() - robotPosition.getY();

        double deltaD = Math.atan2(dy, dx) + Math.PI;
        System.out.println(deltaD);

        return Units.Radians.of(deltaD);
    }

    public Distance distanceTargetPosition() {
        Pose2d robotPosition = drivetrain.drivetrain.getPose();
        Translation2d targetPosition = new Translation2d(XGOAL, YGOAL);

        double dx = Math.abs(targetPosition.getX() - robotPosition.getX());
        double dy = Math.abs(targetPosition.getY() - robotPosition.getY());

        double deltaD = Math.hypot(dy, dx);
        Distance DistanceTargetPosition = Units.Meters.of(deltaD);

        return DistanceTargetPosition;
    }

    public Angle alignTrenchAngle(Drivetrain drivetrain) {
        double robotAngle = drivetrain.drivetrain.getRawYaw().in(Units.Degrees);

        double distTo0 = Math.abs(robotAngle - 0.0);
        double distTo180 = Math.abs(robotAngle - 180.0);

        System.out.println(distTo0);
        System.out.println(distTo180);

        if (distTo0 <= distTo180) {
            return Units.Degrees.of(0.0);
        } else {
            return Units.Degrees.of(180.0);
        }
    }

}
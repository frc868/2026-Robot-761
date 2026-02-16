
    package frc.robot.subsystems;

    import com.techhounds.houndutil.houndlog.annotations.Log;
    import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

    import edu.wpi.first.math.geometry.Pose2d;
    import edu.wpi.first.math.geometry.Rotation2d;
    import edu.wpi.first.math.geometry.Translation2d;
    import edu.wpi.first.math.kinematics.ChassisSpeeds;
    import edu.wpi.first.units.Units;
    import edu.wpi.first.units.measure.Angle;
    import edu.wpi.first.units.measure.AngularVelocity;
    import edu.wpi.first.units.measure.Distance;
    import edu.wpi.first.units.measure.LinearAcceleration;
    import edu.wpi.first.units.measure.Time;
    import edu.wpi.first.wpilibj2.command.SubsystemBase;

    import static frc.robot.subsystems.ShotCalculator.Constants.*;

    // @SuppressWarnings("unused")

    @LoggedObject
    public class ShotCalculator extends SubsystemBase {
        public final class Constants {

            public static final Distance XGOAL = Units.Inches.of(182.11);
            public static final Distance YGOAL = Units.Inches.of(317.69 / 2);
            public static final Distance ZGOAL = Units.Inches.of(72);

            public static final int ITERATION_MAX = 5;

            public static final Distance FIELD_LENGTH = Units.Inches.of(651.22);
            // 16.953 inches z translation
            // .4375 inches y translation
            // 7.9013 inches x translation
            public static final Distance SHOOTERX_OFFSET = Units.Inches.of(7.9013);
            public static final Distance SHOOTERY_OFFSET = Units.Inches.of(.4375);
            public static final Distance SHOOTERZ_OFFSET = Units.Inches.of(16.953);
            public static final Distance WHEEL_RADIUS = Units.Inches.of(1.5);
        }

        private final Drivetrain drivetrain;
        private final Pivot pivot;
        private final Shooter shooter;

        public ShotCalculator(Drivetrain drivetrain, Pivot pivot, Shooter shooter) {
            this.drivetrain = drivetrain;
            this.pivot = pivot;
            this.shooter = shooter;
        }

        @Log
        public ShotData latestShotData;

        @Override
        public void periodic() {

            latestShotData = shootOnTheMove(true, drivetrain, shooter, pivot);

        }

        public static record ShotData(
                Angle angle,
                AngularVelocity velocity,
                Angle theta) {
        }

        public ShotData getLatestShotData() {
            return latestShotData;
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
        public ShotData shootOnTheMove(boolean sotm, Drivetrain drivetrain, Shooter shooter, Pivot pivot) {
            Pose2d robotPosition = drivetrain.drivetrain.getPose();
            ChassisSpeeds currentSpeeds = drivetrain.drivetrain.getFieldRelativeSpeeds();

            // Accounts for if goalPosition has to be reflected to other side of field
            // Pose3d goalPose3d = new Pose3d(
            // XGOAL.in(Units.Meters),
            // YGOAL.in(Units.Meters),
            // ZGOAL.in(Units.Meters),
            // new Rotation3d());

            // if (DriverStation.getAlliance().get() == Alliance.Red) {
            // // If alliance is red, flip goal posiiton
            // Reflector.reflectPose3d(goalPose3d, FIELD_LENGTH.in(Units.Meters));
            // }

            // Below is redundant but is cleaner imo

            Distance xGoal = Units.Meters.of(XGOAL.in(Units.Meters));
            Distance yGoal = Units.Meters.of(YGOAL.in(Units.Meters));
            Distance zGoal = Units.Meters.of(ZGOAL.in(Units.Meters));

            Translation2d robotVelocity = new Translation2d(currentSpeeds.vxMetersPerSecond,
                    currentSpeeds.vyMetersPerSecond);
            Translation2d goalPosition = new Translation2d(xGoal.in(Units.Meters), yGoal.in(Units.Meters));
            Distance goalHeight = zGoal;

            ShotData shotCalculations = calculateShot(robotPosition, robotVelocity, goalPosition, goalHeight, sotm);

            return (shotCalculations);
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
        public ShotData calculateShot(Pose2d robotPosition, Translation2d robotVelocity,
                Translation2d goalPosition, Distance goalHeight, boolean shootOnTheMove) {
            // Makes targetPosition exist as a variable
            Translation2d targetPosition;

            // if sotm is enabled adjusts targetPosition
            // If sotm is disabled, it doesn't adjust goal position
            if (shootOnTheMove) {
                targetPosition = calculateTargetPosition(goalPosition, robotPosition, robotVelocity, goalHeight,
                        ITERATION_MAX);
            } else {
                targetPosition = goalPosition;
            }

            Angle theta = computeTheta(targetPosition, robotPosition);

            Translation2d shooterOffset = new Translation2d(
                    SHOOTERX_OFFSET.in(Units.Meters),
                    SHOOTERY_OFFSET.in(Units.Meters));

            Translation2d rotatedOffset = shooterOffset.rotateBy(robotPosition.getRotation());

            targetPosition = targetPosition.minus(rotatedOffset);

            goalHeight = goalHeight.minus(SHOOTERZ_OFFSET);
            
            Translation2d shooterPosition = robotPosition.getTranslation()
                    .plus(shooterOffset.rotateBy(robotPosition.getRotation()));

            Distance targetDistance = distanceTargetPosition(targetPosition, shooterPosition);

            Angle newAngle = computeAngle(targetDistance);

            Time time = computeTime(targetDistance, goalHeight, newAngle);

            AngularVelocity newVelocity = computeVelocity(targetDistance, newAngle, time);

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
        public Translation2d calculateTargetPosition(Translation2d goalPosition, Pose2d robotPosition,
                Translation2d robotVelocity, Distance goalHeight, int iterations) // number of loops
        {
            // Initialize adjusted goal
            Translation2d adjustedGoal = goalPosition;

            for (int i = 0; i < iterations; i++) {
                Translation2d oldAdjustedGoal = adjustedGoal;

                // Distance from robot to the adjusted goal
                double d = robotPosition.getTranslation().getDistance(adjustedGoal);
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

                // Difference between old and new adjusted goals
                double delta = oldAdjustedGoal.getDistance(adjustedGoal);

                // If difference is less than 0.02 meters, it returns
                if (delta < 0.02) {
                    return adjustedGoal;
                }

            }
            // If the code can't find an adjustedGoal under x interations, it returns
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
            double h = goalHeight.in(Units.Meters);// height of goal
            double d = goalDistance.in(Units.Meters); // distance from goal
            double a = newAngle.in(Units.Radians); // calculated launch angle
            double g = gravity.in(Units.MetersPerSecondPerSecond); // gravity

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
        public Distance distanceTargetPosition(Translation2d targetPosition, Translation2d shooterPosition) {
            double dx = targetPosition.getX() - shooterPosition.getX();
            double dy = targetPosition.getY() - shooterPosition.getY();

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

    }
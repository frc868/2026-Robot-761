package frc.robot;

import static edu.wpi.first.units.Units.Inches;

import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;

public class Constants {
    //147.67
    //14.300
    //5.8


    public static final class Controls {
        public static final double SLEW_RATE = 3.0; // TODO
        public static final double DEADBAND = 0.1; // TODO
        public static final double CURVE = 2.0; // TODO
        public static final double THETA_CURVE = 2.0; // TODO

    }

    public static class FIELD_CONSTANTS {
        public static final Distance FIELD_LENGTH = Units.Inches.of(651.22);
        public static final Distance FIELD_WIDTH = Units.Inches.of(317.69);

        public static final Pose3d RED_HUB_POSE = new Pose3d(Inches.of(469.11), Inches.of(158.84), Inches.of(72.0),
                new Rotation3d());
        public static final Pose3d BLUE_HUB_POSE = new Pose3d(Inches.of(182.11), Inches.of(158.84), Inches.of(72.0),
                new Rotation3d());
    }

    public static class SHOOT_POSITION_LEFT {
        public static final Translation2d SHOOT_XY = new Translation2d(Units.Meters.of(14.5),
                Units.Meters.of(1.9));
        public static final Rotation2d SHOOT_THETA = new Rotation2d(Units.Degrees.of(140));
        public static final Pose2d SHOOT_POS = new Pose2d(SHOOT_XY, SHOOT_THETA);
    }

    public static class SHOOT_POSITION_RIGHT {
        public static final Translation2d SHOOT_XY = new Translation2d(Units.Meters.of(14.3),
                Units.Meters.of(5.8));
        public static final Rotation2d SHOOT_THETA = new Rotation2d(Units.Degrees.of(-142.67));
        public static final Pose2d SHOOT_POS = new Pose2d(SHOOT_XY, SHOOT_THETA);
    }

    public static class CLIMB_LEFT_POSITION {
        public static final Translation2d CLIMB_XY = new Translation2d(Units.Meters.of(1.12750599999999),
                Units.Meters.of(4.62518125000001));
        public static final Rotation2d CLIMB_THETA = new Rotation2d(Units.Degrees.of(90));
        public static final Pose2d CLIMB_POS = new Pose2d(CLIMB_XY, CLIMB_THETA);
    }

    public static class CLIMB_RIGHT_POSITION {
        public static final Translation2d CLIMB_XY = new Translation2d(Units.Meters.of(1.51611484077951),
                Units.Meters.of(4.07273125000000));
        public static final Rotation2d CLIMB_THETA = new Rotation2d(Units.Degrees.of(90));
        public static final Pose2d CLIMB_POS = new Pose2d(CLIMB_XY, CLIMB_THETA);
    }

}

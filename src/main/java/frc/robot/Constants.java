package frc.robot;

import static edu.wpi.first.units.Units.Inches;


import com.techhounds.houndutil.houndauto.Reflector;
import com.techhounds.houndutil.houndlib.Utils;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;

public class Constants {
        // 147.67
        // 14.300
        // 5.8

        public static final class Controls {
                public static final double DRIVE_SLEW = 3.0;
                public static final double STEER_SLEW = 6.0;

                public static final double DEADBAND = 0.1;
                public static final double CURVE = 2.0;
                public static final double THETA_CURVE = 2.0;

        }

        public static class FIELD_CONSTANTS {
                public static final Distance FIELD_LENGTH = Units.Inches.of(651.22);
                public static final Distance FIELD_WIDTH = Units.Inches.of(317.69);

                public static final double FIELD_WIDTH_METERS = FIELD_CONSTANTS.FIELD_WIDTH.in(Units.Meters);
                public static final double FIELD_LENGTH_METERS = FIELD_CONSTANTS.FIELD_LENGTH.in(Units.Meters);

                public static final Pose3d RED_HUB_POSE = new Pose3d(Inches.of(469.11), Inches.of(158.84),
                                Inches.of(72.0),
                                new Rotation3d());
                public static final Pose3d BLUE_HUB_POSE = new Pose3d(Inches.of(182.11), Inches.of(158.84),
                                Inches.of(72.0),
                                new Rotation3d());
        }


        
        public static final Pose2d RED_RIGHT_BASE = new Pose2d(
                        Units.Meters.of(14.3),
                        Units.Meters.of(5.8),
                        new Rotation2d(Units.Degrees.of(-139.67)));

        public static final Pose2d RED_RIGHT = Utils.shouldFlipValueToRed()
                        ? RED_RIGHT_BASE
                        : Reflector.reflectPose2d(RED_RIGHT_BASE, FIELD_CONSTANTS.FIELD_LENGTH_METERS);

        public static final Pose2d RED_LEFT = Utils.shouldFlipValueToRed()
                        ? Reflector.reflectWidthPose2d(RED_RIGHT_BASE, FIELD_CONSTANTS.FIELD_WIDTH_METERS) // red left
                        : Reflector.reflectWidthPose2d(
                                        Reflector.reflectPose2d(RED_RIGHT_BASE, FIELD_CONSTANTS.FIELD_LENGTH_METERS),
                                        FIELD_CONSTANTS.FIELD_WIDTH_METERS); // blue left (mirror both)

        public static final Pose2d BLUE_RIGHT = new Pose2d(
                        Units.Meters.of(2.214),
                        Units.Meters.of(5.8),
                        new Rotation2d(Units.Degrees.of(-40.33)));

        public static final Pose2d BLUE_LEFT = new Pose2d(
                        Units.Meters.of(2.214),
                        Units.Meters.of(2.2692),
                        new Rotation2d(Units.Degrees.of(40.33)));

}

package frc.robot;

import static edu.wpi.first.units.Units.Inches;

import com.techhounds.houndutil.houndauto.Reflector;
import com.techhounds.houndutil.houndlib.Rectangle2d;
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
        public static final class Shooter_Offsets {

                public static final Distance SHOOTERX_OFFSET = Units.Inches.of(7.9013);
                public static final Distance SHOOTERY_OFFSET = Units.Inches.of(0.4375);
                public static final Distance SHOOTERZ_OFFSET = Units.Inches.of(16.953);
        }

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
                public static final Pose3d HUB_POSE = Utils.shouldFlipValueToRed()
                                ? RED_HUB_POSE
                                : BLUE_HUB_POSE;
        }
                public static final Pose2d AUTO_LEFT_SETPOS = new Pose2d(
                        Units.Meters.of(1.79 ),
                        Units.Meters.of(5.15),
                        new Rotation2d(Units.Degrees.of(-20.77)));


        private static Pose2d flipX(Pose2d pose) {
                return new Pose2d(
                                FIELD_CONSTANTS.FIELD_LENGTH_METERS - pose.getX(),
                                pose.getY(),
                                pose.getRotation().rotateBy(Rotation2d.fromDegrees(180)));
        }

        private static Pose2d flipY(Pose2d pose) {
                return new Pose2d(
                                pose.getX(),
                                FIELD_CONSTANTS.FIELD_WIDTH_METERS - pose.getY(),
                                pose.getRotation().unaryMinus());
        }


        // ---- TRENCH CONSTANTS (HARDCODED) ----
        // Assumes FIELD_LENGTH = 16.54175 m
        // Assumes FIELD_WIDTH = 8.0137 m

        // ---- TRENCH CONSTANTS (HARDCODED + EXPANDED INSIDE) ----
        // Expansion: 0.25 m toward field interior

        // RED RIGHT TRENCH
        public static final Rectangle2d RED_RIGHT_TRENCH = new Rectangle2d(
                        new Pose2d(13.0815, 8.0196, Rotation2d.kZero), // top-left stays same
                        new Pose2d(10.8108 - 0.25, 6.7849 - 0.25, Rotation2d.kZero) // bottom-right expanded toward
                                                                                    // inside
        );

        // RED LEFT TRENCH (mirror across Y)
        public static final Rectangle2d RED_LEFT_TRENCH = new Rectangle2d(
                        new Pose2d(13.0815, 1.2288 + 0.25, Rotation2d.kZero), // top-left Y expanded toward center
                        new Pose2d(10.8108 - 0.25, 0.0, Rotation2d.kZero) // bottom-right X expanded, Y stays
        );

        // BLUE RIGHT TRENCH (mirror across X)
        public static final Rectangle2d BLUE_RIGHT_TRENCH = new Rectangle2d(
                        new Pose2d(5.73095 + 0.25, 8.0196, Rotation2d.kZero), // top-left X expanded toward center
                        new Pose2d(3.46025, 6.7849 - 0.25, Rotation2d.kZero) // bottom-right Y expanded toward center
        );

        // BLUE LEFT TRENCH (mirror both X + Y)
        public static final Rectangle2d BLUE_LEFT_TRENCH = new Rectangle2d(
                        new Pose2d(5.73095 + 0.25, 1.2288 + 0.25, Rotation2d.kZero), // top-left X/Y expanded inside
                        new Pose2d(3.46025, 0.0, Rotation2d.kZero) // bottom-right stays
        );
        public static final Pose2d RED_RIGHT_BASE = new Pose2d(
                        Units.Meters.of(14.3),
                        Units.Meters.of(5.8),
                        new Rotation2d(Units.Degrees.of(-139.67)));
        

        //STATIC SHOOT POSITIONS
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

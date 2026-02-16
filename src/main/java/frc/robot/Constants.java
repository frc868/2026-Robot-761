package frc.robot;

import java.util.Queue;

import com.techhounds.houndutil.houndlog.loggers.MetadataLogger.MetadataRecord;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;

public class Constants {
    public static final Distance FIELD_LENGTH = Units.Inches.of(651.22);

    public static class CLIMB_POSITION {
        public static final Translation2d CLIMB_XY = new Translation2d(Units.Inches.of(0), Units.Inches.of(0));
        public static final Rotation2d CLIMB_THETA = new Rotation2d(Units.Degrees.of(0));
        public static final Pose2d CLIMB_POS = new Pose2d(CLIMB_XY, CLIMB_THETA);
    }

    public class FieldConstants {

    }

}

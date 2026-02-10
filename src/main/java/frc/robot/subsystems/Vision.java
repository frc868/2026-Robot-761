package frc.robot.subsystems;

import java.util.function.Supplier;

import com.techhounds.houndutil.houndlib.subsystems.BaseVision;

import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.simulation.VisionSystemSim;

import com.techhounds.houndutil.houndlib.AprilTagPhotonCamera;
import com.techhounds.houndutil.houndlib.AprilTagPhotonCamera.PhotonCameraConstants;
import com.techhounds.houndutil.houndlib.TriConsumer;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;

import static frc.robot.subsystems.Vision.Constants.*;

@LoggedObject
public class Vision extends SubsystemBase implements BaseVision {
    public static final class Constants {
        public static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(0.5, 0.5, Double.MAX_VALUE);
        public static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(0.1, 0.1, Double.MAX_VALUE);
        public static final Matrix<N3, N1> MULTI_TAG_TELEOP_STD_DEVS = VecBuilder.fill(0.01, 0.01, Double.MAX_VALUE);
        // TODO
        public static final Matrix<N3, N1> SINGLE_TAG_PRECISE_STD_DEVS = VecBuilder.fill(0.05, 0.05, Double.MAX_VALUE);

        public static final PhotonCameraConstants CAMERA_CONSTANTS = new PhotonCameraConstants();
        static {
            CAMERA_CONSTANTS.WIDTH = 0;
            CAMERA_CONSTANTS.HEIGHT = 0;
            CAMERA_CONSTANTS.FOV = 0;
            CAMERA_CONSTANTS.FPS = 30;
            CAMERA_CONSTANTS.AVG_LATENCY = 30;
            CAMERA_CONSTANTS.STDDEV_LATENCY = 15;
        }

        public static final Transform3d[] ROBOT_TO_CAMS = new Transform3d[] {
                // SHOOTER CAMERA
                new Transform3d(
                        new Translation3d(
                                0,
                                0,
                                0),
                        new Rotation3d(0, Units.degreesToRadians(0),
                                Units.degreesToRadians(0))),

                // CLIMBER CAMERA
                new Transform3d(
                        new Translation3d(
                                0,
                                0,
                                0),
                        new Rotation3d(0, Units.degreesToRadians(0),
                                Units.degreesToRadians(0))),
                // INTAKE CAMERA
                new Transform3d(
                        new Translation3d(
                                0,
                                0,
                                0),
                        new Rotation3d(0, Units.degreesToRadians(0),
                                Units.degreesToRadians(0))),
        };
    }

    private final VisionSystemSim visionSim = new VisionSystemSim("main");
    private AprilTagFieldLayout tagLayout;

    @Log(groups = "cameras")
    private final AprilTagPhotonCamera houndeye01;
    @Log(groups = "cameras")
    private final AprilTagPhotonCamera houndeye02;
    @Log(groups = "cameras")
    private final AprilTagPhotonCamera houndeye03;

    private final AprilTagPhotonCamera[] cameras;

    public Vision() {
        try {
            tagLayout = new AprilTagFieldLayout((RobotBase.isReal() ? "/home/lvuser/deploy/" : "src/main/deploy/")
                    + "2026-rebuilt-welded-blue.json");
        } catch (IOException e) {
            e.printStackTrace();
            tagLayout = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
        }

        houndeye01 = new AprilTagPhotonCamera("FrontLeft",
                ROBOT_TO_CAMS[0], CAMERA_CONSTANTS, 0.2, 0.1, tagLayout);

        houndeye02 = new AprilTagPhotonCamera("FrontRight",
                ROBOT_TO_CAMS[1], CAMERA_CONSTANTS, 0.2, 0.1, tagLayout);
        houndeye03 = new AprilTagPhotonCamera("FrontRight",
                ROBOT_TO_CAMS[2], CAMERA_CONSTANTS, 0.2, 0.1, tagLayout);
        cameras = new AprilTagPhotonCamera[] { houndeye01, houndeye02, houndeye03 };

        if (RobotBase.isSimulation()) {
            visionSim.addAprilTags(tagLayout);
            for (AprilTagPhotonCamera camera : cameras) {
                visionSim.addCamera(camera.getSim(), camera.getRobotToCam());
            }
        }
    }


    @Override
    public Pose3d[] getCameraPoses() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getCameraPoses'");
    }

    @Override
    public Pose3d[] getAprilTagPoses() {
        List<Pose3d> poses = new ArrayList<Pose3d>();
        for (AprilTag tag : tagLayout.getTags()) {
            poses.add(tag.pose);
        }
        Pose3d[] poseArray = new Pose3d[poses.size()];
        return poses.toArray(poseArray);
    }

    @Override
    public void setPoseEstimator(SwerveDrivePoseEstimator poseEstimator) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setPoseEstimator'");
    }

    @Override
    public void setSimPoseSupplier(Supplier<Pose2d> simPoseSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setSimPoseSupplier'");
    }

    @Override
    public void updateVisionEstimates() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'updateVisionEstimates'");
    }

    @Override
    public void setVisionMeasurementConsumer(TriConsumer<Pose2d, Double, Matrix<N3, N1>> visionMeasurementConsumer) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setVisionMeasurementConsumer'");
    }

    @Override
    public void setPreciseVisionMeasurementConsumer(
            TriConsumer<Pose2d, Double, Matrix<N3, N1>> preciseVisionMeasurementConsumer) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setPreciseVisionMeasurementConsumer'");
    }

    @Override
    public void setChassisSpeedsSupplier(Supplier<ChassisSpeeds> chassisSpeedsSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setChassisSpeedsSupplier'");
    }

    @Override
    public void setHeadingSupplier(Supplier<Rotation2d> headingSupplier) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'setHeadingSupplier'");
    }

    @Override
    public Pose3d[] getEstimatedRobotPoses() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getEstimatedRobotPoses'");
    }

    @Override
    public Pose3d[] getEstimatedPreciseRobotPoses() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getEstimatedPreciseRobotPoses'");
    }

    @Override
    public Pose3d[] getLastUsedRobotPoses() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getLastUsedRobotPoses'");
    }

    @Override
    public Pose3d[] getLastUsedPreciseRobotPoses() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getLastUsedPreciseRobotPoses'");
    }

    @Override
    public Pose3d[] getDetectedAprilTags() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getDetectedAprilTags'");
    }

}

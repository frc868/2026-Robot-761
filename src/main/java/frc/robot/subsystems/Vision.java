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
        // Transformation are relative to the lens of the camera somewhere
        public static final Transform3d[] ROBOT_TO_CAMS = new Transform3d[] {
                // SHOOTER CAMERA
                new Transform3d(
                        new Translation3d(
                                0.29831607378421,
                                0.25935981674683,
                                0.38646940685886),
                        new Rotation3d(0, Units.degreesToRadians(15),
                                Units.degreesToRadians(65))),

                // CLIMBER CAMERA
                new Transform3d(
                        new Translation3d(
                                0.27205981674684,
                                0.29514107378420,
                                0.21184440685885),
                        new Rotation3d(0, Units.degreesToRadians(15),
                                Units.degreesToRadians(205))),
                // INTAKE CAMERA
                new Transform3d(
                        new Translation3d(
                                0.04331500000000,
                                0,
                                0.40005000000000),
                        new Rotation3d(0, Units.degreesToRadians(0),
                                Units.degreesToRadians(270))),
        };
    }

    /**
     * The pose estimator to receive the latest robot position from (used for
     * logging and the "closest to last pose" strategy).
     */
    private SwerveDrivePoseEstimator poseEstimator = null;
    /**
     * The consumer for vision measurements, taking in the pose, the timestamp, and
     * the standard deviations.
     */
    private TriConsumer<Pose2d, Double, Matrix<N3, N1>> visionMeasurementConsumer = null;
    /**
     * The consumer for vision measurements, taking in the pose, the timestamp, and
     * the standard deviations.
     */
    private TriConsumer<Pose2d, Double, Matrix<N3, N1>> preciseVisionMeasurementConsumer = null;
    /**
     * Supplier for drivetrain chassis speeds, used to disable pose estimation when
     * moving too quickly.
     */
    private Supplier<ChassisSpeeds> chassisSpeedsSupplier = null;
    /**
     * Pose supplier for a ground source of truth pose via odometry, for simulation.
     */
    private Supplier<Pose2d> simPoseSupplier = null;

    private Supplier<Rotation2d> headingSupplier = null;
    /** A simulation of the vision system. */
    private final VisionSystemSim visionSim = new VisionSystemSim("main");
    private AprilTagFieldLayout tagLayout;

    @Log(groups = "cameras")
    private final AprilTagPhotonCamera houndeye01;
    @Log(groups = "cameras")
    private final AprilTagPhotonCamera houndeye02;
    @Log(groups = "cameras")
    private final AprilTagPhotonCamera houndeye03;

    private final AprilTagPhotonCamera[] cameras;

    private final Pose3d[] latestUsedPoses = new Pose3d[] { Pose3d.kZero, Pose3d.kZero };
    private final Pose3d[] latestUsedTrigPoses = new Pose3d[] { Pose3d.kZero, Pose3d.kZero };

    public Vision() {
        try {
            tagLayout = new AprilTagFieldLayout((RobotBase.isReal() ? "/home/lvuser/deploy/" : "src/main/deploy/")
                    + "2026-rebuilt-welded-blue.json");
        } catch (IOException e) {
            e.printStackTrace();
            // TODO this is welded but possibly change before match at andymark field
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
        if (poseEstimator == null) {
            return new Pose3d[] { new Pose3d() };
        }
        List<Pose3d> poses = new ArrayList<Pose3d>();
        for (Transform3d transform : ROBOT_TO_CAMS) {
            poses.add(new Pose3d(poseEstimator.getEstimatedPosition()).plus(transform)
                    .plus(new Transform3d(0, 0, 0, new Rotation3d(0, 0, Math.PI))));
        }
        Pose3d[] poseArray = new Pose3d[poses.size()];
        return poses.toArray(poseArray);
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
        this.poseEstimator = poseEstimator;
    }

    @Override
    public void setSimPoseSupplier(Supplier<Pose2d> simPoseSupplier) {
        this.simPoseSupplier = simPoseSupplier;
    }

    /**
     * Updates vision estimates periodically.
     */
    @Override
    public void periodic() {
        updateVisionEstimates();
    }

    @Override
    public void updateVisionEstimates() {
        if (poseEstimator == null) {
            return;
        }

        Pose2d prevEstimatedRobotPose = poseEstimator.getEstimatedPosition();
        for (int i = 0; i < cameras.length; i++) {
            AprilTagPhotonCamera photonCamera = cameras[i];

            // HEADING
            photonCamera.addHeadingData(Timer.getFPGATimestamp(), headingSupplier.get());
            photonCamera.update(prevEstimatedRobotPose, SINGLE_TAG_STD_DEVS,
                    DriverStation.isAutonomous() ? MULTI_TAG_STD_DEVS : MULTI_TAG_TELEOP_STD_DEVS);

            List<Pair<EstimatedRobotPose, Matrix<N3, N1>>> robotPoses = photonCamera.getEstimatedRobotPoses();
            List<EstimatedRobotPose> trigPoses = photonCamera.getEstimatedTrigPoses();

            latestUsedPoses[i] = new Pose3d(-100, -100, -100, new Rotation3d());
            latestUsedTrigPoses[i] = new Pose3d(-100, -100, -100, new Rotation3d());

            // System.out.println(robotPoses.size());
            // System.out.println(trigPoses.size());

            for (Pair<EstimatedRobotPose, Matrix<N3, N1>> item : robotPoses) {
                EstimatedRobotPose estPose = item.getFirst();
                Matrix<N3, N1> stddevs = item.getSecond();

                latestUsedPoses[i] = estPose.estimatedPose;
                Pose2d pose = estPose.estimatedPose.toPose2d();

                double normSpeed = new Translation2d(chassisSpeedsSupplier.get().vxMetersPerSecond,
                        chassisSpeedsSupplier.get().vyMetersPerSecond).getNorm();
                if (normSpeed < 0.8 || !DriverStation.isAutonomous()) {
                    visionMeasurementConsumer.accept(pose, estPose.timestampSeconds, stddevs);
                }
            }

            for (EstimatedRobotPose trigPose : trigPoses) {
                Pose2d pose = trigPose.estimatedPose.toPose2d();
                latestUsedTrigPoses[i] = trigPose.estimatedPose;

                double normSpeed = new Translation2d(chassisSpeedsSupplier.get().vxMetersPerSecond,
                        chassisSpeedsSupplier.get().vyMetersPerSecond).getNorm();
                if (normSpeed < 2.0 || !DriverStation.isAutonomous()) {
                    preciseVisionMeasurementConsumer.accept(pose, trigPose.timestampSeconds,
                            SINGLE_TAG_PRECISE_STD_DEVS);
                }
            }
        }
    }

    @Override
    public void setVisionMeasurementConsumer(TriConsumer<Pose2d, Double, Matrix<N3, N1>> visionMeasurementConsumer) {
        this.visionMeasurementConsumer = visionMeasurementConsumer;
    }

    @Override
    public void setPreciseVisionMeasurementConsumer(
            TriConsumer<Pose2d, Double, Matrix<N3, N1>> preciseVisionMeasurementConsumer) {
        this.preciseVisionMeasurementConsumer = preciseVisionMeasurementConsumer;
    }

    @Override
    public void setChassisSpeedsSupplier(Supplier<ChassisSpeeds> chassisSpeedsSupplier) {
        this.chassisSpeedsSupplier = chassisSpeedsSupplier;
    }

    @Override
    public void setHeadingSupplier(Supplier<Rotation2d> headingSupplier) {
        this.headingSupplier = headingSupplier;
    }

    @Override
    public Pose3d[] getEstimatedRobotPoses() {
        return new Pose3d[] {
                houndeye01.getLoggedEstimatedRobotPose(),
                houndeye02.getLoggedEstimatedRobotPose(),
                houndeye03.getLoggedEstimatedRobotPose() };
    }

    @Override
    public Pose3d[] getEstimatedPreciseRobotPoses() {
        return new Pose3d[] {
                houndeye01.getLoggedEstimatedTrigRobotPose(),
                houndeye02.getLoggedEstimatedTrigRobotPose(),
                houndeye03.getLoggedEstimatedTrigRobotPose() };
    }

    @Override
    public Pose3d[] getLastUsedRobotPoses() {
        return new Pose3d[] {
                latestUsedPoses[0],
                latestUsedPoses[1],
                latestUsedPoses[2] };
    }

    @Override
    public Pose3d[] getLastUsedPreciseRobotPoses() {
        return new Pose3d[] {
                latestUsedTrigPoses[0],
                latestUsedTrigPoses[1],
                latestUsedTrigPoses[2] };
    }

    @Override
    public Pose3d[] getDetectedAprilTags() {
        Pose3d[][] detectedTags = {
                houndeye01.getLoggedDetectedAprilTags(),
                houndeye02.getLoggedDetectedAprilTags(),
                houndeye03.getLoggedDetectedAprilTags() };
        int totalSize = 0;
        for (Pose3d[] tags : detectedTags) {
            totalSize += tags.length;
        }
        Pose3d[] result = new Pose3d[totalSize];
        for (int i = 0; i < totalSize; i++) {
            result[i] = Pose3d.kZero;
        }

        int index = 0;
        for (Pose3d[] tags : detectedTags) {
            for (Pose3d tag : tags) {
                result[index++] = tag;
            }
        }

        return result;
    }

}

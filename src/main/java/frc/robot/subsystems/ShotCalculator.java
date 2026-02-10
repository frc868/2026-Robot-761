
package frc.robot.subsystems;

import com.techhounds.houndutil.houndlib.ChassisAccelerations;
import com.techhounds.houndutil.houndlib.ShootOnTheFlyCalculator;
import com.techhounds.houndutil.houndlib.ShootOnTheFlyCalculator.InterceptSolution;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.Tunable;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.FieldConstants;
import frc.robot.subsystems.Drivetrain;
import com.techhounds.houndutil.houndlib.swerve.KrakenSwerveDrive;

public class ShotCalculator extends SubsystemBase {

    private final Drivetrain drivetrain;

    // Numbers needed for shotCalculator
    @Log
    private Pose3d yawPose3d;
    @Log
    private double chassisSpeeds;
    @Log
    private Pose3d pose3d;
    @Log
    private double distanceToGoal;

    public ShotCalculator(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
    }

    public void calculateShot() {

    }

    public void targetPosition() {
        

        //parameters
        //Robot posiiton 2d
        //xy velocities
        //current angle of shooter
        //current velocity of shooter

        //returns xy spot on field
    }

    public void shooterValues() {

        //parameters
        //current velocity of shooter
        //current angle of shooter
        //targetPosition

        //returns angle of shooter in radians
        //returns velocity of shooter in rpm
    }



    public void rotationOfRobot() {
        //target the goal

        //parameters
        //targetGoal


        //math the xy and robot positinand draw a line to find the gyro angle required
        //Just turn to target position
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
package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.FieldObject2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.Util;
import frc.lib.subsystem.Periodic;
import frc.robot.subsystems.drive.DriveConstants;
import lombok.Getter;
import lombok.Setter;
import org.littletonrobotics.junction.AutoLogOutput;

import java.util.Optional;
import java.util.function.Supplier;

public class RobotState implements Periodic {
    @Getter
    private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(DriveConstants.moduleTranslations);
    private final SwerveDrivePoseEstimator poseEstimator = new SwerveDrivePoseEstimator(
            kinematics,
            new Rotation2d(),
            new SwerveModulePosition[]{
                    new SwerveModulePosition(),
                    new SwerveModulePosition(),
                    new SwerveModulePosition(),
                    new SwerveModulePosition()
            },
            new Pose2d()
    );

    private final Field2d field2d = new Field2d();

    @Setter
    private Optional<Pose2d> moveToGoal = Optional.empty();
    private final FieldObject2d moveToGoalObject = field2d.getObject("MoveTo");

    @Getter
    @Setter
    private ChassisSpeeds measuredChassisSpeedsRobotRelative = new ChassisSpeeds();
    @Getter
    @Setter
    private ChassisSpeeds measuredChassisSpeedsFieldRelative = new ChassisSpeeds();

    private static RobotState instance;

    public static synchronized RobotState get() {
        if (instance == null) {
            instance = new RobotState();
        }

        return instance;
    }

    private RobotState() {
        if (instance != null) {
            Util.error("Duplicate RobotState created");
        }
    }

    @Override
    public void periodicBeforeCommands() {
        // Reset field objects for drive controllers so they only show up if they are explicitly set
        moveToGoal = Optional.empty();
    }

    @Override
    public void periodicAfterCommands() {
        field2d.setRobotPose(getPose());
        moveToGoal.ifPresentOrElse(
                moveToGoalObject::setPose,
                moveToGoalObject::setPoses
        );
        SmartDashboard.putData("Field2d", field2d);
    }

    public void applyOdometryUpdate(
            double currentTimeSeconds,
            Rotation2d gyroAngle,
            SwerveModulePosition[] wheelPositions
    ) {
        poseEstimator.updateWithTime(currentTimeSeconds, gyroAngle, wheelPositions);
    }

    public void addVisionMeasurement(
            Pose2d visionRobotPoseMeters,
            double timestampSeconds,
            double linearStdDev,
            double angularStdDev
    ) {
        poseEstimator.addVisionMeasurement(visionRobotPoseMeters, timestampSeconds, VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev));
    }

    public Optional<Pose2d> getPoseAtTimestamp(double timestampSeconds) {
        return poseEstimator.sampleAt(timestampSeconds);
    }

    @AutoLogOutput(key = "RobotState/Pose")
    public Pose2d getPose() {
        return poseEstimator.getEstimatedPosition();
    }

    public Translation2d getTranslation() {
        return getPose().getTranslation();
    }

    public Rotation2d getRotation() {
        return getPose().getRotation();
    }

    public void setPose(Pose2d pose) {
        poseEstimator.resetPose(pose);
        if (BuildConstants.isSim) {
            SimManager.get().driveSimulation.setSimulationWorldPose(pose);
        }
    }

    public Command setPose(Supplier<Pose2d> pose) {
        return Commands
                .runOnce(() -> setPose(pose.get()))
                .ignoringDisable(true);
    }

    public Command resetRotation() {
        return setPose(() -> new Pose2d(getTranslation(), new Rotation2d()));
    }

    public boolean isAtPoseWithTolerance(Pose2d desiredPose, double linearToleranceMeters, double angularToleranceRad) {
        Transform2d relative = new Transform2d(desiredPose, getPose());
        return Math.abs(relative.getTranslation().getNorm()) < linearToleranceMeters
                && Math.abs(MathUtil.angleModulus(relative.getRotation().getRadians())) < angularToleranceRad;
    }
}

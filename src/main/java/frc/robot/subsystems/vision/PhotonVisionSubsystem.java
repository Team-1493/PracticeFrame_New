
package frc.robot.subsystems.vision;

import java.util.List;
import java.util.Optional;

import org.photonvision.PhotonCamera;
import org.photonvision.estimation.TargetModel;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.subsystems.CommandSwerveDrivetrain;

public class PhotonVisionSubsystem extends SubsystemBase {

    // ==========================================
    // CAMERAS
    // ==========================================

    private final PhotonCamera frontCamera = new PhotonCamera("a");
    private final PhotonCamera rearCamera = new PhotonCamera("b");

    private PhotonCameraSim frontCameraSim;

    private final CommandSwerveDrivetrain drivetrain;

    private double timestamp = 0;
    private double targetNum = 0;

    // ==========================================
    // APRILTAG SIMULATION
    // ==========================================

    public static final AprilTag oneTag = new AprilTag(
        1,
        new Pose3d(
            4.0,
            4.0,
            1.0,
            new Rotation3d(0.0, 0.0, Math.PI)
        )
    );

    public static final AprilTagFieldLayout kTagLayout =
        new AprilTagFieldLayout(List.of(oneTag), 16.54, 8.07);

    private final VisionSystemSim visionSim =
        new VisionSystemSim("main");

    private final TargetModel targetModel =
        TargetModel.kAprilTag36h11;

    public Transform3d ROBOT_TO_CAMERA =
        new Transform3d(
            new Translation3d(0, 0, 0),
            new Rotation3d(0, 0, 0)
        );

    // ==========================================
    // TARGET SELECTION
    // ==========================================

    public enum targetType {
        BEST,
        HIGHEST,
        LOWEST,
        AMBIGUITY,
        ID,
        AREA
    }

    // ==========================================
    // CONSTRUCTOR
    // ==========================================

    public PhotonVisionSubsystem(
        CommandSwerveDrivetrain m_drivetrain
    ) {

        drivetrain = m_drivetrain;

        // Camera simulation properties
        SimCameraProperties cameraProp =
            new SimCameraProperties();

        cameraProp.setCalibration(
            640,
            480,
            Rotation2d.fromDegrees(100)
        );

        cameraProp.setCalibError(0.0, 0.0);
        cameraProp.setFPS(60);
        cameraProp.setAvgLatencyMs(35);
        cameraProp.setLatencyStdDevMs(5);

        // Simulate front camera
        frontCameraSim =
            new PhotonCameraSim(frontCamera, cameraProp);

        visionSim.addCamera(
            frontCameraSim,
            ROBOT_TO_CAMERA
        );

        visionSim.addAprilTags(kTagLayout);

        frontCameraSim.enableRawStream(true);
        frontCameraSim.enableProcessedStream(true);
    }

    // ==========================================
    // FRONT CAMERA
    // ==========================================

    public Optional<PhotonTrackedTarget> getFrontTarget() {

        return getTarget(frontCamera, targetType.BEST, -1);
    }

    public boolean frontHasTarget() {

        return frontCamera.getLatestResult().hasTargets();
    }

    public int getFrontAprilTagID() {

        return getFrontTarget()
            .map(PhotonTrackedTarget::getFiducialId)
            .orElse(-1);
    }

    public double getFrontYaw() {

        return getFrontTarget()
            .map(PhotonTrackedTarget::getYaw)
            .orElse(0.0);
    }

    // ==========================================
    // REAR CAMERA
    // ==========================================

    public Optional<PhotonTrackedTarget> getRearTarget() {

        return getTarget(rearCamera, targetType.BEST, -1);
    }

    public boolean rearHasTarget() {

        return rearCamera.getLatestResult().hasTargets();
    }

    public int getRearAprilTagID() {

        return getRearTarget()
            .map(PhotonTrackedTarget::getFiducialId)
            .orElse(-1);
    }

    public double getRearYaw() {

        return getRearTarget()
            .map(PhotonTrackedTarget::getYaw)
            .orElse(0.0);
    }

    // ==========================================
    // GENERAL TARGET SELECTION
    // ==========================================

    public Optional<PhotonTrackedTarget> getTarget(
        PhotonCamera camera,
        targetType type
    ) {

        return getTarget(camera, type, -1);
    }

    public Optional<PhotonTrackedTarget> getTarget(
        PhotonCamera camera,
        targetType type,
        int id
    ) {

        PhotonPipelineResult result =
            camera.getLatestResult();

        SmartDashboard.putNumberArray(
            camera.getName() + "/Detected IDs",
            result.getTargets().stream()
                .mapToDouble(PhotonTrackedTarget::getFiducialId)
                .toArray()
        );

        if (!result.hasTargets()) {

            timestamp = 0;
            targetNum = 0;

            printTarget(null);
            return Optional.empty();
        }

        timestamp = result.getTimestampSeconds();
        targetNum = result.getTargets().size();

        List<PhotonTrackedTarget> targets =
            result.getTargets();

        PhotonTrackedTarget returnTarget = null;

        for (PhotonTrackedTarget target : targets) {

            if (type == targetType.ID) {

                if (target.getFiducialId() == id) {
                    printTarget(target);
                    return Optional.of(target);
                }

                continue;
            }

            if (returnTarget == null) {
                returnTarget = target;
                continue;
            }

            switch (type) {

                case BEST:
                    break;

                case HIGHEST:
                    if (target.getPitch() > returnTarget.getPitch()) {
                        returnTarget = target;
                    }
                    break;

                case LOWEST:
                    if (target.getPitch() < returnTarget.getPitch()) {
                        returnTarget = target;
                    }
                    break;

                case AMBIGUITY:
                    if (target.getPoseAmbiguity()
                        < returnTarget.getPoseAmbiguity()) {
                        returnTarget = target;
                    }
                    break;

                case AREA:
                    if (target.getArea() > returnTarget.getArea()) {
                        returnTarget = target;
                    }
                    break;

                default:
                    break;
            }
        }

        printTarget(returnTarget);

        return Optional.ofNullable(returnTarget);
    }

    // ==========================================
    // SMARTDASHBOARD
    // ==========================================

    public void printTarget(PhotonTrackedTarget target) {

        if (target != null) {

            SmartDashboard.putNumber(
                "Target ID",
                target.getFiducialId()
            );

            SmartDashboard.putNumber(
                "Target Pitch",
                target.getPitch()
            );

            SmartDashboard.putNumber(
                "Target Yaw",
                target.getYaw()
            );

            SmartDashboard.putNumber(
                "Target Area",
                target.getArea()
            );

            SmartDashboard.putNumber(
                "Target Pose Ambiguity",
                target.getPoseAmbiguity()
            );

        } else {

            SmartDashboard.putNumber("Target ID", -1);
            SmartDashboard.putNumber("Target Pitch", 999);
            SmartDashboard.putNumber("Target Yaw", 999);
            SmartDashboard.putNumber("Target Area", 999);
            SmartDashboard.putNumber("Target Pose Ambiguity", 999);
        }
    }

    // ==========================================
    // APRILTAG FIELD INFORMATION
    // ==========================================

    public double getTagAngle(int id) {

        double angle = kTagLayout.getTagPose(id)
            .map(pose -> pose.getRotation().getZ())
            .orElse(0.0);

        SmartDashboard.putNumber("Target rot", angle);

        return angle;
    }

    public double getTagHeight(int id) {

        return kTagLayout.getTagPose(id)
            .map(Pose3d::getZ)
            .orElse(0.0);
    }

    public double getTagX(int id) {

        double x = kTagLayout.getTagPose(id)
            .map(Pose3d::getX)
            .orElse(0.0);

        SmartDashboard.putNumber("Tag X", x);

        return x;
    }

    public double getTagY(int id) {

        double y = kTagLayout.getTagPose(id)
            .map(Pose3d::getY)
            .orElse(0.0);

        SmartDashboard.putNumber("Tag Y", y);

        return y;
    }

    // ==========================================
    // SIMULATION PERIODIC
    // ==========================================

    @Override
    public void simulationPeriodic() {

        if (drivetrain != null) {

            visionSim.update(
                drivetrain.getState().Pose
            );
        }
    }
}

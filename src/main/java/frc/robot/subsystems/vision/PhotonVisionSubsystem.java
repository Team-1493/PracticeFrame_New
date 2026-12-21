
package frc.robot.subsystems.vision;

import java.util.Comparator;
import java.util.List;
import java.util.Optional;


import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.estimation.TargetModel;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.ConstantValues;
import frc.robot.Robot;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class PhotonVisionSubsystem extends SubsystemBase {

    // ==========================================
    // CAMERAS
    // ==========================================

    private final PhotonCamera frontCamera = new PhotonCamera("OV9782_2");
    private final PhotonCamera rearCamera = new PhotonCamera("b");

    private PhotonCameraSim frontCameraSim;

    private final CommandSwerveDrivetrain drivetrain;

    private double timestamp = 0;
    private double targetNum = 0;
    
    private PhotonPoseEstimator pe;
    private Matrix<N3, N1> curStdDevs;
    private final EstimateConsumer estConsumer;

    // ==========================================
    // APRILTAG SIMULATION
    // ==========================================

    public static final AprilTag oneTag = new AprilTag(
        20,
        new Pose3d(
            4,
            4,
            Units.inchesToMeters(44),
            new Rotation3d(0.0, 0.0, Math.PI)));

    public static final AprilTag twoTag = new AprilTag(
        19,
        new Pose3d(
            4,4+Units.inchesToMeters(14),
            Units.inchesToMeters(44),
            new Rotation3d(0.0, 0.0, Math.PI)));            


    public static final AprilTagFieldLayout kTagLayout =
        new AprilTagFieldLayout(List.of(oneTag,twoTag), 16.54, 8.07);

    private final VisionSystemSim visionSim =
        new VisionSystemSim("main");

    private final TargetModel targetModel =
        TargetModel.kAprilTag36h11;

    public Transform3d ROBOT_TO_CAMERA =
        new Transform3d(
            new Translation3d(0, 0, 0),
            new Rotation3d(0, 0, 0)
        );
    public Transform3d REAR_TO_CAM = 
        new Transform3d(
            new Translation3d(-0.07, 0.14, 0.7652),
            new Rotation3d(0, Math.toRadians(-23), Math.PI)
        );
    public Transform3d FRONT_TO_CAN = 
        new Transform3d(
            new Translation3d(-0.17, 0.0, 0.7652),
            new Rotation3d(0, Math.toRadians(0), 0)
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
        CommandSwerveDrivetrain m_drivetrain,
        EstimateConsumer estConsumer
    ) {
        
        drivetrain = m_drivetrain;
        this.estConsumer = estConsumer;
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
        cameraProp.setAvgLatencyMs(100);
        cameraProp.setLatencyStdDevMs(5);

        // Simulate front camera
        frontCameraSim =
            new PhotonCameraSim(frontCamera, cameraProp,kTagLayout);

        visionSim.addCamera(
            frontCameraSim,
            FRONT_TO_CAN
        );

        visionSim.addAprilTags(kTagLayout);

        frontCameraSim.enableRawStream(true);
        frontCameraSim.enableProcessedStream(true);
        pe = new PhotonPoseEstimator(kTagLayout, FRONT_TO_CAN);
        pe.setFieldTags(kTagLayout);
        pe.setRobotToCameraTransform(FRONT_TO_CAN);
    
    }

    // ==========================================
    // FRONT CAMERA
    // ==========================================


    // ==========================================
// Timestamped front camera observation
// ==========================================

    public record FrontObservation(
        PhotonTrackedTarget target,
        double captureSeconds) {}

    private PhotonPipelineResult latestFrontFrame;
    private static final double MAX_FRAME_AGE_SECONDS = 0.20;

    public Optional<FrontObservation> getFrontObservation() {
        var frame = latestFrontFrame;
        if (frame == null || !frame.hasTargets()) return Optional.empty();
        return Optional.of(new FrontObservation(frame.getBestTarget(), frame.getTimestampSeconds()));
    }

    public int getLargestFrontTagID() {
        return largestTagID(latestFrontFrame, Timer.getFPGATimestamp());
    }

    static int largestTagID(PhotonPipelineResult frame, double now) {
        if (frame == null) return -1;
        double age = now - frame.getTimestampSeconds();
        if (!Double.isFinite(age) || age < 0 || age > MAX_FRAME_AGE_SECONDS) return -1;

        return frame.getTargets().stream()
            .filter(t -> t.getFiducialId() > 0 && Double.isFinite(t.getArea()) && t.getArea() > 0)
            .max(Comparator.comparingDouble(PhotonTrackedTarget::getArea))
            .map(PhotonTrackedTarget::getFiducialId)
            .orElse(-1);
    }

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
    private void updateEstimationStdDevs(
            Optional<EstimatedRobotPose> estimatedPose, List<PhotonTrackedTarget> targets){
        if (estimatedPose.isEmpty()) {
            curStdDevs = ConstantValues.LimelightConstants.kSingleTagStdDevs;
        } else {
            var estStdDevs = ConstantValues.LimelightConstants.kSingleTagStdDevs;
            int numTags = 0;
            double avgDist = 0;

            for (var tgt : targets) {
                var tagPose = pe.getFieldTags().getTagPose(tgt.getFiducialId());
                if (tagPose.isEmpty()) continue;
                numTags++;
                avgDist += 
                    tagPose.get()
                        .toPose2d()
                        .getTranslation()
                        .getDistance(
                            estimatedPose
                                .get()
                                .estimatedPose
                                .toPose2d()
                                .getTranslation());
            }
            if (numTags == 0) {
                curStdDevs = ConstantValues.LimelightConstants.kSingleTagStdDevs;
            } else {
                avgDist /= numTags;
                if (numTags > 1) estStdDevs = ConstantValues.LimelightConstants.kMultiTagStdDevs;
                if (numTags == 1 && avgDist > 3)
                    estStdDevs = 
                        VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
                else estStdDevs = estStdDevs.times(1 + (avgDist * avgDist / 30));
                curStdDevs = estStdDevs; 
            }

        }
    }
    public Matrix<N3, N1> getEstimationStdDevs() {
        return curStdDevs;
    }
    public void periodic() {
        Optional<EstimatedRobotPose> visionEst = Optional.empty();

        for (var result : frontCamera.getAllUnreadResults()) {

            // An empty frame must also replace the previous detections.
            latestFrontFrame = result;

            visionEst = pe.estimateCoprocMultiTagPose(result);
            if (visionEst.isEmpty()) {
                visionEst = pe.estimateLowestAmbiguityPose(result);
            }
            updateEstimationStdDevs(visionEst, result.getTargets());
            visionEst.ifPresent(
                est -> {
                    var estStdDevs = getEstimationStdDevs();
                    estConsumer.accept(
                        est.estimatedPose.toPose2d(), est.timestampSeconds, estStdDevs);

                Pose2d estPose2d = est.estimatedPose.toPose2d();  
                SmartDashboard.putNumber(
                    "Vision/PV Pose X",
                    estPose2d.getX()
                );

                SmartDashboard.putNumber(
                    "Vision/PV Pose Y",
                    estPose2d.getY()
                );

                SmartDashboard.putNumber(
                    "Vision/PV Pose Theta",
                    estPose2d.getRotation().getDegrees()
                );                

                SmartDashboard.putNumber(
                    "Vision/PV X Error",
                    estPose2d.getX() - drivetrain.getState().Pose.getX()
                );

                SmartDashboard.putNumber(
                    "Vision/PV X StdDev",
                    estStdDevs.get(0, 0)
                );

                SmartDashboard.putNumber(
                    "Vision/PV Rot StdDev",
                    estStdDevs.get(2, 0)
                );

                }
            

            
            );

            

        }
    }
 
    @Override
    public void simulationPeriodic() {
        if (drivetrain != null) {

            Pose2d groundTruth =
                drivetrain.getSimulatedGroundTruthPose();

            Pose2d estimatedPose =
                drivetrain.getState().Pose;

            // Simulate camera from independent robot position
            visionSim.update(groundTruth);

            // Diagnostic information
            SmartDashboard.putNumber(
                "Simulation/Ground Truth X",
                groundTruth.getX()
            );

            SmartDashboard.putNumber(
                "Simulation/Ground Truth Y",
                groundTruth.getY()
            );

            SmartDashboard.putNumber(
                "Simulation/Estimated X",
                estimatedPose.getX()
            );

            SmartDashboard.putNumber(
                "Simulation/Estimated Y",
                estimatedPose.getY()
            );

            SmartDashboard.putNumber(
                "Simulation/Pose Error Meters",
                groundTruth.getTranslation()
                    .getDistance(estimatedPose.getTranslation())
            );
        }
    }


    @FunctionalInterface
    public static interface EstimateConsumer {
        public void accept(Pose2d pose, double timestamp, Matrix<N3, N1> estimationStdDevs);
    }

    public Pose2d getTagPose(int index){
        for (AprilTag tags:kTagLayout.getTags()){
            if (tags.ID == index)
                return tags.pose.toPose2d();
            }
        return null;    
    }

}

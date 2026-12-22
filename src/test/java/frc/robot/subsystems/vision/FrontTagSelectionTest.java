package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

class FrontTagSelectionTest {
    private static PhotonTrackedTarget tag(int id, double area) {
        var target = new PhotonTrackedTarget();
        target.fiducialId = id;
        target.area = area;
        return target;
    }

    @Test
    void largestAprilTagWinsRegardlessOfPipelineOrder() {
        var frame = new PhotonPipelineResult();
        frame.targets.add(tag(20, 1));
        frame.targets.add(tag(-1, 9));
        frame.targets.add(tag(19, 5));
        assertEquals(19, PhotonVisionSubsystem.largestTagID(frame, frame.getTimestampSeconds() + 0.04));
    }

    @Test
    void noTargetForEmptyStaleOrFutureFrame() {
        var frame = new PhotonPipelineResult();
        double capture = frame.getTimestampSeconds();
        assertEquals(-1, PhotonVisionSubsystem.largestTagID(null, capture));
        assertEquals(-1, PhotonVisionSubsystem.largestTagID(frame, capture));
        frame.targets.add(tag(20, 2));
        assertEquals(-1, PhotonVisionSubsystem.largestTagID(frame, capture + 0.21));
        assertEquals(-1, PhotonVisionSubsystem.largestTagID(frame, capture - 0.01));
    }
}

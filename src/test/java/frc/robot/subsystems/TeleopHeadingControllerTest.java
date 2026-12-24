package frc.robot.subsystems;

import static edu.wpi.first.math.geometry.Rotation2d.*;
import static frc.robot.constants.HeadingControllerConstants.*;
import static frc.robot.subsystems.TeleopHeadingController.State.*;
import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest.FieldCentric;
import com.ctre.phoenix6.swerve.SwerveRequest.FieldCentricFacingAngle;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import com.ctre.phoenix6.swerve.SwerveRequest.TargetDirectionPerspectiveValue;

import edu.wpi.first.math.geometry.Rotation2d;

class TeleopHeadingControllerTest {
    private final TeleopHeadingController control = new TeleopHeadingController();

    private void assertDrive(double now, Rotation2d heading, double vx, double vy, double manualOmega) {
        var drive = assertInstanceOf(FieldCentric.class, control.driveRequest(now, heading, vx, vy, manualOmega));
        assertEquals(DriveRequestType.Velocity, drive.DriveRequestType);
        assertEquals(vx, drive.VelocityX);
        assertEquals(vy, drive.VelocityY);
        assertEquals(manualOmega, drive.RotationalRate);
    }

    private FieldCentricFacingAngle assertFacing(double now, Rotation2d heading, double vx, double vy,
                                                Rotation2d target) {
        var facing = assertInstanceOf(FieldCentricFacingAngle.class, control.driveRequest(now, heading, vx, vy, 0));
        assertEquals(DriveRequestType.Velocity, facing.DriveRequestType);
        assertEquals(ForwardPerspectiveValue.OperatorPerspective, facing.ForwardPerspective);
        assertEquals(TargetDirectionPerspectiveValue.BlueAlliance, facing.TargetDirectionPerspective);
        assertEquals(vx, facing.VelocityX);
        assertEquals(vy, facing.VelocityY);
        assertEquals(target, facing.TargetDirection);
        return facing;
    }

    @Test
    void idleBumpPreservesSnapTargetUntilTranslationResumes() {
        control.snapTo(kCCW_90deg, 1);
        assertFacing(1, kZero, 0, 0, kCCW_90deg);
        assertEquals(SNAPPING, control.getState());
        assertDrive(1 + SNAP_SECONDS, kCCW_90deg, 0, 0, 0);
        var bumped = fromDegrees(110);
        assertDrive(4, bumped, 0, 0, 0);
        assertEquals(IDLE, control.getState());
        assertEquals(kCCW_90deg, control.getTarget());
        assertFacing(5, bumped, 0, -1, kCCW_90deg);
        assertEquals(HOLDING, control.getState());
    }

    @Test
    void manualRotationCancelsSnapAndTracksInertiaUntilCoastEnds() {
        control.snapTo(kCCW_90deg, 0);
        assertFacing(0, kZero, 1, 0, kCCW_90deg);
        assertDrive(0.5, fromDegrees(30), 1, -1, -2);
        assertEquals(MANUAL, control.getState());
        assertEquals(0, control.snapRemaining(0.5));
        assertEquals(fromDegrees(30), control.getTarget());
        double coastEnd = 1 + COAST_SECONDS;
        assertDrive(1, fromDegrees(20), 1, 0, 0);
        assertEquals(COASTING, control.getState());
        assertDrive(coastEnd - 0.01, fromDegrees(15), 0, 0, 0);
        assertEquals(COASTING, control.getState());
        assertFacing(coastEnd, fromDegrees(14), 1, 0, fromDegrees(15));
        assertEquals(HOLDING, control.getState());
    }

    @Test
    void simultaneousManualInputWinsAndFreshSnapOverridesCoasting() {
        control.snapTo(k180deg, 0);
        assertDrive(0, kZero, 0, 0, 1);
        assertEquals(kZero, control.getTarget());
        assertDrive(0.5, kZero, 0, 0, 0);
        assertEquals(COASTING, control.getState());
        control.snapTo(kCW_90deg, 0.51);
        assertFacing(0.51, kZero, 1, 0, kCW_90deg);
        assertEquals(SNAPPING, control.getState());
        control.snapTo(kCCW_90deg, 1);
        assertFacing(1 + SNAP_SECONDS - 0.01, kZero, 0, 0, kCCW_90deg);
        assertEquals(SNAPPING, control.getState());
        assertFacing(1 + SNAP_SECONDS, kZero, 1, 0, kCCW_90deg);
        assertEquals(HOLDING, control.getState());
    }

    @Test
    void snapOnReleaseStartsImmediatelyAndContinuesWhenTranslationStarts() {
        assertDrive(0, kZero, 0, 0, 1);
        control.snapTo(kCCW_90deg, 1);
        assertFacing(1, kZero, 0, 0, kCCW_90deg);
        assertEquals(SNAPPING, control.getState());
        assertEquals(0, control.coastRemaining(1));
        assertEquals(SNAP_SECONDS, control.snapRemaining(1));
        assertFacing(1.02, kZero, 1.5, -0.75, kCCW_90deg);
        assertEquals(SNAPPING, control.getState());
    }

    @Test
    void reenableClearsSnapAndCoastAndSeedsCurrentHeading() {
        control.snapTo(kCCW_90deg, 0);
        assertFacing(0, kZero, 0, 0, kCCW_90deg);
        var current = fromDegrees(110);
        control.reset(current);
        assertDrive(0.5, current, 0, 0, 0);
        assertEquals(IDLE, control.getState());
        assertEquals(current, control.getTarget());

        assertDrive(1, current, 1, 0, 1);
        assertDrive(1.1, current, 1, 0, 0);
        control.reset(kZero);
        assertFacing(1.2, kZero, 1, 0, kZero);
        assertEquals(HOLDING, control.getState());
    }

    @Test
    void smallCorrectionTakesShortestPathAcrossWrap() {
        var actual = fromDegrees(179);
        var target = fromDegrees(-179);
        control.snapTo(target, 0);
        var facing = assertFacing(0, actual, 0, 0, target);
        double omega = facing.HeadingController.calculate(actual.getRadians(), target.getRadians(), 0.02);
        assertTrue(omega > 0 && omega < 0.47);
        assertEquals(0, facing.RotationalDeadband);
    }

    @Test
    void reloadingConstantsUpdatesTheReusedFacingRequest() {
        var facing = assertFacing(0, kZero, 1, 0, kZero);
        facing.withHeadingPID(1, 2, 3).withMaxAbsRotationalRate(0.5);
        control.applyConstants();
        assertSame(facing, assertFacing(0.02, kZero, 1, 0, kZero));
        assertEquals(HEADINGCONTROLLER_KP, facing.HeadingController.getP());
        assertEquals(0, facing.HeadingController.getI());
        assertEquals(HEADINGCONTROLLER_KD, facing.HeadingController.getD());
        assertEquals(HEADINGCONTROLLER_VMAX, facing.MaxAbsRotationalRate);
    }

    @Test
    void halfTurnUsesConfiguredPhoenixRateLimit() {
        control.snapTo(k180deg, 0);
        var facing = assertFacing(0, kZero, 2, 0, k180deg);
        assertEquals(HEADINGCONTROLLER_VMAX, facing.MaxAbsRotationalRate);
        assertTrue(facing.MaxAbsRotationalRate > 0);
    }
}

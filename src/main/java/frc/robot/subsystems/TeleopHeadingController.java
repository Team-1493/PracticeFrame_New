package frc.robot.subsystems;

import static frc.robot.constants.HeadingControllerConstants.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.TargetDirectionPerspectiveValue;

import edu.wpi.first.math.geometry.Rotation2d;

/** Selects a teleop drive request. All heading targets are in the blue field frame. */
final class TeleopHeadingController {
    enum State { MANUAL, COASTING, SNAPPING, HOLDING, IDLE }

    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDriveRequestType(DriveRequestType.Velocity);
    private final SwerveRequest.FieldCentricFacingAngle facing = new SwerveRequest.FieldCentricFacingAngle()
            .withDriveRequestType(DriveRequestType.Velocity)
            // Translation stays driver-relative. Snap targets already include the alliance offset.
            .withTargetDirectionPerspective(TargetDirectionPerspectiveValue.BlueAlliance);

    private State state = State.IDLE;
    private Rotation2d target = Rotation2d.kZero;
    private double coastUntil;
    private double snapUntil;

    TeleopHeadingController() {
        applyConstants();
    }

    void applyConstants() {
        facing.withHeadingPID(HEADINGCONTROLLER_KP, 0, HEADINGCONTROLLER_KD)
                .withMaxAbsRotationalRate(HEADINGCONTROLLER_VMAX);
    }

    void reset(Rotation2d heading) {
        facing.HeadingController.reset();
        state = State.IDLE;
        target = heading;
        coastUntil = 0;
        snapUntil = 0;
    }

    void snapTo(Rotation2d heading, double now) {
        target = heading;
        snapUntil = now + SNAP_SECONDS;
        coastUntil = 0;
    }

    /** Called once per drive cycle with deadbanded velocities and FPGA time in seconds. */
    SwerveRequest driveRequest(double now, Rotation2d heading, double vx, double vy, double manualOmega) {
        // Manual input wins even when a POV press occurred in this same scheduler cycle.
        if (manualOmega != 0) {
            state = State.MANUAL;
            snapUntil = 0;
            coastUntil = 0;
            target = heading;
        } else if (snapRemaining(now) > 0) {
            state = State.SNAPPING;
        } else {
            if (state == State.MANUAL) {
                coastUntil = now + COAST_SECONDS;
            }
            if (coastRemaining(now) > 0) {
                state = State.COASTING;
                target = heading;
            } else {
                // Keep the target through a bump while stationary.
                state = vx != 0 || vy != 0 ? State.HOLDING : State.IDLE;
            }
        }

        if (state == State.SNAPPING || state == State.HOLDING) {
            return facing.withVelocityX(vx).withVelocityY(vy).withTargetDirection(target);
        }
        return drive.withVelocityX(vx).withVelocityY(vy).withRotationalRate(manualOmega);
    }

    double coastRemaining(double now) {
        return Math.max(0, coastUntil - now);
    }

    double snapRemaining(double now) {
        return Math.max(0, snapUntil - now);
    }

    State getState() {
        return state;
    }

    Rotation2d getTarget() {
        return target;
    }
}

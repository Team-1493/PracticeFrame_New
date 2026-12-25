package frc.robot.commands;

import static frc.robot.commands.DriveToPose.DrivePhase.*;
import static frc.robot.commands.DriveToPose.DriveResult.*;
import static org.junit.jupiter.api.Assertions.*;

import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.LaserCan.LaserCanSubsystem;

class PoseDriveControllerTest {
    private static final Pose2d GOAL = Pose2d.kZero;
    private static final Pose2d STAGE = new Pose2d(-0.4, 0, Rotation2d.kZero);
    private static final ChassisSpeeds STOPPED = new ChassisSpeeds();

    private double gap = Double.NaN;
    private final LaserCanSubsystem sensor = new LaserCanSubsystem() {
        @Override public double getFreshDistanceMeters() { return gap; }
    };
    private final LaserAlignmentConfig laser = new LaserAlignmentConfig(sensor, 0.15, 0.4, 0.005, 0.25);
    private final PoseDriveController precision = new PoseDriveController(Optional.of(laser));
    private final PoseDriveController standard = new PoseDriveController(Optional.empty());

    @BeforeAll
    static void initializeHal() {
        assertTrue(HAL.initialize(500, 0));
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().unregisterSubsystem(sensor);
        sensor.close();
    }

    private static void assertStopped(ChassisSpeeds speeds) {
        assertEquals(0, speeds.vxMetersPerSecond);
        assertEquals(0, speeds.vyMetersPerSecond);
        assertEquals(0, speeds.omegaRadiansPerSecond);
    }

    @Test
    void standardDebouncesVelocityResetsAndDoesNotNeedASensor() {
        standard.reset(Optional.of(GOAL), GOAL, STOPPED, 0);
        standard.calculate(GOAL, STOPPED, 0);
        standard.calculate(GOAL, new ChassisSpeeds(0, 0.2, 0), 0.12);
        standard.calculate(GOAL, STOPPED, 0.14);
        standard.calculate(GOAL, STOPPED, 0.26);
        assertEquals(RUNNING, standard.getResult());
        assertStopped(standard.calculate(GOAL, STOPPED, 0.30));
        assertEquals(SUCCESS, standard.getResult());

        standard.reset(Optional.empty(), GOAL, STOPPED, 1);
        assertStopped(standard.calculate(GOAL, STOPPED, 1.02));
        assertEquals(NO_TARGET, standard.getResult());
        standard.reset(Optional.of(GOAL), STAGE, STOPPED, 2);
        assertEquals(APPROACH, standard.getPhase());
        standard.interrupt();
        assertEquals(INTERRUPTED, standard.getResult());
    }

    @Test
    void overallAndSettlingTimeoutsStopWithoutSuccess() {
        standard.reset(Optional.of(GOAL), STAGE, STOPPED, 0);
        assertStopped(standard.calculate(STAGE, STOPPED, 5));
        assertEquals(TIMEOUT, standard.getResult());

        standard.reset(Optional.of(GOAL), GOAL, STOPPED, 10);
        standard.calculate(GOAL, STOPPED, 10);
        assertEquals(SETTLING, standard.getPhase());
        standard.calculate(STAGE, STOPPED, 10.1);
        assertStopped(standard.calculate(STAGE, STOPPED, 11));
        assertEquals(SETTLE_TIMEOUT, standard.getResult());
    }

    @Test
    void invalidOrUnrelatedReadingCannotCompleteAtHandoff() {
        precision.reset(Optional.of(GOAL), STAGE, STOPPED, 0);
        assertStopped(precision.calculate(STAGE, STOPPED, 0));
        gap = 0.15; // Nominal final gap, but the robot is still 40 cm short.
        assertStopped(precision.calculate(STAGE, STOPPED, 0.5));
        assertStopped(precision.calculate(STAGE, STOPPED, 1));
        assertEquals(LASER_UNAVAILABLE, precision.getResult());
    }

    @Test
    void lastMomentDropoutDiscardsEarlyValidationAndStopsAtStage() {
        var outside = new Pose2d(-0.46, 0, Rotation2d.kZero);
        var coasting = new ChassisSpeeds(0.24, 0, 0);
        precision.reset(Optional.of(GOAL), outside, coasting, 0);
        gap = 0.61;
        for (int i = 0; i < 7; i++) precision.calculate(outside, coasting, i * 0.02);
        assertEquals(APPROACH, precision.getPhase());

        gap = Double.NaN;
        precision.calculate(STAGE, coasting, 0.14);
        assertStopped(precision.calculate(STAGE, STOPPED, 0.18));
        gap = 0.55;
        assertStopped(precision.calculate(STAGE, STOPPED, 0.20));
        assertStopped(precision.calculate(STAGE, STOPPED, 0.28));
        assertEquals(APPROACH, precision.getPhase());
        precision.calculate(STAGE, STOPPED, 0.32);
        assertEquals(PRECISION, precision.getPhase());
    }

    @Test
    void handoffNeedsStableReadingsAndLossStopsImmediately() {
        precision.reset(Optional.of(GOAL), STAGE, STOPPED, 0);
        gap = 0.55;
        precision.calculate(STAGE, STOPPED, 0);
        gap = Double.NaN;
        precision.calculate(STAGE, STOPPED, 0.06);
        gap = 0.55;
        precision.calculate(STAGE, STOPPED, 0.08);
        precision.calculate(STAGE, STOPPED, 0.16);
        assertEquals(APPROACH, precision.getPhase());
        var first = precision.calculate(STAGE, STOPPED, 0.181);
        assertEquals(PRECISION, precision.getPhase());
        assertEquals(6.0 * (0.181 - 0.16), first.vxMetersPerSecond, 1e-9);
        gap = Double.NaN;
        assertStopped(precision.calculate(STAGE, first, 0.20));
        assertEquals(LASER_LOST, precision.getResult());
        gap = 0.55;
        assertStopped(precision.calculate(STAGE, STOPPED, 0.22));
        assertEquals(LASER_LOST, precision.getResult());
    }

    @Test
    void sensorControlsForwardAndPoseControlsStrafeAtNinetyDegrees() {
        var goal = new Pose2d(1, 2, Rotation2d.kCCW_90deg);
        var pose = new Pose2d(0.96, 2, Rotation2d.kCCW_90deg);
        gap = 0.12;
        precision.reset(Optional.of(goal), pose, STOPPED, 0);
        for (int i = 0; i < 20; i++) precision.calculate(pose, STOPPED, i * 0.02);
        var output = precision.calculate(pose, STOPPED, 0.40);
        assertEquals(-0.09, output.vxMetersPerSecond, 1e-6);
        assertEquals(-0.12, output.vyMetersPerSecond, 1e-6);
        assertEquals(RUNNING, precision.getResult());
        gap = 0.15;
        precision.calculate(pose, STOPPED, 0.42);
        precision.calculate(pose, STOPPED, 0.62);
        assertEquals(RUNNING, precision.getResult());
        precision.calculate(goal, STOPPED, 0.64);
        assertStopped(precision.calculate(goal, STOPPED, 0.80));
        assertEquals(SUCCESS, precision.getResult());
    }

    @Test
    void movingApproachHandsOffAndFinishesWithAnIndependentGap() {
        Pose2d pose = new Pose2d(-2, 0.2, Rotation2d.kZero);
        var speeds = new ChassisSpeeds(0.8, 0.25, 0);
        precision.reset(Optional.of(GOAL), pose, speeds, 0);
        boolean handedOff = false;
        for (int i = 1; i <= 250 && precision.getResult() == RUNNING; i++) {
            // A real wall 4 cm closer than predicted by the field pose.
            gap = 0.11 - pose.getX();
            speeds = precision.calculate(pose, speeds, i * 0.02);
            if (i == 1) assertTrue(speeds.vxMetersPerSecond >= 0.68);
            if (precision.getPhase() == PRECISION) handedOff = true;
            pose = pose.exp(new Twist2d(speeds.vxMetersPerSecond * 0.02,
                    speeds.vyMetersPerSecond * 0.02, speeds.omegaRadiansPerSecond * 0.02));
        }
        assertTrue(handedOff);
        assertEquals(SUCCESS, precision.getResult());
        assertEquals(0.15, gap, 0.005);
        assertEquals(-0.04, pose.getX(), 0.005);
        assertEquals(0, pose.getY(), 0.015);
    }

    @Test
    void implausibleRangeChangeAbortsAndCannotAuthorizeRelease() {
        gap = 0.55;
        precision.reset(Optional.of(GOAL), STAGE, STOPPED, 0);
        precision.calculate(STAGE, STOPPED, 0);
        precision.calculate(STAGE, STOPPED, 0.12);
        gap = 1.8;
        assertStopped(precision.calculate(STAGE, STOPPED, 0.14));
        assertEquals(LASER_LOST, precision.getResult());
    }

    @Test
    void lossWhileSettlingDoesNotBecomePoseOnlySuccess() {
        precision.reset(Optional.of(GOAL), GOAL, STOPPED, 0);
        gap = 0.15;
        for (int i = 0; i <= 10; i++) precision.calculate(GOAL, STOPPED, i * .02);
        assertEquals(SETTLING, precision.getPhase());
        gap = Double.NaN;
        assertStopped(precision.calculate(GOAL, STOPPED, .22));
        assertEquals(LASER_LOST, precision.getResult());
        precision.reset(Optional.of(GOAL), GOAL, STOPPED, 1);
        assertEquals(APPROACH, precision.getPhase());
        assertEquals(RUNNING, precision.getResult());
    }

    @Test
    void handoffRequiresCorrectHeadingAndLowSpeed() {
        gap = .55;
        precision.reset(Optional.of(GOAL), STAGE, STOPPED, 0);
        var skewed = new Pose2d(-.4, 0, Rotation2d.fromDegrees(12));
        for (int i = 0; i < 20; i++) {
            precision.calculate(skewed, STOPPED, i * .02);
        }
        assertEquals(APPROACH, precision.getPhase());
        for (int i = 20; i < 40; i++) {
            precision.calculate(STAGE, new ChassisSpeeds(.6, 0, 0), i * .02);
        }
        assertEquals(APPROACH, precision.getPhase());
        assertEquals(RUNNING, precision.getResult());
    }

    @Test
    void rejectBadGeometryAndSpeed() {
        assertThrows(IllegalArgumentException.class, () -> new LaserAlignmentConfig(sensor, 0, .4, .005, .25));
        assertThrows(IllegalArgumentException.class, () -> new LaserAlignmentConfig(sensor, .15, .4, .2, .25));
        assertThrows(IllegalArgumentException.class, () -> new LaserAlignmentConfig(sensor, .15, .4, .005, Double.NaN));
    }
}

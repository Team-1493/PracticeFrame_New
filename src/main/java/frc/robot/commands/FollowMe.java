package frc.robot.commands;

import java.util.Optional;

import org.photonvision.targeting.PhotonTrackedTarget;

import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.robot.subsystems.vision.PhotonVisionSubsystem;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.ConstantValues;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class FollowMe extends Command {
    private final CommandSwerveDrivetrain drivetrain;
    private final PhotonVisionSubsystem vision;
    
    private final double DISTANCE = 2;  // how many meters in front of tag in X direction to stop
    private final double MAX_SPEED = 2;
    private Pose2d targetPose = new Pose2d();
    private final double MAX_ROT = 3;

    private final PIDController forwardPID = new PIDController(
        ConstantValues.FollowerConstants.FORWARD_KP,
        ConstantValues.FollowerConstants.FORWARD_KI,
        ConstantValues.FollowerConstants.FORWARD_KD
    );
    private final PIDController strafePID = new PIDController(
        ConstantValues.FollowerConstants.STRAFE_KP,
        ConstantValues.FollowerConstants.STRAFE_KI,
        ConstantValues.FollowerConstants.STRAFE_KD
    );
    private final PIDController yawPID = new PIDController(
        ConstantValues.FollowerConstants.YAW_KP,
        ConstantValues.FollowerConstants.YAW_KI,
        ConstantValues.FollowerConstants.YAW_KD
    );

    private final SwerveRequest.RobotCentric driveRequest = new SwerveRequest.RobotCentric();
    
    public FollowMe(CommandSwerveDrivetrain drivetrain, PhotonVisionSubsystem vision) {
        this.drivetrain = drivetrain;
        this.vision = vision;
        addRequirements(drivetrain, vision);
        forwardPID.setTolerance(0.05);
        strafePID.setTolerance(0.05);
        yawPID.setTolerance(Math.toRadians(2));
        yawPID.enableContinuousInput(-Math.PI, Math.PI);
    }
    @Override
    public void initialize() {
        double currentForwardP = SmartDashboard.getNumber("Follower ForwardKP", ConstantValues.FollowerConstants.FORWARD_KP);
        double currentForwardI = SmartDashboard.getNumber("Follower ForwardKI", ConstantValues.FollowerConstants.FORWARD_KI);
        double currentForwardD = SmartDashboard.getNumber("Follower ForwardKD", ConstantValues.FollowerConstants.FORWARD_KD);
        forwardPID.setP(currentForwardP);
        forwardPID.setI(currentForwardI);
        forwardPID.setD(currentForwardD);
        double currentStrafeP = SmartDashboard.getNumber("Follower StrafeKP", ConstantValues.FollowerConstants.STRAFE_KP);
        double currentStrafeI = SmartDashboard.getNumber("Follower StrafeKI", ConstantValues.FollowerConstants.STRAFE_KI);
        double currentStrafeD = SmartDashboard.getNumber("Follower StrafeKD", ConstantValues.FollowerConstants.STRAFE_KD);
        strafePID.setP(currentStrafeP);
        strafePID.setI(currentStrafeI);
        strafePID.setD(currentStrafeD);
        double currentYawP = SmartDashboard.getNumber("Follower YawKP", ConstantValues.FollowerConstants.YAW_KP);
        double currentYawI = SmartDashboard.getNumber("Follower YawKI", ConstantValues.FollowerConstants.YAW_KI);
        double currentYawD = SmartDashboard.getNumber("Follower YawKD", ConstantValues.FollowerConstants.YAW_KD);
        yawPID.setP(currentYawP);
        yawPID.setI(currentYawI);
        yawPID.setD(currentYawD);
        
    }
    
    private double[] calculate() {
        Optional<PhotonTrackedTarget> target = vision.getFrontTarget();
        if (target.isEmpty()) {
            return new double[] {0, 0, 0};
        }
        
        PhotonTrackedTarget trackedTarget = target.get();
        Transform3d trans =  trackedTarget.getBestCameraToTarget();
        double forwardDist = trans.getX();
        double strafeDist = trans.getY();
        double yaw = -Math.atan2(strafeDist, forwardDist);
        // double yaw = Math.toRadians(trackedTarget.getYaw());
        Pose2d targetPose = vision.getTagPose(trackedTarget.getFiducialId());
        double forward = -forwardPID.calculate(forwardDist, targetPose.getX()-DISTANCE);
        double strafe = strafePID.calculate(strafeDist, 0.0);
        double rotation = yawPID.calculate(yaw, 0.0);
        System.out.println(forwardDist+"  "+strafeDist+"  "+forwardPID.getError()+" "+strafePID.getError());

        rotation = MathUtil.clamp(rotation, -MAX_ROT, MAX_ROT);
        forward = MathUtil.clamp(forward, -MAX_SPEED, MAX_SPEED);
        strafe = MathUtil.clamp(strafe, -MAX_SPEED, MAX_SPEED);

        return new double[] {forward, -strafe, -rotation};
    }


    @Override
    public void execute() {
        double[] output = calculate();
        double strafeError = strafePID.getPositionError();
        double yawError = yawPID.getPositionError();
        drivetrain.setControl(
            driveRequest
            .withVelocityX(output[0])
            .withVelocityY(output[1])
            .withRotationalRate(-output[2])
        );
        SmartDashboard.putNumber("strafe error", strafeError);
        SmartDashboard.putNumber("yaw error", yawError);
    }
    public void end(boolean interrupted) {
        drivetrain.setControl(
            driveRequest
            .withVelocityX(0)
            .withVelocityY(0)
            .withRotationalRate(0)
        );
        forwardPID.reset();
        strafePID.reset();
        yawPID.reset(
            // new TrapezoidProfile.State(0.0, 0.0)
        );
    }   
    public boolean isFinished() {
        return false;
    }
}

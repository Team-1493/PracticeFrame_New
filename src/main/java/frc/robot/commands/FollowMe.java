package frc.robot.commands;

import java.util.Optional;

import org.photonvision.targeting.PhotonTrackedTarget;

import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.robot.subsystems.vision.PhotonVisionSubsystem;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.ConstantValues;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class FollowMe extends Command {
    private final CommandSwerveDrivetrain drivetrain;
    private final PhotonVisionSubsystem vision;
    
    private final double DISTANCE = 1.0;
    private final double MAX_SPEED = 0.5;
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
        //double yaw = Math.atan2(strafeDist, forwardDist);
        double yaw = Math.toRadians(trackedTarget.getYaw());
        double yawError = MathUtil.angleModulus(yaw - Math.PI);
        System.out.println(forwardDist+"  "+strafeDist+"  "+yaw);
        double forward = forwardPID.calculate(forwardDist, DISTANCE);
        double strafe = strafePID.calculate(strafeDist, 0.0);
        double rotation = yawPID.calculate(-yawError, 0.0);
        rotation = MathUtil.clamp(rotation, -MAX_ROT, MAX_ROT);
        forward = MathUtil.clamp(forward, -MAX_SPEED, MAX_SPEED);
        strafe = MathUtil.clamp(strafe, -MAX_SPEED, MAX_SPEED);

        return new double[] {forward, strafe, rotation};
    }
    @Override
    public void execute() {
        double[] output = calculate();
        double yawError = yawPID.getPositionError();
        drivetrain.setControl(
            driveRequest
            .withVelocityX(0)
            .withVelocityY(0)
            .withRotationalRate(output[2])
        );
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

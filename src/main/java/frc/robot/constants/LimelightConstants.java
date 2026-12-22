package frc.robot.constants;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public final class LimelightConstants {
    private LimelightConstants() {}

    public static String[] CAM_NAME = {null, null, null, null};
    public static Double[] CAM_X_OFFSET = {null, null, null, null};
    public static Double[] CAM_Y_OFFSET = {null, null, null, null};
    public static Double[] CAM_Z_OFFSET = {null, null, null, null};
    public static Double[] CAM_THETA_X_OFFSET = {null, null, null, null};
    public static Double[] CAM_THETA_Y_OFFSET = {null, null, null, null};
    public static Double[] CAM_THETA_Z_OFFSET = {null, null, null, null};

    static {
        CAM_NAME[0] = "limelight-b";
        CAM_X_OFFSET[0] = -0.11;
        CAM_Y_OFFSET[0] = 0.0;
        CAM_Z_OFFSET[0] = 0.7652;
        CAM_THETA_X_OFFSET[0] = 0.0;
        CAM_THETA_Y_OFFSET[0] = 23.0;
        CAM_THETA_Z_OFFSET[0] = 0.0;

        CAM_NAME[1] = "limelight-a";
        CAM_X_OFFSET[1] = 0.07;
        CAM_Y_OFFSET[1] = 0.14;
        CAM_Z_OFFSET[1] = 0.7652;
        CAM_THETA_X_OFFSET[1] = 0.0;
        CAM_THETA_Y_OFFSET[1] = 23.0;
        CAM_THETA_Z_OFFSET[1] = 180.0;
    }
    public static Matrix<N3, N1> kSingleTagStdDevs = VecBuilder.fill(2, 2, 9999999);
    public static Matrix<N3, N1> kMultiTagStdDevs = VecBuilder.fill(0.5, 0.5, 9999999);
    public static double STD_DEV_COEFF_XY = 0.1;
    public static double STD_DEV_COEFF_THETA = 999;
    public static double CAMERA_CUTOFF_DISTANCE_1 = 2;
    public static double CAMERA_CUTOFF_DISTANCE_2 = 4;
    public static double CAMERA_CUTOFF_DIFFERENCE = 0.75;

    public static void updateConstants() {
        CAM_NAME[0] = SmartDashboard.getString("LL Cam0 Name", CAM_NAME[0]);
        CAM_X_OFFSET[0] = SmartDashboard.getNumber("LL CAM0 x_offset", CAM_X_OFFSET[0]);
        CAM_Y_OFFSET[0] = SmartDashboard.getNumber("LL CAM0 y_offset", CAM_Y_OFFSET[0]);
        CAM_Z_OFFSET[0] = SmartDashboard.getNumber("LL CAM0 z_offset", CAM_Z_OFFSET[0]);
        CAM_THETA_X_OFFSET[0] = SmartDashboard.getNumber("LL CAM0 thetaX_offset", CAM_THETA_X_OFFSET[0]);
        CAM_THETA_Y_OFFSET[0] = SmartDashboard.getNumber("LL CAM0 thetaY_offset", CAM_THETA_Y_OFFSET[0]);
        CAM_THETA_Z_OFFSET[0] = SmartDashboard.getNumber("LL CAM0 thetaZ_offset", CAM_THETA_Z_OFFSET[0]);
        CAM_NAME[1] = SmartDashboard.getString("LL CAM1 Name", CAM_NAME[1]);
        CAM_X_OFFSET[1] = SmartDashboard.getNumber("LL CAM1 x_offset", CAM_X_OFFSET[1]);
        CAM_Y_OFFSET[1] = SmartDashboard.getNumber("LL CAM1 y_offset", CAM_Y_OFFSET[1]);
        CAM_Z_OFFSET[1] = SmartDashboard.getNumber("LL CAM1 z_offset", CAM_Z_OFFSET[1]);
        CAM_THETA_X_OFFSET[1] = SmartDashboard.getNumber("LL CAM1 thetaX_offset", CAM_THETA_X_OFFSET[1]);
        CAM_THETA_Y_OFFSET[1] = SmartDashboard.getNumber("LL CAM1 thetaY_offset", CAM_THETA_Y_OFFSET[1]);
        CAM_THETA_Z_OFFSET[1] = SmartDashboard.getNumber("LL CAM1 thetaZ_offset", CAM_THETA_Z_OFFSET[1]);
        STD_DEV_COEFF_XY = SmartDashboard.getNumber("LL StdDevCoeff_xy", STD_DEV_COEFF_XY);
        STD_DEV_COEFF_THETA = SmartDashboard.getNumber("LL StdDevCoeff_theta", STD_DEV_COEFF_THETA);
        CAMERA_CUTOFF_DISTANCE_1 = SmartDashboard.getNumber("LL CutoffDist_1", CAMERA_CUTOFF_DISTANCE_1);
        CAMERA_CUTOFF_DISTANCE_2 = SmartDashboard.getNumber("LL CutoffDist_2", CAMERA_CUTOFF_DISTANCE_2);
        CAMERA_CUTOFF_DIFFERENCE = SmartDashboard.getNumber("LL CutoffDifference", CAMERA_CUTOFF_DIFFERENCE);
    }

    public static void writeConstantsDashboard() {
        SmartDashboard.putString("LL CAM0 Cam Name", CAM_NAME[0]);
        SmartDashboard.putNumber("LL CAM0 x_offset", CAM_X_OFFSET[0]);
        SmartDashboard.putNumber("LL CAM0 y_offset", CAM_Y_OFFSET[0]);
        SmartDashboard.putNumber("LL CAM0 z_offset", CAM_Z_OFFSET[0]);
        SmartDashboard.putNumber("LL CAM0 thetaX_offset", CAM_THETA_X_OFFSET[0]);
        SmartDashboard.putNumber("LL CAM0 thetaY_offset", CAM_THETA_Y_OFFSET[0]);
        SmartDashboard.putNumber("LL CAM0 thetaZ_offset", CAM_THETA_Z_OFFSET[0]);
        SmartDashboard.putString("LL CAM1 Cam Name", CAM_NAME[1]);
        SmartDashboard.putNumber("LL CAM1 x_offset", CAM_X_OFFSET[1]);
        SmartDashboard.putNumber("LL CAM1 y_offset", CAM_Y_OFFSET[1]);
        SmartDashboard.putNumber("LL CAM1 z_offset", CAM_Z_OFFSET[1]);
        SmartDashboard.putNumber("LL CAM1 thetaX_offset", CAM_THETA_X_OFFSET[1]);
        SmartDashboard.putNumber("LL CAM1 thetaY_offset", CAM_THETA_Y_OFFSET[1]);
        SmartDashboard.putNumber("LL CAM1 thetaZ_offset", CAM_THETA_Z_OFFSET[1]);
        SmartDashboard.putNumber("LL StdDevCoeff_xy", STD_DEV_COEFF_XY);
        SmartDashboard.putNumber("LL StdDevCoeff_theta", STD_DEV_COEFF_THETA);
        SmartDashboard.putNumber("LL CutoffDist_1", CAMERA_CUTOFF_DISTANCE_1);
        SmartDashboard.putNumber("LL CutoffDist_2", CAMERA_CUTOFF_DISTANCE_2);
        SmartDashboard.putNumber("LL CutoffDiff", CAMERA_CUTOFF_DIFFERENCE);
    }
}

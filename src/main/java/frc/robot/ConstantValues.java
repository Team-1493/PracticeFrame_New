package frc.robot;

import frc.robot.constants.AutoBuilderConstants;
import frc.robot.constants.DriveConstants;
import frc.robot.constants.FollowerConstants;
import frc.robot.constants.HeadingControllerConstants;
import frc.robot.constants.IntakeConstants;
import frc.robot.constants.LimelightConstants;
import frc.robot.constants.ShooterConstants;

/** Coordinates SmartDashboard tuning for the subsystems and controllers. */
public class ConstantValues {
    private static ConstantValues instance = null;

    public static ConstantValues getInstance() {
        if (instance == null) {
            instance = new ConstantValues();
            System.out.println("**********************  ConstantValues  **********************");
            writeConstantsDashboard();
        }
        return instance;
    }

    public static void updateConstants() {
        DriveConstants.updateConstants();
        IntakeConstants.updateConstants();
        ShooterConstants.updateConstants();
        LimelightConstants.updateConstants();
        AutoBuilderConstants.updateConstants();
        HeadingControllerConstants.updateConstants();
        FollowerConstants.updateConstants();
    }

    public static void writeConstantsDashboard() {
        DriveConstants.writeConstantsDashboard();
        IntakeConstants.writeConstantsDashboard();
        LimelightConstants.writeConstantsDashboard();
        AutoBuilderConstants.writeConstantsDashboard();
        HeadingControllerConstants.writeConstantsDashboard();
        ShooterConstants.writeConstantsDashboard();
        FollowerConstants.writeConstantsDashboard();
    }
}

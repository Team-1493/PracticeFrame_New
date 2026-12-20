package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.*;

import java.util.function.BooleanSupplier;

import org.junit.jupiter.api.Test;

import com.ctre.phoenix6.unmanaged.Unmanaged;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.ArmSystem.Preset;

/** Exercise the actual Phoenix control requests, simulated devices and WPILib plant together. */
class ArmSimulationTest {
    private boolean pressure;

    @Test
    void simulatedPresetsAndPressureRelease() throws InterruptedException {
        assertTrue(HAL.initialize(500, 0));
        var scheduler = CommandScheduler.getInstance();
        var arm = new ArmSystem();
        try {
            DriverStationSim.setDsAttached(true);
            DriverStationSim.setEnabled(false);
            await(() -> SmartDashboard.getBoolean("Arm/Zero verified", false), 100);
            assertEquals("IDLE", mode());
            assertEquals(-45, angle(), 1);
            assertEquals(0, SmartDashboard.getNumber("Arm/Zero error degrees", Double.NaN), 1);
            assertEquals(0, SmartDashboard.getNumber("Arm/Encoder disagreement degrees", Double.NaN), 1);
            DriverStationSim.setEnabled(true);
            tick();
            for (var preset : new Preset[] {Preset.HORIZONTAL, Preset.SIXTY, Preset.TOP}) {
                scheduler.schedule(arm.hold(preset));
                await(() -> Math.abs(angle() - preset.degrees) < 1, 180);
                for (int i = 0; i < 15; i++) tick();
                assertEquals(preset.degrees, angle(), 1);
                assertFalse(SmartDashboard.getBoolean("Arm/Top switch", true));
            }

            scheduler.schedule(arm.hold(Preset.BOTTOM, () -> pressure));
            await(() -> mode().equals("DROPPING"), 180);
            await(() -> mode().equals("RESTING"), 60);
            assertEquals(-45, angle(), 1);
            assertTrue(SmartDashboard.getBoolean("Arm/Bottom switch", false));
            assertEquals("VERIFIED", SmartDashboard.getString("Arm/Verification status", ""));
            pressure = true;
            await(() -> mode().equals("PRESSING") && Math.abs(amps() - 3) < 0.5, 40);
            pressure = false;
            await(() -> mode().equals("RESTING") && Math.abs(amps()) < 0.5, 40);

            DriverStationSim.setEnabled(false);
            await(() -> mode().equals("IDLE"), 10);
        } finally {
            scheduler.cancelAll();
            scheduler.unregisterSubsystem(arm);
            DriverStationSim.resetData();
        }
    }

    private static double angle() { return SmartDashboard.getNumber("Arm/Degrees", Double.NaN); }
    private static double amps() { return SmartDashboard.getNumber("Arm/Stator amps", Double.NaN); }
    private static String mode() { return SmartDashboard.getString("Arm/Mode", ""); }

    private static void await(BooleanSupplier condition, int cycles) throws InterruptedException {
        for (int i = 0; i < cycles; i++) {
            tick();
            if (condition.getAsBoolean()) return;
        }
        fail("Timed out at " + angle() + " degrees in " + mode());
    }

    private static void tick() throws InterruptedException {
        DriverStationSim.notifyNewData();
        Unmanaged.feedEnable(100);
        CommandScheduler.getInstance().run();
        assertNotEquals("FAULT", mode(), SmartDashboard.getString("Arm/Fault", ""));
        Thread.sleep(20); // Phoenix devices advance on their own real-time threads.
    }
}

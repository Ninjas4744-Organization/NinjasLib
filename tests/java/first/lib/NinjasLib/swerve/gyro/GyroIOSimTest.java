package first.lib.NinjasLib.swerve.gyro;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;

/**
 * {@link GyroIOSim} and the {@link Gyro} wrapper. The gyro is built with a 50 Hz frequency so it
 * doesn't register with the odometry thread.
 */
class GyroIOSimTest {
    private static void assertDegrees(double expected, Rotation2d actual) {
        assertEquals(0, Rotation2d.fromDegrees(expected).minus(actual).getDegrees(), 1e-6,
            "expected " + expected + " deg but was " + actual.getDegrees() + " deg");
    }

    @Test
    void startsAtZero() {
        GyroIO.GyroIOInputs inputs = new GyroIOSim(50, false).update();
        assertDegrees(0, inputs.yaw);
        assertDegrees(0, inputs.yawOffsetted);
    }

    @Test
    void addYawAccumulates() {
        GyroIOSim gyro = new GyroIOSim(50, false);
        gyro.addYaw(Rotation2d.fromDegrees(30));
        gyro.addYaw(Rotation2d.fromDegrees(15));

        GyroIO.GyroIOInputs inputs = gyro.update();
        assertDegrees(45, inputs.yaw);
        assertDegrees(45, inputs.yawOffsetted);
    }

    @Test
    void invertedGyroReadsTheOtherWay() {
        GyroIOSim gyro = new GyroIOSim(50, true);
        gyro.addYaw(Rotation2d.fromDegrees(30));

        assertDegrees(-30, gyro.update().yaw);
    }

    @Test
    void resetSetsTheYawButKeepsTheOffsettedYawContinuous() {
        GyroIOSim gyro = new GyroIOSim(50, false);
        gyro.addYaw(Rotation2d.fromDegrees(30));

        gyro.resetGyroYaw(Rotation2d.fromDegrees(90));
        GyroIO.GyroIOInputs inputs = gyro.update();
        assertDegrees(90, inputs.yaw);
        assertDegrees(30, inputs.yawOffsetted); // odometry's yaw must not jump on a reset

        gyro.addYaw(Rotation2d.fromDegrees(10));
        inputs = gyro.update();
        assertDegrees(100, inputs.yaw);
        assertDegrees(40, inputs.yawOffsetted);
    }

    @Test
    void resetTwiceStacks() {
        GyroIOSim gyro = new GyroIOSim(50, false);
        gyro.resetGyroYaw(Rotation2d.fromDegrees(90));
        gyro.resetGyroYaw(Rotation2d.fromDegrees(-45));
        gyro.addYaw(Rotation2d.fromDegrees(5));

        GyroIO.GyroIOInputs inputs = gyro.update();
        assertDegrees(-40, inputs.yaw);
        assertDegrees(5, inputs.yawOffsetted);
    }

    @Test
    void resetOfAnInvertedGyro() {
        GyroIOSim gyro = new GyroIOSim(50, true);
        gyro.addYaw(Rotation2d.fromDegrees(30));

        gyro.resetGyroYaw(Rotation2d.ZERO);
        assertDegrees(0, gyro.update().yaw);

        gyro.addYaw(Rotation2d.fromDegrees(10));
        assertDegrees(-10, gyro.update().yaw);
    }

    @Test
    void gyroWrapperOnlyUpdatesOnPeriodic() {
        GyroIOSim io = new GyroIOSim(50, false);
        Gyro gyro = new Gyro(io);
        io.addYaw(Rotation2d.fromDegrees(20));

        assertDegrees(0, gyro.getYaw());
        gyro.periodic();
        assertDegrees(20, gyro.getYaw());
        assertDegrees(20, gyro.getYawOffsetted());
    }

    @Test
    void gyroWrapperResetGoesToTheIO() {
        GyroIOSim io = new GyroIOSim(50, false);
        Gyro gyro = new Gyro(io);
        io.addYaw(Rotation2d.fromDegrees(20));

        gyro.resetYaw(Rotation2d.fromDegrees(180));
        gyro.periodic();

        assertDegrees(180, gyro.getYaw());
        assertDegrees(20, gyro.getYawOffsetted());
    }
}

package first.lib.NinjasLib.testutil;

import first.lib.NinjasLib.controllers.constants.ControlConstants;
import first.lib.NinjasLib.controllers.constants.ControllerConstants;
import first.lib.NinjasLib.swerve.constants.SwerveConstants;
import first.lib.NinjasLib.swerve.constants.SwerveControllerConstants;
import first.lib.NinjasLib.swerve.constants.SwerveModuleConstants;

/**
 * Fresh swerve configurations for tests. Every call builds new objects, because
 * {@code Swerve.periodic()} changes {@code special.robotStartPose} on the constants it was given.
 */
public final class SwerveTestConstants {
    /**
     * Drive P gain, in volts per (m/s) of wheel-speed error. The simulated module uses only the PID
     * part of the drive gains (no kV feedforward) and WPILib caps the I term at 1 V, so closed loop
     * settles below the target; above about 15 it oscillates.
     */
    public static final double DRIVE_P = 10;
    /** Steer P gain, in volts per radian of wheel-angle error; settles in about 0.2 s. */
    public static final double STEER_P = 8;

    /**
     * The simulated Mark4n L2 (Kraken X60 FOC) free speed at 12 V, in m/s. Using it as
     * {@code maxSpeed} makes open-loop control an exact feedforward, so the wheels reach the speed
     * they are commanded.
     */
    public static final double MAX_SPEED = freeSpeed(new SwerveConstants());
    public static final double MAX_ANGULAR_VELOCITY = 9;
    /** Side of the square chassis, wheel to wheel, in meters. */
    public static final double CHASSIS_SIZE = 0.6;

    private SwerveTestConstants() {}

    /**
     * A 0.6 m square swerve with Mark4n modules, open-loop drive, max speed {@link #MAX_SPEED}, no acceleration
     * or speed limits, no odometry thread and no auto-lock.
     */
    public static SwerveConstants swerve() {
        SwerveConstants constants = new SwerveConstants();
        constants.chassis.withDimensions(CHASSIS_SIZE, CHASSIS_SIZE);
        constants.speeds.withMaxSpeeds(MAX_SPEED, MAX_ANGULAR_VELOCITY);
        constants.modules.withModuleConstants(new SwerveModuleConstants[] {
            new SwerveModuleConstants(0, 1, 2, false, false, 3, false, 0),
            new SwerveModuleConstants(1, 4, 5, false, false, 6, false, 0),
            new SwerveModuleConstants(2, 7, 8, false, false, 9, false, 0),
            new SwerveModuleConstants(3, 10, 11, false, false, 12, false, 0)
        });
        constants.modules.driveMotorConstants = motor(DRIVE_P);
        constants.modules.steerMotorConstants = motor(STEER_P);
        constants.modules.openLoop = true;
        return constants;
    }

    /** The wheel speed, in m/s, of the simulated drive motor at 12 V with no load. */
    public static double freeSpeed(SwerveConstants constants) {
        return constants.simulation.driveMotorType.freeSpeed / constants.simulation.getDriveGearRatio()
            * constants.simulation.wheelRadius;
    }

    /** A {@link SwerveControllerConstants} for {@link #swerve()} with the given PID gains. */
    public static SwerveControllerConstants controller(SwerveConstants swerve, ControlConstants drivePID, ControlConstants rotationPID) {
        return new SwerveControllerConstants()
            .withSwerveConstants(swerve)
            .withDrivePID(drivePID)
            .withRotationPID(rotationPID);
    }

    private static ControllerConstants motor(double p) {
        ControllerConstants constants = new ControllerConstants();
        constants.real.control.controlConstants = ControlConstants.createPID(p, 0, 0, 0);
        return constants;
    }
}

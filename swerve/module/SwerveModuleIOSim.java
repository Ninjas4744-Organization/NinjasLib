package first.lib.NinjasLib.swerve.module;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import first.lib.NinjasLib.swerve.SwerveUtils;
import first.lib.NinjasLib.swerve.constants.SwerveConstants;
import first.lib.NinjasLib.swerve.constants.SwerveModuleConstants;

/**
 * {@link SwerveModuleIO} implementation for a simulated swerve module, backed by two WPILib
 * {@link DCMotorSim}s (drive and steer) and driven by its own drive/steer {@link PIDController}s
 * instead of real motor controllers.
 * <p>
 * 2027 note: this used to be backed by maple-sim, which has no WPILib 2027 build yet. This version
 * only uses WPILib, so it simulates each module's motors but not field collisions or wheel slip.
 */
public class SwerveModuleIOSim implements SwerveModuleIO {
    private static final double LOOP_PERIOD = 0.02;
    private static final double DEFAULT_ROBOT_MASS_KG = 50;

    /** Index of this module within the swerve drive. */
    public final int moduleNumber;

    private final DCMotorSim driveSim;
    private final DCMotorSim steerSim;
    private final double wheelRadius;

    private final PIDController drivePID;
    private final PIDController steerPID;
    private Rotation2d lastAngle;
    private final double maxModuleSpeed;
    private SwerveModuleVelocity desiredState = new SwerveModuleVelocity();
    private boolean isOpenLoop;
    private boolean preventJittering;
    private final double jitterPreventionPercent;

    /**
     * Builds this module's simulated motors from {@code swerveConstants.simulation}, and its drive/steer
     * PID controllers from the drive and steer motor PID gains configured in {@code swerveConstants}.
     *
     * @param swerveConstants the shared swerve constants (motor PID gains, max speed, simulation params, etc.)
     * @param constants this module's specific number/IDs (only {@code moduleNumber} is used here)
     */
    public SwerveModuleIOSim(SwerveConstants swerveConstants, SwerveModuleConstants constants) {
        moduleNumber = constants.moduleNumber;
        maxModuleSpeed = swerveConstants.speeds.maxSpeed;
        jitterPreventionPercent = swerveConstants.modules.jitterPreventionPercent;

        SwerveConstants.Simulation sim = swerveConstants.simulation;
        wheelRadius = sim.wheelRadius;

        // The drive motor carries a quarter of the robot's mass, seen through the wheel radius.
        double robotMass = swerveConstants.special.robotConfig != null
            ? swerveConstants.special.robotConfig.massKG
            : DEFAULT_ROBOT_MASS_KG;
        double driveInertia = robotMass / 4.0 * wheelRadius * wheelRadius;

        driveSim = new DCMotorSim(
            Models.singleJointedArmFromPhysicalConstants(sim.driveMotorType, driveInertia, sim.getDriveGearRatio()),
            sim.driveMotorType);
        steerSim = new DCMotorSim(
            Models.singleJointedArmFromPhysicalConstants(sim.steerMotorType, sim.steerInertia, sim.getSteerGearRatio()),
            sim.steerMotorType);

        drivePID = new PIDController(swerveConstants.modules.driveMotorConstants.real.control.controlConstants.P, swerveConstants.modules.driveMotorConstants.real.control.controlConstants.I, swerveConstants.modules.driveMotorConstants.real.control.controlConstants.D);
        drivePID.setIZone(swerveConstants.modules.driveMotorConstants.real.control.controlConstants.IZone);

        steerPID = new PIDController(swerveConstants.modules.steerMotorConstants.real.control.controlConstants.P, swerveConstants.modules.steerMotorConstants.real.control.controlConstants.I, swerveConstants.modules.steerMotorConstants.real.control.controlConstants.D);
        steerPID.setIZone(swerveConstants.modules.steerMotorConstants.real.control.controlConstants.IZone);

        lastAngle = getAngle();
    }

    private Rotation2d getAngle() {
        return Rotation2d.fromRadians(steerSim.getAngularPosition());
    }

    private double getDriveVelocity() {
        return driveSim.getAngularVelocity() * wheelRadius;
    }

    /**
     * {@inheritDoc}
     * <p>
     * Also caches {@code isOpenLoop}/{@code preventJittering}; {@link #periodic()} keeps driving the
     * module towards this state on every subsequent cycle until the next call.
     */
    @Override
    public void setDesiredState(SwerveModuleVelocity desiredState, boolean isOpenLoop, boolean preventJittering) {
        this.desiredState = SwerveUtils.optimizeModuleState(desiredState, getAngle());
        this.isOpenLoop = isOpenLoop;
        this.preventJittering = preventJittering;
        applyOutputs();
    }

    /** Computes and applies drive/steer voltages for {@link #desiredState}. */
    private void applyOutputs() {
        //Drive
        double driveVoltage = isOpenLoop
            ? desiredState.velocity / maxModuleSpeed * 12
            : drivePID.calculate(getDriveVelocity(), desiredState.velocity);
        driveSim.setInputVoltage(Math.clamp(driveVoltage, -12, 12));

        //Angle
        Rotation2d angle = desiredState.angle;
        if (preventJittering) {
            // Prevent rotating module if speed is less than 1%. Prevents jittering.
            angle = (Math.abs(desiredState.velocity) <= (maxModuleSpeed * jitterPreventionPercent)) ? lastAngle : desiredState.angle;
        }
        //Prevent jumping from -180 to 180
        double current = steerSim.getAngularPosition();
        double errorBound = (Math.PI - -Math.PI) / 2.0;
        double error = MathUtil.inputModulus(angle.getRadians() - current, -errorBound, errorBound);
        angle = Rotation2d.fromRadians(current + error);
        //Rotate
        steerSim.setInputVoltage(Math.clamp(steerPID.calculate(current, angle.getRadians()), -12, 12));
        lastAngle = angle;
    }

    /**
     * {@inheritDoc} The absolute position acts as a simulated CANcoder: it is the simulated wheel
     * angle, so it matches the steer angle the same way a calibrated CANcoder does on the robot.
     */
    @Override
    public SwerveModuleIOInputs update() {
        SwerveModuleIOInputs inputs = new SwerveModuleIOInputs();

        inputs.moduleNumber = moduleNumber;
        inputs.state = new SwerveModuleVelocity(getDriveVelocity(), getAngle());
        inputs.desiredState = desiredState;
        inputs.position = new SwerveModulePosition(driveSim.getAngularPosition() * wheelRadius, getAngle());
        inputs.absolutePosition = getAngle();

        return inputs;
    }

    /**
     * {@inheritDoc}
     * <p>
     * Re-runs the drive/steer PID against the last desired state and advances both motor
     * simulations by one 20&nbsp;ms loop.
     */
    @Override
    public void periodic() {
        applyOutputs();
        driveSim.update(LOOP_PERIOD);
        steerSim.update(LOOP_PERIOD);
    }
}

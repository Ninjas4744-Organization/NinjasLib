package first.lib.NinjasLib.controllers;

import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.trajectory.TrapezoidProfile;

import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import first.lib.NinjasLib.controllers.Controller.ControlState;
import first.lib.NinjasLib.controllers.constants.ControlConstants.ControlType;
import first.lib.NinjasLib.controllers.constants.RealControllerConstants;


/**
 * {@link ControllerIO} implementation that wraps a REV SparkMax brushless motor controller (via the
 * REVLib {@link SparkMax} API). Configures current limiting, soft limits and closed-loop gains from
 * {@link RealControllerConstants} on construction, and follower SparkMaxes to mirror the main one.
 * <p>
 * 2027 note: REVLib no longer has encoder conversion factors; the SparkMax always works in motor
 * rotations and RPM. This class converts to and from the configured units itself, including the
 * onboard PID gains (position gains in slot 0, velocity gains in slot 1), so tuned values behave as
 * they did with the 2026 conversion factors.
 */
public class SparkMaxIO implements ControllerIO {
    private static final ClosedLoopSlot POSITION_SLOT = ClosedLoopSlot.kSlot0;
    private static final ClosedLoopSlot VELOCITY_SLOT = ClosedLoopSlot.kSlot1;

    private final RealControllerConstants constants;
    private final SparkMax main;
    private final SparkMax[] followers;
    /** Configured position units per motor rotation. */
    private final double positionFactor;
    /** Configured velocity units (per second) per motor RPM. */
    private final double velocityFactor;

    private final TrapezoidProfile profile;
    private final ProfiledPIDController profiledPIDController;
	private boolean isCurrentlyPiding = false;
    private double lastVelocity;

    /**
     * Constructs and configures the main SparkMax (inversion, smart current limit, soft limits, and
     * closed-loop PID gains, all converted to motor units using the configured gear ratio and
     * conversion factor), then constructs each follower SparkMax to follow it.
     *
     * @param constants the controller configuration
     */
    public SparkMaxIO(RealControllerConstants constants) {
		this.constants = constants;
		positionFactor = constants.control.conversionFactor / constants.control.gearRatio;
		velocityFactor = positionFactor / 60;

        main = new SparkMax(constants.base.canPort, constants.base.main.id, SparkMax.MotorType.kBrushless);

		SparkMaxConfig config = new SparkMaxConfig();
		config.inverted(constants.base.main.inverted);
		config.smartCurrentLimit((int)constants.base.statorCurrentLimit);

		// Soft limits are in motor rotations
		config.softLimit.forwardSoftLimit(constants.softLimits.max != Double.POSITIVE_INFINITY ? constants.softLimits.max / positionFactor : 0)
			.reverseSoftLimit(constants.softLimits.min != Double.NEGATIVE_INFINITY ? constants.softLimits.min / positionFactor : 0)
            .forwardSoftLimitEnabled(constants.softLimits.max != Double.POSITIVE_INFINITY)
            .reverseSoftLimitEnabled(constants.softLimits.min != Double.NEGATIVE_INFINITY);

		// The onboard PID sees errors in motor rotations (position) or RPM (velocity), so scale the
		// gains, which are tuned in the configured units, by the matching factor
		double kP = constants.control.controlConstants.P;
		double kI = constants.control.controlConstants.I;
		double kD = constants.control.controlConstants.D;
		config.closedLoop.pid(kP * positionFactor, kI * positionFactor, kD * positionFactor, POSITION_SLOT);
		config.closedLoop.pid(kP * velocityFactor, kI * velocityFactor, kD * velocityFactor, VELOCITY_SLOT);

        main.configure(config, com.revrobotics.ResetMode.kResetSafeParameters, com.revrobotics.PersistMode.kPersistParameters);

        followers = new SparkMax[constants.base.followers.length];
        for (int i = 0; i < followers.length; i++) {
            followers[i] = new SparkMax(constants.base.canPort, constants.base.followers[i].id, SparkMax.MotorType.kBrushless);

			SparkMaxConfig followerConfig = new SparkMaxConfig();
            followerConfig.follow(main, constants.base.followers[i].inverted);
            followers[i].configure(followerConfig, com.revrobotics.ResetMode.kResetSafeParameters, com.revrobotics.PersistMode.kPersistParameters);
		}

        profile = new TrapezoidProfile(new TrapezoidProfile.Constraints(
            constants.control.controlConstants.cruiseVelocity, constants.control.controlConstants.acceleration));

        profiledPIDController = new ProfiledPIDController(
				constants.control.controlConstants.P,
				constants.control.controlConstants.I,
				constants.control.controlConstants.D,
				new TrapezoidProfile.Constraints(constants.control.controlConstants.cruiseVelocity, constants.control.controlConstants.acceleration));
	}

	/**
	 * Drives the main SparkMax directly in open-loop percent output.
	 *
	 * @param percent how much to power the motor, between -1 and 1
	 */
	@Override
	public void applyPercent(double percent) {
        main.setThrottle(percent);
	}

	/**
	 * If the control type is plain {@code PIDF}, commands the SparkMax's onboard closed-loop
	 * controller directly to the position setpoint; for profiled/other control types the software
	 * profile in {@link #periodic(ControlState, double)} drives the motor instead, so this just updates its goal.
	 *
	 * @param position the wanted position
	 */
	@Override
	public void applyPosition(double position) {
        if (constants.control.controlConstants.type == ControlType.PIDF)
            main.getClosedLoopController().setSetpoint(position / positionFactor, SparkBase.ControlType.kPosition, POSITION_SLOT);

        profiledPIDController.setGoal(position);
	}

	/**
	 * If the control type is plain {@code PIDF}, commands the SparkMax's onboard closed-loop
	 * controller directly to the velocity setpoint; for profiled/other control types the software
	 * profile in {@link #periodic(ControlState, double)} drives the motor instead, so this just updates its goal.
	 *
	 * @param velocity the wanted velocity
	 */
	@Override
	public void applyVelocity(double velocity) {
        if (constants.control.controlConstants.type == ControlType.PIDF)
            main.getClosedLoopController().setSetpoint(velocity / velocityFactor, SparkBase.ControlType.kVelocity, VELOCITY_SLOT);

        profiledPIDController.setGoal(velocity);
	}

	/** Stops the main SparkMax (and its followers) via {@link SparkMax#stopMotor()}. */
	@Override
	public void stop() {
        main.stopMotor();
	}

	/** @return the main SparkMax's built-in encoder position, converted from motor rotations to the configured units */
	@Override
	public double getPosition() {
        return main.getEncoder().getPosition().get().doubleValue() * positionFactor;
	}

	/** @return the main SparkMax's built-in encoder velocity, converted from motor RPM to the configured units per second */
	@Override
	public double getVelocity() {
        return main.getEncoder().getVelocity().get().doubleValue() * velocityFactor;
    }

    /** @return the acceleration computed as the finite-difference change in {@link #getVelocity()} over one 20ms loop */
    @Override
    public double getAcceleration() {
        double acc = (getVelocity() - lastVelocity) / 0.02;
        lastVelocity = getVelocity();
        return acc;
	}

	/** @return the effective applied motor output as a fraction of the nominal 12V bus (bus voltage times duty cycle, divided by 12) */
	@Override
	public double getOutput() {
        return main.getBusVoltage().get().doubleValue() * main.getAppliedOutput().get().doubleValue() / 12;
	}

	/**
	 * REVLib doesn't expose battery/supply current directly, so this estimates it as the stator
	 * (output) current scaled by the duty cycle.
	 *
	 * @return the estimated current drawn from the battery, in amps
	 */
	@Override
	public double getSupplyCurrent() {
        return getStatorCurrent() * Math.abs(getOutput()); // estimated: stator * duty cycle
	}

	/** @return the main SparkMax's output (stator) current, in amps */
	@Override
	public double getStatorCurrent() {
        return main.getOutputCurrent().get().doubleValue();
	}

	/**
	 * Overwrites the main SparkMax's built-in encoder position.
	 *
	 * @param position the position to set the encoder to, in the configured units
	 */
	@Override
	public void setEncoder(double position) {
        main.getEncoder().setPosition(position / positionFactor);
	}

	/**
	 * For {@code PROFILED_PIDF} and {@code PROFILE} control types, computes one step of the
	 * software trapezoid profile / profiled PID controller each loop and applies the result to
	 * the motor as a voltage-derived percent output (since the SparkMax has no built-in Motion
	 * Magic-style profiling); {@code PIDF} control is instead driven directly by the SparkMax's
	 * onboard closed loop in {@link #applyPosition(double)}/{@link #applyVelocity(double)}. Called
	 * from {@link Controller#periodic()}.
	 *
	 * @param controlState the mode the {@link Controller} is currently commanded in
	 * @param goal         the {@link Controller}'s current position/velocity goal
	 */
	@Override
	public void periodic(ControlState controlState, double goal) {
        switch (constants.control.controlConstants.type) {
			case PROFILED_PIDF:
				isCurrentlyPiding = true;

                if (controlState == ControlState.POSITION)
                    main.setThrottle(profiledPIDController.calculate(getPosition()) / 12);
                else if (controlState == ControlState.VELOCITY)
                    main.setThrottle(profiledPIDController.calculate(getVelocity()) / 12);
				break;

			case PROFILE:
                if (controlState == ControlState.POSITION)
                    main.setThrottle(profile.calculate(
					0.02,
					new TrapezoidProfile.State(getPosition(), getVelocity()),
					new TrapezoidProfile.State(goal, 0))
						.velocity / 12);
                else if (controlState == ControlState.VELOCITY)
                    main.setThrottle(profile.calculate(
					0.02,
					new TrapezoidProfile.State(getPosition(), getVelocity()),
					new TrapezoidProfile.State(getPosition(), goal))
						.velocity / 12);
				break;
		}

        if (!isCurrentlyPiding && controlState != ControlState.PERCENT_OUTPUT)
            profiledPIDController.reset(new TrapezoidProfile.State(getPosition(), getVelocity()));
		isCurrentlyPiding = false;
	}
}

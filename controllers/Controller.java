package first.lib.NinjasLib.controllers;



import java.nio.ByteBuffer;

import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.units.Units;
import org.wpilib.util.struct.Struct;
import org.wpilib.util.struct.StructSerializable;

import com.ctre.phoenix6.hardware.CANcoder;

import first.lib.NinjasLib.controllers.constants.ControlConstants.ControlType;
import first.lib.NinjasLib.controllers.constants.ControllerConstants;
import first.lib.NinjasLib.controllers.constants.RealControllerConstants;
import first.lib.NinjasLib.util.NinjasLogger;
import first.robot.Robot;

/**
 * A Ninjas motor controller wrapper: a hardware-agnostic API for driving a single motor
 * mechanism (with optional followers) in percent-output, position, or velocity control, and for
 * reading back its encoder position/velocity, current draw, and limit switches. The controller
 * owns the state and logic shared by every motor - the {@link ControlState}, the goal, limit
 * debouncing and limit triggers, the CANcoder, and logging - and delegates the actual hardware
 * access to a {@link ControllerIO}: {@link SparkMaxIO} (REV SparkMax), {@link TalonFXIO} (CTRE
 * TalonFX), {@code TalonSRXIO} (CTRE TalonSRX), {@code VictorSPXIO} (CTRE VictorSPX), or
 * {@link SimulatedIO} which runs entirely in software.
 * <p>
 * 2027 note: TalonSRX and VictorSPX use CTRE Phoenix 5, which has no WPILib 2027 build yet, so
 * {@code TalonSRXIO}/{@code VictorSPXIO} are excluded from the build in {@code build.gradle}. Once a
 * 2027 Phoenix 5 vendordep exists, add it and delete the exclude block; nothing else needs to change. Subsystems should generally obtain an
 * instance through {@link #createController(ControllerType, ControllerConstants)} rather than
 * constructing one directly, so the same subsystem code works both on the real robot and in
 * simulation.
 * <p>
 * After every {@link #setPercent(double)}/{@link #setPosition(double)}/
 * {@link #setVelocity(double)}/{@link #stop()} the controller re-enforces its limits, so a
 * command driving into an active limit is overridden by that limit's trigger within the same call.
 */
public class Controller {
    /** The closed/open-loop mode a {@link Controller} is currently commanded in. */
    public enum ControlState {
        PERCENT_OUTPUT,
        POSITION,
        VELOCITY
    }

    /**
     * The physical (or simulated) motor controller hardware a {@link Controller} wraps, used to
     * pick the right implementation in {@link #createController(ControllerType, ControllerConstants)}.
     */
    public enum ControllerType {
        TalonFX,
        SparkMax,
        TalonSRX,
        VictorSPX,
        Simulation
    }

    private final ControllerIO io;
    private final RealControllerConstants constants;
    /** Whether limits use the real-robot logic (switches/stall detection) or the simulation logic (position). */
    private final boolean isReal;

    private ControlState controlState = ControlState.PERCENT_OUTPUT;
    private double goal = 0;

    private DigitalInput[] limitSwitches;
    private boolean[] preLimits;
    private int[] limitFrames;
    private int hardLimitRequestDirection = 0;
    private boolean inLimitTrigger =  false;
    private boolean[] limitHolds;

    private CANcoder CANCoder;

    /**
     * Sets up the state shared by every motor: allocates a {@link DigitalInput} for each
     * non-virtual hard limit, and, if a CANcoder is configured to run in
     * {@link RealControllerConstants.CANCoder.CANCoderMode#Normal Normal} mode, constructs and
     * configures it. Prefer {@link #createController(ControllerType, ControllerConstants)}, which
     * also picks the right {@link ControllerIO}.
     *
     * @param constants the controller configuration (base, control, soft/hard limits, CANcoder)
     * @param io        the hardware (or simulation) this controller drives and reads from
     */
    public Controller(RealControllerConstants constants, ControllerIO io) {
        this(constants, io, Robot.isReal());
    }

    /**
     * Same as {@link #Controller(RealControllerConstants, ControllerIO)}, but chooses explicitly
     * between the real-robot and simulation limit logic instead of asking {@link Robot#isReal()}.
     * Package-private, for unit tests, which always run as simulation.
     *
     * @param constants the controller configuration
     * @param io        the hardware (or simulation) this controller drives and reads from
     * @param isReal    {@code true} for the real-robot limit logic, {@code false} for the simulation one
     */
    Controller(RealControllerConstants constants, ControllerIO io, boolean isReal) {
        this.constants = constants;
        this.io = io;
        this.isReal = isReal;

        limitSwitches = new DigitalInput[constants.hardLimits.limits.length];
        preLimits = new boolean[constants.hardLimits.limits.length];
        limitFrames = new int[constants.hardLimits.limits.length];
        limitHolds = new boolean[constants.hardLimits.limits.length];

        for (int i = 0; i < constants.hardLimits.limits.length; i++){
            if (!constants.hardLimits.limits[i].isVirtual)
                limitSwitches[i] = new DigitalInput(constants.hardLimits.limits[i].id);
        }

        if (constants.canCoder.enable && constants.canCoder.mode == RealControllerConstants.CANCoder.CANCoderMode.Normal) {
            CANCoder = new CANcoder(constants.canCoder.id, constants.base.CANBus);
            CANCoder.getConfigurator().apply(constants.canCoder.config);
        }
    }

    /**
     * Switches to open-loop percent-output control: records the new {@link ControlState} and the
     * direction of the request, drives the motor, and finally re-enforces the limits (so driving
     * into an active limit is overridden by its trigger).
     *
     * @param percent how much to power the motor, between -1 and 1
     * @see #setPosition(double)
     * @see #setVelocity(double)
     * @see #stop()
     */
    public void setPercent(double percent) {
        controlState = ControlState.PERCENT_OUTPUT;

        hardLimitRequestDirection = (int) Math.signum(percent);
        for  (int i = 0; i < constants.hardLimits.limits.length; i++)
            limitHolds[i] = false;

        io.applyPercent(percent);

        enforceHardLimits();
    }

    /**
     * Commands the controller to closed-loop position control. This is the main way to move a
     * mechanism to a specific setpoint (e.g. an elevator height or arm angle); the {@link ControllerIO}
     * drives the actual PID/Motion Magic/profile control per its {@link ControllerConstants} once
     * the goal is recorded. The limits are re-enforced afterwards, so a goal beyond an active
     * limit is overridden by that limit's trigger.
     *
     * @param position the wanted position, in the units defined by the controller's gear
     *                  ratio/conversion configuration
     * @see #setPercent(double)
     * @see #setVelocity(double)
     * @see #stop()
     */
    public void setPosition(double position) {
        controlState = ControlState.POSITION;
        goal = position;

        for  (int i = 0; i < constants.hardLimits.limits.length; i++)
            limitHolds[i] = false;

        io.applyPosition(position);

        enforceHardLimits();
    }

    /**
     * Commands the controller to closed-loop velocity control, e.g. for a flywheel or drivetrain
     * wheel spun at a target speed. The {@link ControllerIO} drives the actual PID/feedforward once
     * the goal is recorded. The limits are re-enforced afterwards, so a velocity into an active
     * limit is overridden by that limit's trigger.
     *
     * @param velocity the wanted velocity, in the units defined by the controller's gear
     *                  ratio/conversion configuration, per second
     * @see #setPercent(double)
     * @see #setPosition(double)
     * @see #stop()
     */
    public void setVelocity(double velocity) {
        controlState = ControlState.VELOCITY;
        goal = velocity;

        for  (int i = 0; i < constants.hardLimits.limits.length; i++)
            limitHolds[i] = false;

        io.applyVelocity(velocity);

        enforceHardLimits();
    }

    /**
     * Stops all motor movement by switching back to percent-output control at zero, then
     * re-enforces the limits.
     *
     * @see #setPercent(double)
     * @see #setPosition(double)
     * @see #setVelocity(double)
     */
    public void stop() {
        controlState = ControlState.PERCENT_OUTPUT;
        hardLimitRequestDirection = 0;

        for  (int i = 0; i < constants.hardLimits.limits.length; i++)
            limitHolds[i] = false;

        io.stop();

        enforceHardLimits();
    }

    /**
     * The primary encoder reading every position-based subsystem call relies on. The value is in
     * the units defined by the {@link ControllerIO}'s gear ratio/conversion configuration
     * (typically rotations of the mechanism, not the motor).
     *
     * @return the current position of the mechanism
     */
    public double getPosition() {
        return io.getPosition();
    }

    /**
     * @return the rotational position of the absolute encoder, in rotations. Returns {@code 0} if
     * no CANcoder is configured, or it isn't running in
     * {@link RealControllerConstants.CANCoder.CANCoderMode#Normal Normal} mode.
     */
    public double getAbsolutePosition() {
        if (CANCoder != null)
            return CANCoder.getAbsolutePosition().getValue().in(Units.Rotations);
        return 0;
    }

    /**
     * The primary encoder-derived speed every velocity-based subsystem call relies on, in the
     * same units as {@link #getPosition()} per second.
     *
     * @return the current velocity of the mechanism
     */
    public double getVelocity() {
        return io.getVelocity();
    }

    /**
     * @return the current acceleration of the mechanism, in {@link #getVelocity()} units per second
     */
    public double getAcceleration() {
        return io.getAcceleration();
    }

    /**
     * @return the applied motor output as a percentage, between -1 and 1
     */
    public double getOutput() {
        return io.getOutput();
    }

    /**
     * @return the current drawn from the battery/CAN bus by the motor, in amps
     */
    public double getSupplyCurrent() {
        return io.getSupplyCurrent();
    }

    /**
     * @return the current flowing through the motor windings (stator current), in amps
     */
    public double getStatorCurrent() {
        return io.getStatorCurrent();
    }

    /**
     * Overwrites the encoder's stored position without physically moving the mechanism - used to
     * (re)zero or home an encoder, e.g. when a limit switch triggers.
     *
     * @param position the position to set the encoder to
     */
    public void setEncoder(double position) {
        io.setEncoder(position);
    }

    /**
     * @return Goal/Setpoint/Reference of the controller, the target of Profiled PID / PID / Motion Magic, etc...
     */
    public double getGoal() {
        return goal;
    }

    /**
     * @return Whether the controller is at its position goal, which is the target from {@link Controller#setPosition(double)}
     */
    public boolean atPositionGoal() {
        return Math.abs(getGoal() - getPosition()) < constants.control.positionGoalTolerance;
    }

    /**
     * @return Whether the controller is at its velocity goal, which is the target from {@link Controller#setVelocity(double)}
     */
    public boolean atVelocityGoal() {
        return Math.abs(getGoal() - getVelocity()) < constants.control.velocityGoalTolerance;
    }

    /**
     * @return Current control state of controller
     */
    public ControlState getControlState() {
        return controlState;
    }

    /**
     * Escape hatch for accessing the underlying {@link ControllerIO} directly for anything not exposed
     * through the {@link Controller} API, e.g. casting to {@link TalonFXIO} to get its status
     * signals. Commands sent straight to the IO bypass the controller's state tracking and limit
     * enforcement.
     *
     * @return the hardware (or simulation) this controller drives
     */
    public ControllerIO getIO() {
        return io;
    }

    /**
     * @param index the index of the limit in {@link RealControllerConstants.HardLimits#limits}
     * @return whether that limit switch of the system is clicked now (including virtual limits)
     */
    public boolean getLimit(int index) {
        if (index >= constants.hardLimits.limits.length)
            return false;

        if (isReal) {
            boolean reachedFrames = limitFrames[index] >= constants.hardLimits.limits[index].frames;

            if (constants.hardLimits.limits[index].isVirtual) {
                double velocity = Math.abs(getVelocity()) >= constants.hardLimits.limits[index].virtualVelocityDeadband ? getVelocity() : 0;
                boolean velocityInOtherDirection = Math.signum(velocity) == -constants.hardLimits.limits[index].direction;

                return reachedFrames || (preLimits[index] && !velocityInOtherDirection);
            } else {
                return reachedFrames;
            }
        }
        else {
            if (constants.hardLimits.limits[index].direction > 0)
                return getPosition() >= constants.hardLimits.limits[index].homePosition;
            else
                return getPosition() <= constants.hardLimits.limits[index].homePosition;
        }
    }

    /**
     * @return Whether any limit switch of the system is clicked now (including virtual)
     */
    public boolean getLimit() {
        for (int i = 0; i < constants.hardLimits.limits.length; i++) {
            if (getLimit(i))
                return true;
        }

        return false;
    }

    /**
     * Runs the controller's periodic bookkeeping - call this from the owning subsystem's
     * {@code periodic()} every loop. First gives the {@link ControllerIO} its own per-loop update
     * (software closed-loop/simulation, where the hardware has none onboard). On a real robot this
     * then debounces each configured limit (real
     * switches by reading the {@link DigitalInput}, virtual limits by watching stator current
     * against {@link RealControllerConstants.HardLimits.HardLimit#virtualStallThreshold} while
     * within its position window) and, once a limit becomes newly active, invokes its
     * {@link Controller#runHardLimitTrigger(RealControllerConstants.HardLimits.HardLimit, int, boolean)} if enabled.
     */
    public void periodic() {
        io.periodic(controlState, goal);

        for (int i = 0; i < constants.hardLimits.limits.length; i++) {
            boolean inRange = getPosition() >= constants.hardLimits.limits[i].minPos && getPosition() <= constants.hardLimits.limits[i].maxPos;

            if (isReal) {
                if (constants.hardLimits.limits[i].isVirtual) {
                    boolean isStallCurrent = Math.abs(getStatorCurrent()) > constants.hardLimits.limits[i].virtualStallThreshold;
                    boolean inDirection = Math.signum(getOutput()) == constants.hardLimits.limits[i].direction;

                    if (isStallCurrent && inDirection && inRange)
                        limitFrames[i]++;
                    else
                        limitFrames[i] = 0;
                } else {
                    if (limitSwitches[i].get() != constants.hardLimits.limits[i].inverted && inRange)
                        limitFrames[i]++;
                    else
                        limitFrames[i] = 0;
                }
            }

            if (constants.hardLimits.limits[i].enableLimitTriggerMethod && getLimit(i)) {
                runHardLimitTrigger(constants.hardLimits.limits[i], i, preLimits[i]);
            }

            preLimits[i] = getLimit(i);
        }
    }

    /**
     * Re-runs the trigger of every active limit, as the last step of every user command, so a
     * command that drives into an active limit is overridden by the trigger's hold within the same
     * call instead of waiting for the next {@link #periodic()}. Triggers run with
     * {@code preLimit = true}, so the encoder is not reset again. Does nothing while a trigger is
     * already running, since the trigger's own hold is a command too.
     */
    private void enforceHardLimits() {
        if (inLimitTrigger)
            return;

        for (int i = 0; i < constants.hardLimits.limits.length; i++) {
            if (constants.hardLimits.limits[i].enableLimitTriggerMethod && getLimit(i))
                runHardLimitTrigger(constants.hardLimits.limits[i], i, true);
        }
    }

    /**
     * Invokes a limit's trigger method with, so the commands the
     * trigger issues (e.g. the position hold) don't recursively re-run {@link #enforceHardLimits()}.
     *
     * @param limit    the limit whose trigger to run
     * @param preLimit whether the limit was already active before this call
     */
    private void runHardLimitTrigger(RealControllerConstants.HardLimits.HardLimit limit, int index, boolean preLimit) {
        inLimitTrigger = true;

        if (!preLimit)
            setEncoder(limit.homePosition); // Reset encoder

        // Find updated request direction if control state is position or velocity
        if (controlState == Controller.ControlState.POSITION) {
            hardLimitRequestDirection = (int) Math.signum(getGoal() - getPosition());
        } else if (controlState == Controller.ControlState.VELOCITY) {
            hardLimitRequestDirection = (int) Math.signum(getGoal());
        }

        if (hardLimitRequestDirection == limit.direction) {
            NinjasLogger.logEvent("[Controller] Hard limit #" + index + ": triggered setPosition to stop motor from moving");
            limitHolds[index] = true;
            setPosition(limit.homePosition); // Set control to current position to hold position
        }

        inLimitTrigger = false;
    }

    /**
     * Clears the "was previously at limit" flag for one virtual limit, e.g. after intentionally
     * driving off of it, so it doesn't immediately re-trigger.
     *
     * @param index the index of the limit in {@link RealControllerConstants.HardLimits#limits}
     */
    public void resetVirtualLimit(int index) {
        if (constants.hardLimits.limits[index].isVirtual)
            preLimits[index] = false;
    }

    /** Clears the "was previously at limit" flag for every configured limit. */
    public void resetVirtualLimits() {
        for (int i = 0; i < constants.hardLimits.limits.length; i++) {
            if (constants.hardLimits.limits[i].isVirtual)
                preLimits[i] = false;
        }
    }

    /**
     * Factory method that builds a {@link Controller} around the right {@link ControllerIO} for the
     * given {@link ControllerType}: a real hardware wrapper when running on the robot
     * ({@link Robot#isReal()}), or a {@link SimulatedIO} when running in simulation. This is the
     * preferred way to construct a controller so subsystem code doesn't need to branch on
     * real-vs-simulated itself.
     *
     * @param type      which hardware (or simulation) to create
     * @param constants the controller configuration
     * @return a new controller instance appropriate for the current robot mode
     */
    public static Controller createController(ControllerType type, ControllerConstants constants) {
        ControllerIO io;
        if (Robot.isReal()) {
            io = switch (type) {
                case SparkMax -> new SparkMaxIO(constants.real);
                case TalonSRX -> createPhoenix5IO("first.lib.NinjasLib.controllers.TalonSRXIO", constants.real);
                case VictorSPX -> createPhoenix5IO("first.lib.NinjasLib.controllers.VictorSPXIO", constants.real);
                default -> new TalonFXIO(constants.real);
            };
        } else {
            io = new SimulatedIO(constants);
        }

        return new Controller(constants.real, io);
    }

    /**
     * Builds a Phoenix 5 IO by name, since those classes are only in the build when a Phoenix 5
     * vendordep is installed (see the class docs).
     */
    private static ControllerIO createPhoenix5IO(String className, RealControllerConstants constants) {
        Class<?> ioClass;
        try {
            ioClass = Class.forName(className);
        } catch (ClassNotFoundException e) {
            throw new UnsupportedOperationException(
                "TalonSRX/VictorSPX need CTRE Phoenix 5, which isn't in this build (no WPILib 2027 version yet).", e);
        }

        try {
            return (ControllerIO) ioClass.getConstructor(RealControllerConstants.class).newInstance(constants);
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("Failed to create " + className, e);
        }
    }

    /**
     * Snapshots the controller's current state into a loggable, struct-serializable
     * {@link ControllerLogs} record (position, velocity, acceleration, output, currents, goal,
     * limit switches, etc.) - intended to be called once per loop and logged/published for
     * telemetry (e.g. via AdvantageKit or NetworkTables).
     *
     * @return a new {@link ControllerLogs} populated with this controller's current values
     */
    public ControllerLogs getLogs() {
        ControllerLogs logs = new ControllerLogs();

        logs.Position = getPosition();
        logs.Velocity = getVelocity();
        logs.Acceleration = getAcceleration();
        logs.Output = getOutput();
        logs.SupplyCurrent = getSupplyCurrent();
        logs.StatorCurrent = getStatorCurrent();
        logs.Goal = getGoal();
        logs.AtPositionGoal = atPositionGoal();
        logs.AtVelocityGoal = atVelocityGoal();
        logs.LimitSwitch = getLimit();

        logs.LimitSwitches = new boolean[constants.hardLimits.limits.length];
        for (int i = 0; i < constants.hardLimits.limits.length; i++) {
            logs.LimitSwitches[i] = getLimit(i);
        }
        logs.LimitSwitchHolds = new boolean[constants.hardLimits.limits.length];
        for (int i = 0; i < constants.hardLimits.limits.length; i++) {
            logs.LimitSwitchHolds[i] = limitHolds[i];
        }

        logs.AbsolutePosition = getAbsolutePosition();
        logs.ControlState = controlState.toString();
        logs.ControlType = constants.control.controlConstants.type == ControlType.NONE ? "N/A" : constants.control.controlConstants.type.toString();

        return logs;
    }

    /**
     * A struct-serializable, loggable snapshot of a {@link Controller}'s state at one instant -
     * see {@link Controller#getLogs()}. Every field mirrors one of the controller's getters.
     */
    public static class ControllerLogs implements StructSerializable {
        /** The controller's position at the time of the snapshot; see {@link Controller#getPosition()}. */
        public double Position;
        /** The controller's velocity at the time of the snapshot; see {@link Controller#getVelocity()}. */
        public double Velocity;
        /** The controller's acceleration at the time of the snapshot; see {@link Controller#getAcceleration()}. */
        public double Acceleration;
        /** The controller's percent output at the time of the snapshot; see {@link Controller#getOutput()}. */
        public double Output;
        /** The controller's supply current, in amps; see {@link Controller#getSupplyCurrent()}. */
        public double SupplyCurrent;
        /** The controller's stator current, in amps; see {@link Controller#getStatorCurrent()}. */
        public double StatorCurrent;
        /** The controller's control goal at the time of the snapshot; see {@link Controller#getGoal()}. */
        public double Goal;
        /** Whether the controller was at its goal; see {@link Controller#atPositionGoal()}. */
        public boolean AtPositionGoal;
        /** Whether the controller was at its goal; see {@link Controller#atVelocityGoal()}. */
        public boolean AtVelocityGoal;
        /** Whether any limit switch was clicked; see {@link Controller#getLimit()}. */
        public boolean LimitSwitch;
        /** Per-index limit switch state (fixed size of 5); see {@link Controller#getLimit(int)}. */
        public boolean[] LimitSwitches = new boolean[5];
        /** Per-index limit switch hold state (fixed size of 5); see {@link Controller#runHardLimitTrigger(RealControllerConstants.HardLimits.HardLimit, int, boolean)}. */
        public boolean[] LimitSwitchHolds = new boolean[5];
        /** The CANcoder absolute position, in rotations; see {@link Controller#getAbsolutePosition()}. */
        public double AbsolutePosition;
        /** The {@link Controller.ControlState} the controller was in, as a string. */
        public String ControlState = "";
        /** The configured {@link first.lib.NinjasLib.controllers.constants.ControlConstants.ControlType}, as a string, or {@code "N/A"} if none. */
        public String ControlType = "";

        /**
         * Constructs a fully-populated log snapshot. Prefer {@link Controller#getLogs()} over
         * calling this directly.
         *
         * @param position        see {@link #Position}
         * @param velocity        see {@link #Velocity}
         * @param acceleration    see {@link #Acceleration}
         * @param output          see {@link #Output}
         * @param supplyCurrent   see {@link #SupplyCurrent}
         * @param statorCurrent   see {@link #StatorCurrent}
         * @param goal            see {@link #Goal}
         * @param atPositionGoal  see {@link #AtPositionGoal}
         * @param atVelocityGoal  see {@link #AtVelocityGoal}
         * @param limitSwitch     see {@link #LimitSwitch}
         * @param limitSwitches   see {@link #LimitSwitches}; {@code null} is replaced with a zeroed array of length 5
         * @param limitSwitchHolds see {@link #LimitSwitchHolds}; {@code null} is replaced with a zeroed array of length 5
         * @param absolutePosition see {@link #AbsolutePosition}
         * @param controlState    see {@link #ControlState}
         * @param controlType     see {@link #ControlType}
         */
        public ControllerLogs(double position, double velocity, double acceleration, double output,
                              double supplyCurrent, double statorCurrent, double goal, boolean atPositionGoal, boolean atVelocityGoal,
                              boolean limitSwitch, boolean[] limitSwitches, boolean[] limitSwitchHolds, double absolutePosition,
                              String controlState, String controlType) {
            this.Position = position;
            this.Velocity = velocity;
            this.Acceleration = acceleration;
            this.Output = output;
            this.SupplyCurrent = supplyCurrent;
            this.StatorCurrent = statorCurrent;
            this.Goal = goal;
            this.AtPositionGoal = atPositionGoal;
            this.AtVelocityGoal = atVelocityGoal;
            this.LimitSwitch = limitSwitch;
            this.LimitSwitches = limitSwitches != null ? limitSwitches : new boolean[5];
            this.LimitSwitchHolds = limitSwitchHolds != null ? limitSwitchHolds : new boolean[5];
            this.AbsolutePosition = absolutePosition;
            this.ControlState = controlState;
            this.ControlType = controlType;
        }

        /** Constructs a zeroed/empty log snapshot. */
        public ControllerLogs() {
            this(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, false, false, false, new boolean[5], new boolean[5], 0.0, "", "");
        }

        /** The shared {@link Struct} implementation used to serialize/deserialize {@link ControllerLogs}, e.g. for NetworkTables/log replay. */
        public static final ControllerLogs.ControllerLogsStruct struct = new ControllerLogs.ControllerLogsStruct();

        /** WPILib {@link Struct} (de)serializer for {@link ControllerLogs}, enabling it to be logged and replayed as raw bytes. */
        public static class ControllerLogsStruct implements Struct<ControllerLogs> {

            /** @return {@link ControllerLogs}, the type this struct (de)serializes */
            @Override
            public Class<ControllerLogs> getTypeClass() {
                return ControllerLogs.class;
            }

            /** @return the struct's registered type name, {@code "ControllerLogs"} */
            @Override
            public String getTypeName() {
                return "ControllerLogs";
            }

            /** @return the fixed packed size in bytes of a serialized {@link ControllerLogs} */
            @Override
            public int getSize() {
                int size = 0;
                size += DOUBLE_SIZE; // Position
                size += DOUBLE_SIZE; // Velocity
                size += DOUBLE_SIZE; // Acceleration
                size += DOUBLE_SIZE; // Output
                size += DOUBLE_SIZE; // SupplyCurrent
                size += DOUBLE_SIZE; // StatorCurrent
                size += DOUBLE_SIZE; // Goal
                size += BOOL_SIZE; // AtPositionGoal
                size += BOOL_SIZE; // AtVelocityGoal
                size += BOOL_SIZE; // LimitSwitch
                size += 5 * BOOL_SIZE; // LimitSwitches (Only 5)
                size += 5 * BOOL_SIZE; // LimitSwitchHolds (Only 5)
                size += DOUBLE_SIZE; // AbsolutePosition
                size += 30; // ControlState (30 chars)
                size += 30; // ControlType (30 chars)
                return size;
            }

            /** @return an empty array; {@link ControllerLogs} has no nested struct-typed fields */
            @Override
            public Struct<?>[] getNested() {
                // No nested structs (like Pose2d) are used in this class
                return new Struct<?>[]{};
            }

            /** @return the raw struct schema string describing {@link ControllerLogs}'s field layout */
            @Override
            public String getSchema() {
                return "double Position;double Velocity;double Acceleration;double Output;" +
                        "double SupplyCurrent;double StatorCurrent;double Goal;bool AtPositionGoal;bool AtVelocityGoal;" +
                        "bool LimitSwitch;bool LimitSwitches[5];bool LimitSwitchHolds[5];double AbsolutePosition;" +
                        "char ControlState[30];char ControlType[30]";
            }

            /**
             * Deserializes a {@link ControllerLogs} from its packed struct representation. The
             * {@code ControlState}/{@code ControlType} strings are read as fixed 30-byte fields
             * and trimmed of trailing padding.
             *
             * @param bb the buffer positioned at the start of a packed {@link ControllerLogs}
             * @return the deserialized {@link ControllerLogs}
             */
            @Override
            public ControllerLogs unpack(ByteBuffer bb) {
                ControllerLogs logs = new ControllerLogs();

                logs.Position = bb.getDouble();
                logs.Velocity = bb.getDouble();
                logs.Acceleration = bb.getDouble();
                logs.Output = bb.getDouble();
                logs.SupplyCurrent = bb.getDouble();
                logs.StatorCurrent = bb.getDouble();
                logs.Goal = bb.getDouble();
                logs.AtPositionGoal = bb.get() != 0;
                logs.AtVelocityGoal = bb.get() != 0;
                logs.LimitSwitch = bb.get() != 0;

                logs.LimitSwitches = new boolean[5];
                for (int i = 0; i < 5; i++) {
                    logs.LimitSwitches[i] = bb.get() != 0;
                }
                logs.LimitSwitchHolds = new boolean[5];
                for (int i = 0; i < 5; i++) {
                    logs.LimitSwitchHolds[i] = bb.get() != 0;
                }

                logs.AbsolutePosition = bb.getDouble();

                // Unpack 30-byte String for ControlState
                byte[] controlStateBytes = new byte[30];
                bb.get(controlStateBytes);
                logs.ControlState = new String(controlStateBytes).trim();

                // Unpack 30-byte String for ControlType
                byte[] controlTypeBytes = new byte[30];
                bb.get(controlTypeBytes);
                logs.ControlType = new String(controlTypeBytes).trim();

                return logs;
            }

            /**
             * Serializes a {@link ControllerLogs} into its packed struct representation. The
             * {@code ControlState}/{@code ControlType} strings are written as fixed 30-byte
             * fields, truncated or zero-padded to fit; a {@code null} array or string is treated
             * as empty.
             *
             * @param bb    the buffer to write the packed bytes into
             * @param value the log snapshot to serialize
             */
            @Override
            public void pack(ByteBuffer bb, ControllerLogs value) {
                bb.putDouble(value.Position);
                bb.putDouble(value.Velocity);
                bb.putDouble(value.Acceleration);
                bb.putDouble(value.Output);
                bb.putDouble(value.SupplyCurrent);
                bb.putDouble(value.StatorCurrent);
                bb.putDouble(value.Goal);
                bb.put((byte) (value.AtPositionGoal ? 1 : 0));
                bb.put((byte) (value.AtVelocityGoal ? 1 : 0));
                bb.put((byte) (value.LimitSwitch ? 1 : 0));

                // Pack boolean array safely up to 5 elements
                for (int i = 0; i < 5; i++) {
                    boolean val = (value.LimitSwitches != null && i < value.LimitSwitches.length)
                            ? value.LimitSwitches[i] : false;
                    bb.put((byte) (val ? 1 : 0));
                }
                for (int i = 0; i < 5; i++) {
                    boolean val = (value.LimitSwitchHolds != null && i < value.LimitSwitchHolds.length)
                        ? value.LimitSwitchHolds[i] : false;
                    bb.put((byte) (val ? 1 : 0));
                }

                bb.putDouble(value.AbsolutePosition);

                // Pack String as exactly 30 bytes
                byte[] stateBytes = value.ControlState != null ? value.ControlState.getBytes() : new byte[0];
                for (int i = 0; i < 30; i++) {
                    bb.put((byte) (i < stateBytes.length ? stateBytes[i] : 0));
                }

                // Pack String as exactly 30 bytes
                byte[] typeBytes = value.ControlType != null ? value.ControlType.getBytes() : new byte[0];
                for (int i = 0; i < 30; i++) {
                    bb.put((byte) (i < typeBytes.length ? typeBytes[i] : 0));
                }
            }

            /** @return {@code false}; {@link ControllerLogs} instances are mutable */
            @Override
            public boolean isImmutable() {
                return false;
            }
        }
    }
}

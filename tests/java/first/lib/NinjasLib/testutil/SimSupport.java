package first.lib.NinjasLib.testutil;

import java.util.function.BooleanSupplier;

import com.ctre.phoenix6.unmanaged.Unmanaged;

import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.PortsJNI;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * Shared setup for tests that need WPILib's simulated HAL or CTRE's Phoenix 6 simulation.
 * <p>
 * Call {@link #start()} first (e.g. from {@code @BeforeAll}). Simulated devices live for the whole
 * test JVM, so every test gets fresh CAN IDs and DIO channels from the allocators here instead of
 * reusing a device another test already configured.
 */
public final class SimSupport {
    private static boolean started = false;
    private static int nextTalonFXId = 1;
    private static int nextCANcoderId = 1;
    private static int nextDioChannel = 0;

    /** Phoenix 6 device IDs go from 0 to 62. */
    private static final int MAX_CAN_ID = 62;

    private SimSupport() {}

    /** Starts the simulated HAL and enables the simulated robot (Phoenix only drives motors while enabled). */
    public static synchronized void start() {
        if (started)
            return;

        if (!HAL.initialize())
            throw new IllegalStateException("The WPILib HAL failed to initialize in simulation");

        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        Unmanaged.feedEnable(1000);

        started = true;
    }

    /** Waits about 100 ms so the Phoenix simulation sends new status frames. */
    public static void settle() {
        settle(0.1);
    }

    /**
     * Waits while keeping the Phoenix devices enabled. Phoenix simulation runs on its own thread, so
     * a command or sim input only shows up in the device's status signals after a short time.
     *
     * @param seconds how long to wait
     */
    public static void settle(double seconds) {
        double end = Timer.getTimestamp() + seconds;
        while (Timer.getTimestamp() < end) {
            Unmanaged.feedEnable(100);
            Timer.delay(0.01);
        }
    }

    /** @return a TalonFX CAN ID no other test has used */
    /**
     * Keeps the simulated devices enabled and polls until {@code condition} holds or
     * {@code timeoutSeconds} pass, since Phoenix simulation updates asynchronously. Returns quietly
     * on timeout: the test's own assertion then reports the value it actually saw.
     */
    public static void waitUntil(BooleanSupplier condition, double timeoutSeconds) {
        double end = Timer.getTimestamp() + timeoutSeconds;
        while (!condition.getAsBoolean() && Timer.getTimestamp() < end) {
            Unmanaged.feedEnable(100);
            Timer.delay(0.01);
        }
    }

    /** {@link #waitUntil(BooleanSupplier, double)} with a 2 second timeout. */
    public static void waitUntil(BooleanSupplier condition) {
        waitUntil(condition, 2);
    }

    /**
     * Cancels every scheduled command and unregisters every subsystem, so a test starts with an
     * empty {@link CommandScheduler} (it is a JVM-wide singleton).
     */
    public static void resetScheduler() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
    }

    /** Runs the {@link CommandScheduler} once, like one robot loop. */
    public static void runScheduler() {
        CommandScheduler.getInstance().run();
    }

    /** Runs the {@link CommandScheduler} {@code loops} times. */
    public static void runScheduler(int loops) {
        for (int i = 0; i < loops; i++)
            CommandScheduler.getInstance().run();
    }

    /** Freezes the simulated clock, so only {@link #stepTime(double)} moves it. */
    public static void pauseTime() {
        SimHooks.pauseTiming();
    }

    /** Moves the paused simulated clock forward. */
    public static void stepTime(double seconds) {
        SimHooks.stepTiming(seconds);
    }

    /** Lets the simulated clock run with real time again. */
    public static void resumeTime() {
        SimHooks.resumeTiming();
    }

    public static synchronized int nextTalonFXId() {
        if (nextTalonFXId > MAX_CAN_ID)
            throw new IllegalStateException("Ran out of TalonFX CAN IDs: tests create more than " + MAX_CAN_ID + " TalonFXs");
        return nextTalonFXId++;
    }

    /** @return a CANcoder CAN ID no other test has used */
    public static synchronized int nextCANcoderId() {
        if (nextCANcoderId > MAX_CAN_ID)
            throw new IllegalStateException("Ran out of CANcoder CAN IDs: tests create more than " + MAX_CAN_ID + " CANcoders");
        return nextCANcoderId++;
    }

    /** @return a DIO channel no other test has used (a channel can only be opened once per JVM) */
    public static synchronized int nextDioChannel() {
        int available = PortsJNI.getNumSmartIo();
        if (nextDioChannel >= available)
            throw new IllegalStateException("Ran out of simulated DIO channels: only " + available + " exist");
        return nextDioChannel++;
    }
}

package first.lib.NinjasLib.controllers;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Field;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.TalonFXSimState;

import first.lib.NinjasLib.controllers.constants.ControlConstants.ControlType;
import first.lib.NinjasLib.controllers.constants.RealControllerConstants;
import first.lib.NinjasLib.testutil.SimSupport;

/**
 * {@link TalonFXIO} against CTRE's TalonFX simulation: a real {@link TalonFX} object talks to a
 * simulated device, and the test drives the "physics" through {@link TalonFXSimState}. Every test
 * uses fresh CAN IDs, since simulated devices live for the whole test JVM.
 */
class TalonFXIOTest {
    private static final double VOLTAGE_TOLERANCE = 0.3;
    private static final double TOLERANCE = 1e-3;
    /** Simulated position/velocity signals are quantized, so they're compared more loosely. */
    private static final double SENSOR_TOLERANCE = 0.01;

    @BeforeAll
    static void startSim() {
        SimSupport.start();
    }

    private static RealControllerConstants constants() {
        RealControllerConstants constants = new RealControllerConstants();
        constants.base.main.id = SimSupport.nextTalonFXId();
        return constants;
    }

    private static TalonFXSimState sim(TalonFXIO io) {
        TalonFXSimState sim = io.getController().getSimState();
        sim.setSupplyVoltage(12);
        return sim;
    }

    /** The voltage the TalonFX reports applying, in its own (inversion-adjusted) frame. */
    private static double motorVoltage(TalonFXIO io) {
        return io.getController().getMotorVoltage().refresh().getValueAsDouble();
    }

    private static void assertOk(StatusCode code) {
        assertTrue(code.isOK(), "Phoenix returned " + code);
    }

    // The simulated rotor never spins on its own, so the motor is stalled and its stator current is
    // about V / R. With the default 80 A stator limit that caps the voltage near 2 V, so the output
    // tests stay at 10% (1.2 V).

    @Test
    void percentOutputDrivesTheMotor() {
        TalonFXIO io = new TalonFXIO(constants());
        sim(io);

        io.applyPercent(0.1);
        SimSupport.waitUntil(() -> Math.abs(motorVoltage(io) - 1.2) < VOLTAGE_TOLERANCE);

        assertEquals(0.1, io.getOutput(), 0.02);
        assertEquals(1.2, motorVoltage(io), VOLTAGE_TOLERANCE, "10% output at 12 V is 1.2 V");
        DutyCycleOut request = assertInstanceOf(DutyCycleOut.class, io.getController().getAppliedControl());
        assertEquals(0.1, request.Output, TOLERANCE);
    }

    @Test
    void statorCurrentLimitCapsAStalledMotor() {
        RealControllerConstants constants = constants();
        constants.base.statorCurrentLimit = 40;
        TalonFXIO io = new TalonFXIO(constants);
        sim(io);

        io.applyPercent(0.5);
        SimSupport.waitUntil(() -> Math.abs(io.getStatorCurrent() - 40) < 2);

        assertEquals(40, io.getStatorCurrent(), 2, "the stalled motor draws exactly the stator limit");
        assertTrue(motorVoltage(io) < 5, "the limit cuts the 6 V a 50% output would apply, got " + motorVoltage(io));
    }

    @Test
    void percentOutputCarriesTheFocSetting() {
        RealControllerConstants constants = constants();
        constants.control.enableFOC = false;
        TalonFXIO io = new TalonFXIO(constants);

        io.applyPercent(0.2);

        assertFalse(assertInstanceOf(DutyCycleOut.class, io.getController().getAppliedControl()).EnableFOC);
    }

    @Test
    void invertingFlipsTheDirectionTheMotorSpins() {
        TalonFXIO normal = new TalonFXIO(constants());
        RealControllerConstants invertedConstants = constants();
        invertedConstants.base.main.inverted = true;
        TalonFXIO inverted = new TalonFXIO(invertedConstants);
        TalonFXSimState normalSim = sim(normal);
        TalonFXSimState invertedSim = sim(inverted);

        normal.applyPercent(0.1);
        inverted.applyPercent(0.1);
        SimSupport.waitUntil(() -> Math.abs(Math.abs(normalSim.getMotorVoltage()) - 1.2) < VOLTAGE_TOLERANCE
            && Math.abs(Math.abs(invertedSim.getMotorVoltage()) - 1.2) < VOLTAGE_TOLERANCE);

        double normalVoltage = normalSim.getMotorVoltage();
        double invertedVoltage = invertedSim.getMotorVoltage();
        assertEquals(1.2, Math.abs(normalVoltage), VOLTAGE_TOLERANCE);
        assertEquals(-normalVoltage, invertedVoltage, VOLTAGE_TOLERANCE, "the same command spins the rotor the other way");
    }

    @Test
    void positionAndVelocityAreInMechanismUnits() {
        // gearRatio / conversionFactor = 10 / 2 = 5 rotor rotations per mechanism unit
        RealControllerConstants normalConstants = constants();
        normalConstants.control.gearRatio = 10;
        normalConstants.control.conversionFactor = 2;
        RealControllerConstants invertedConstants = constants();
        invertedConstants.control.gearRatio = 10;
        invertedConstants.control.conversionFactor = 2;
        invertedConstants.base.main.inverted = true;
        TalonFXIO normal = new TalonFXIO(normalConstants);
        TalonFXIO inverted = new TalonFXIO(invertedConstants);

        for (TalonFXIO io : new TalonFXIO[] {normal, inverted}) {
            TalonFXSimState sim = sim(io);
            assertOk(sim.setRawRotorPosition(15));
            assertOk(sim.setRotorVelocity(20));
        }
        SimSupport.waitUntil(() -> Math.abs(Math.abs(normal.getPosition()) - 3) < SENSOR_TOLERANCE
            && Math.abs(Math.abs(inverted.getVelocity()) - 4) < SENSOR_TOLERANCE);

        assertEquals(3, Math.abs(normal.getPosition()), SENSOR_TOLERANCE, "15 rotor rotations / 5");
        assertEquals(4, Math.abs(normal.getVelocity()), SENSOR_TOLERANCE, "20 rotor rotations per second / 5");
        assertEquals(-normal.getPosition(), inverted.getPosition(), SENSOR_TOLERANCE, "inversion flips the position");
        assertEquals(-normal.getVelocity(), inverted.getVelocity(), SENSOR_TOLERANCE, "inversion flips the velocity");
    }

    @Test
    void setEncoderOverwritesThePosition() {
        RealControllerConstants constants = constants();
        constants.control.gearRatio = 4;
        TalonFXIO io = new TalonFXIO(constants);
        TalonFXSimState sim = sim(io);
        sim.setRawRotorPosition(7);
        SimSupport.waitUntil(() -> Math.abs(Math.abs(io.getPosition()) - 1.75) < SENSOR_TOLERANCE);

        io.setEncoder(2.5);
        SimSupport.waitUntil(() -> Math.abs(io.getPosition() - 2.5) < SENSOR_TOLERANCE);

        assertEquals(2.5, io.getPosition(), SENSOR_TOLERANCE);
    }

    @ParameterizedTest
    @EnumSource(ControlType.class)
    void positionUsesTheRequestForTheControlType(ControlType type) {
        RealControllerConstants constants = constants();
        constants.control.controlConstants.type = type;
        constants.control.enableFOC = false; // the default is true, so false proves the flag is passed on
        TalonFXIO io = new TalonFXIO(constants);
        io.applyPercent(0.1);

        io.applyPosition(1.5);
        ControlRequest applied = io.getController().getAppliedControl();

        switch (type) {
            case PROFILED_PIDF, PROFILE -> {
                MotionMagicVoltage request = assertInstanceOf(MotionMagicVoltage.class, applied);
                assertEquals(1.5, request.Position);
                assertFalse(request.EnableFOC);
            }
            case PIDF -> {
                PositionVoltage request = assertInstanceOf(PositionVoltage.class, applied);
                assertEquals(1.5, request.Position);
                assertFalse(request.EnableFOC);
            }
            case TORQUE_CURRENT -> assertEquals(1.5, assertInstanceOf(PositionTorqueCurrentFOC.class, applied).Position);
            case NONE -> assertInstanceOf(DutyCycleOut.class, applied, "with no control type the position request is ignored");
        }
    }

    @ParameterizedTest
    @EnumSource(ControlType.class)
    void velocityUsesTheRequestForTheControlType(ControlType type) {
        RealControllerConstants constants = constants();
        constants.control.controlConstants.type = type;
        constants.control.enableFOC = false;
        TalonFXIO io = new TalonFXIO(constants);
        io.applyPercent(0.1);

        io.applyVelocity(-4);
        ControlRequest applied = io.getController().getAppliedControl();

        switch (type) {
            case PROFILED_PIDF, PROFILE -> {
                MotionMagicVelocityVoltage request = assertInstanceOf(MotionMagicVelocityVoltage.class, applied);
                assertEquals(-4, request.Velocity);
                assertFalse(request.EnableFOC);
            }
            case PIDF -> {
                VelocityVoltage request = assertInstanceOf(VelocityVoltage.class, applied);
                assertEquals(-4, request.Velocity);
                assertFalse(request.EnableFOC);
            }
            case TORQUE_CURRENT -> assertEquals(-4, assertInstanceOf(VelocityTorqueCurrentFOC.class, applied).Velocity);
            case NONE -> assertInstanceOf(DutyCycleOut.class, applied, "with no control type the velocity request is ignored");
        }
    }

    @Test
    void stopReplacesTheRunningRequest() {
        TalonFXIO io = new TalonFXIO(constants());
        sim(io);
        io.applyPercent(0.1);
        SimSupport.waitUntil(() -> Math.abs(motorVoltage(io)) > 1);

        io.stop();
        SimSupport.waitUntil(() -> Math.abs(motorVoltage(io)) < VOLTAGE_TOLERANCE);

        assertFalse(io.getController().getAppliedControl() instanceof DutyCycleOut, "stop must replace the duty cycle request");
        assertEquals(0, motorVoltage(io), VOLTAGE_TOLERANCE);
    }

    @Test
    void configurationIsAppliedToTheDevice() {
        RealControllerConstants constants = constants();
        constants.softLimits.min = -1;
        constants.softLimits.max = 4;
        constants.base.supplyCurrentLimit = 30;
        constants.base.statorCurrentLimit = 60;
        constants.base.isBrakeMode = true;
        constants.base.main.inverted = true;
        constants.control.gearRatio = 12;
        constants.control.conversionFactor = 3;
        constants.control.controlConstants.P = 1.5;
        constants.control.controlConstants.I = 0.1;
        constants.control.controlConstants.D = 0.2;
        constants.control.controlConstants.S = 0.3;
        constants.control.controlConstants.V = 0.4;
        constants.control.controlConstants.A = 0.05;
        constants.control.controlConstants.G = 0.6;
        constants.control.controlConstants.cruiseVelocity = 3;
        constants.control.controlConstants.acceleration = 6;
        constants.control.controlConstants.jerk = 30;
        TalonFX motor = new TalonFXIO(constants).getController();

        SoftwareLimitSwitchConfigs softLimits = new SoftwareLimitSwitchConfigs();
        CurrentLimitsConfigs currentLimits = new CurrentLimitsConfigs();
        MotorOutputConfigs motorOutput = new MotorOutputConfigs();
        FeedbackConfigs feedback = new FeedbackConfigs();
        Slot0Configs slot0 = new Slot0Configs();
        MotionMagicConfigs motionMagic = new MotionMagicConfigs();
        assertOk(motor.getConfigurator().refresh(softLimits));
        assertOk(motor.getConfigurator().refresh(currentLimits));
        assertOk(motor.getConfigurator().refresh(motorOutput));
        assertOk(motor.getConfigurator().refresh(feedback));
        assertOk(motor.getConfigurator().refresh(slot0));
        assertOk(motor.getConfigurator().refresh(motionMagic));

        assertTrue(softLimits.ForwardSoftLimitEnable);
        assertTrue(softLimits.ReverseSoftLimitEnable);
        assertEquals(4, softLimits.ForwardSoftLimitThreshold, TOLERANCE);
        assertEquals(-1, softLimits.ReverseSoftLimitThreshold, TOLERANCE);

        assertTrue(currentLimits.SupplyCurrentLimitEnable);
        assertTrue(currentLimits.StatorCurrentLimitEnable);
        assertEquals(30, currentLimits.SupplyCurrentLimit, TOLERANCE);
        assertEquals(60, currentLimits.StatorCurrentLimit, TOLERANCE);

        assertEquals(NeutralModeValue.Brake, motorOutput.NeutralMode);
        assertEquals(InvertedValue.CounterClockwise_Positive, motorOutput.Inverted);

        assertEquals(4, feedback.SensorToMechanismRatio, TOLERANCE, "gearRatio / conversionFactor = 12 / 3");

        assertEquals(1.5, slot0.kP, TOLERANCE);
        assertEquals(0.1, slot0.kI, TOLERANCE);
        assertEquals(0.2, slot0.kD, TOLERANCE);
        assertEquals(0.3, slot0.kS, TOLERANCE);
        assertEquals(0.4, slot0.kV, TOLERANCE);
        assertEquals(0.05, slot0.kA, TOLERANCE);
        assertEquals(0.6, slot0.kG, TOLERANCE);

        assertEquals(3, motionMagic.MotionMagicCruiseVelocity, TOLERANCE);
        assertEquals(6, motionMagic.MotionMagicAcceleration, TOLERANCE);
        assertEquals(30, motionMagic.MotionMagicJerk, TOLERANCE);
    }

    @Test
    void defaultConfigurationHasNoSoftLimitsAndCoastsWhenAsked() {
        RealControllerConstants constants = constants();
        constants.base.isBrakeMode = false;
        TalonFX motor = new TalonFXIO(constants).getController();

        SoftwareLimitSwitchConfigs softLimits = new SoftwareLimitSwitchConfigs();
        MotorOutputConfigs motorOutput = new MotorOutputConfigs();
        assertOk(motor.getConfigurator().refresh(softLimits));
        assertOk(motor.getConfigurator().refresh(motorOutput));

        assertFalse(softLimits.ForwardSoftLimitEnable, "an infinite max means no forward soft limit");
        assertFalse(softLimits.ReverseSoftLimitEnable, "an infinite min means no reverse soft limit");
        assertEquals(NeutralModeValue.Coast, motorOutput.NeutralMode);
        assertEquals(InvertedValue.Clockwise_Positive, motorOutput.Inverted);
    }

    @Test
    void followersFollowTheMainMotor() throws ReflectiveOperationException {
        RealControllerConstants constants = constants();
        int alignedId = SimSupport.nextTalonFXId();
        int opposedId = SimSupport.nextTalonFXId();
        constants.base.followers = new RealControllerConstants.Base.SimpleControllerConstants[] {
            new RealControllerConstants.Base.SimpleControllerConstants(alignedId, false),
            new RealControllerConstants.Base.SimpleControllerConstants(opposedId, true)
        };
        TalonFXIO io = new TalonFXIO(constants);

        Field field = TalonFXIO.class.getDeclaredField("followers");
        field.setAccessible(true);
        TalonFX[] followers = (TalonFX[]) field.get(io);

        assertEquals(2, followers.length);
        assertEquals(alignedId, followers[0].getDeviceID());
        assertEquals(opposedId, followers[1].getDeviceID());

        Follower aligned = assertInstanceOf(Follower.class, followers[0].getAppliedControl());
        Follower opposed = assertInstanceOf(Follower.class, followers[1].getAppliedControl());
        assertEquals(constants.base.main.id, aligned.LeaderID);
        assertEquals(constants.base.main.id, opposed.LeaderID);
        assertEquals(MotorAlignmentValue.Aligned, aligned.MotorAlignment);
        assertEquals(MotorAlignmentValue.Opposed, opposed.MotorAlignment);
    }
}

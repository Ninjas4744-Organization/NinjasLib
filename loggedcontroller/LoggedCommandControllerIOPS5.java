package first.lib.NinjasLib.loggedcontroller;

import org.wpilib.driverstation.DualSenseController;

/**
 * {@link LoggedCommandControllerIO} implementation for a PlayStation 5 (DualSense) controller,
 * backed by a {@link DualSenseController}. The Xbox-named fields ({@code A}/{@code B}/{@code X}/
 * {@code Y}, {@code back}/{@code start}) are filled in from their PS5 equivalents so this
 * controller can be swapped in wherever a {@link LoggedCommandControllerIOXbox} is expected.
 * <p>
 * 2027 note: the SystemCore driver station reports L2/R2 only as axes, so {@code L2}/{@code R2}
 * are treated as pressed once their axis exceeds {@link #TRIGGER_THRESHOLD}, the same as the Xbox IO.
 */
public class LoggedCommandControllerIOPS5 implements LoggedCommandControllerIO {
    /** Trigger axis value above which {@code L2}/{@code R2} count as pressed. */
    public static final double TRIGGER_THRESHOLD = 0.7;

    private final DualSenseController controller;

    /**
     * Creates a PS5 controller IO bound to the given driver station port.
     *
     * @param port the driver station USB port the controller is plugged into
     */
    public LoggedCommandControllerIOPS5(int port) {
        controller = new DualSenseController(port);
    }

    /**
     * Reads the current state of every button, D-pad direction, and axis from the underlying
     * {@link DualSenseController}.
     *
     * @return the latest {@link LoggedCommandControllerIOInputs}
     */
    @Override
    public LoggedCommandControllerIOInputs update() {
        LoggedCommandControllerIOInputs inputs = new LoggedCommandControllerIOInputs();

        // Face buttons
        inputs.cross = controller.getCrossButton();
        inputs.circle = controller.getCircleButton();
        inputs.square = controller.getSquareButton();
        inputs.triangle = controller.getTriangleButton();

        // Face buttons XBOX
        inputs.A = inputs.cross;
        inputs.B = inputs.circle;
        inputs.X = inputs.square;
        inputs.Y = inputs.triangle;

        // D-Pad
        inputs.povUp = controller.getDpadUpButton();
        inputs.povRight = controller.getDpadRightButton();
        inputs.povDown = controller.getDpadDownButton();
        inputs.povLeft = controller.getDpadLeftButton();

        // Stick buttons
        inputs.L3 = controller.getL3Button();
        inputs.R3 = controller.getR3Button();

        // Bumpers
        inputs.L1 = controller.getL1Button();
        inputs.R1 = controller.getR1Button();

        // Axes (joysticks and triggers)
        inputs.leftX = controller.getLeftX();
        inputs.leftY = controller.getLeftY();
        inputs.rightX = controller.getRightX();
        inputs.rightY = controller.getRightY();
        inputs.L2Axis = controller.getL2();
        inputs.R2Axis = controller.getR2();

        // Triggers (as digital buttons)
        inputs.L2 = inputs.L2Axis > TRIGGER_THRESHOLD;
        inputs.R2 = inputs.R2Axis > TRIGGER_THRESHOLD;

        // Options / System
        inputs.create = controller.getCreateButton();   // left of touchpad
        inputs.options = controller.getOptionsButton(); // right of touchpad
        inputs.ps = controller.getPSButton();
        inputs.touchpad = controller.getTouchpadButton();

        // Options / System XBOX
        inputs.back = inputs.create;
        inputs.start = inputs.options;

        return inputs;
    }
}

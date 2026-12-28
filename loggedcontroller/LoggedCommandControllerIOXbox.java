package first.lib.NinjasLib.loggedcontroller;

import org.wpilib.driverstation.XboxController;

/**
 * {@link LoggedCommandControllerIO} implementation for an Xbox controller, backed by an
 * {@link XboxController}. The PlayStation-named fields ({@code cross}/{@code circle}/
 * {@code square}/{@code triangle}, {@code create}/{@code options}) are filled in from their Xbox
 * equivalents so this controller can be swapped in wherever a {@link LoggedCommandControllerIOPS5}
 * is expected. {@code ps} and {@code touchpad} have no Xbox equivalent and are always
 * {@code false}; the trigger axes are treated as pressed (as {@code L2}/{@code R2}) once they
 * exceed {@link LoggedCommandControllerIOPS5#TRIGGER_THRESHOLD}.
 * <p>
 * 2027 note: the Back/Start buttons are called View/Menu in WPILib 2027 and are still logged as
 * {@code back}/{@code start}.
 */
public class LoggedCommandControllerIOXbox implements LoggedCommandControllerIO {
    private final XboxController controller;

    /**
     * Creates an Xbox controller IO bound to the given driver station port.
     *
     * @param port the driver station USB port the controller is plugged into
     */
    public LoggedCommandControllerIOXbox(int port) {
        controller = new XboxController(port);
    }

    /**
     * Reads the current state of every button, D-pad direction, and axis from the underlying
     * {@link XboxController}.
     *
     * @return the latest {@link LoggedCommandControllerIOInputs}
     */
    @Override
    public LoggedCommandControllerIOInputs update() {
        LoggedCommandControllerIOInputs inputs = new LoggedCommandControllerIOInputs();

        // Face buttons XBOX
        inputs.A = controller.getAButton();
        inputs.B = controller.getBButton();
        inputs.X = controller.getXButton();
        inputs.Y = controller.getYButton();

        // Face buttons
        inputs.cross = inputs.A;
        inputs.circle = inputs.B;
        inputs.square = inputs.X;
        inputs.triangle = inputs.Y;

        // D-Pad
        inputs.povUp = controller.getDpadUpButton();
        inputs.povRight = controller.getDpadRightButton();
        inputs.povDown = controller.getDpadDownButton();
        inputs.povLeft = controller.getDpadLeftButton();

        // Stick buttons
        inputs.L3 = controller.getLeftStickButton();
        inputs.R3 = controller.getRightStickButton();

        // Bumpers
        inputs.L1 = controller.getLeftBumperButton();
        inputs.R1 = controller.getRightBumperButton();

        // Axes (joysticks and triggers)
        inputs.leftX = controller.getLeftX();
        inputs.leftY = controller.getLeftY();
        inputs.rightX = controller.getRightX();
        inputs.rightY = controller.getRightY();
        inputs.L2Axis = controller.getLeftTrigger();
        inputs.R2Axis = controller.getRightTrigger();

        // Triggers (as digital buttons)
        inputs.L2 = inputs.L2Axis > LoggedCommandControllerIOPS5.TRIGGER_THRESHOLD;
        inputs.R2 = inputs.R2Axis > LoggedCommandControllerIOPS5.TRIGGER_THRESHOLD;

        // Options / System XBOX
        inputs.back = controller.getViewButton();   // left of the Xbox button
        inputs.start = controller.getMenuButton();  // right of the Xbox button

        // Options / System
        inputs.create = inputs.back;
        inputs.options = inputs.start;
        inputs.ps = false;
        inputs.touchpad = false;

        return inputs;
    }
}

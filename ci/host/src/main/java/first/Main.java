package first;

import org.wpilib.framework.RobotBase;

/** Entry point of the CI host project. It only exists so NinjasLib builds; nothing runs it. */
public final class Main {
  private Main() {}

  public static void main(String... args) {
    RobotBase.startRobot(first.robot.Robot::new);
  }
}

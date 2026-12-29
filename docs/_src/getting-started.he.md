# איך מתחילים

## התקנה

NinjasLib מופצת כקוד מקור, לא כחבילת Maven - מוסיפים אותה לפרויקט הרובוט כ-git submodule והיא
מתקמפלת יחד עם הקוד שלכם.

1. משורש פרויקט הרובוט, הוסיפו את ה-submodule תחת תיקיית `first.lib`:

    ```bash
    git submodule add https://github.com/Ninjas4744-Organization/NinjasLib.git src/main/java/first/lib/NinjasLib
    ```

2. NinjasLib תלויה בכמה vendor libraries של WPILib, ובספריית Java פשוטה אחת. ודאו שבפרויקט שלכם
   מותקנים ה-vendordeps האלה בגרסת 2027 (דרך הפקודה "Manage Vendor Libraries" ב-VS Code של WPILib, או על ידי
   הכנסת קבצי ה-JSON לתיקיית `vendordeps/`):

    - `CommandsV2`
    - `Phoenix6` (CTRE TalonFX/Pigeon2/CANcoder)
    - `REVLib` (REV SparkMax) - רק אם משתמשים ב-`SparkMaxIO`
    - `StudicaLib` (NavX) - רק אם משתמשים בגירוסקופ NavX
    - `PathplannerLib` (גרסת SystemCore alpha) - רק אם משתמשים ב-`NinjasAutoBuilder` / אוטונומי לסוורב
    - `DogLog` - התיעוד של NinjasLib (`NinjasLogger`) בנוי ישירות מעליה

    הספריות הבאות עדיין לא זמינות ל-WPILib 2027 alpha, ולכן הן מוחרגות מה-build בבלוק `sourceSets`
    שב-`build.gradle`:

    - `Phoenix5` (CTRE TalonSRX/VictorSPX). `TalonSRXIO`/`VictorSPXIO` נטענות ב-reflection, כך שיצירת
      בקר כזה זורקת שגיאה ברורה עד שמחזירים אותן.
    - `photonlib` (PhotonVision). מצלמות Photon מדולגות עם אזהרה בלוג; מצלמות Limelight עובדות כרגיל.

    כדי להחזיר אחת מהן כשתצא גרסת 2027, מוסיפים את ה-vendordep שלה ומוחקים את השורות שלה מרשימת
    ה-`exclude`.

3. NinjasLib גם צריכה תלות Java פשוטה אחת שאינה vendordep - להוסיף אותה ישירות ל-`build.gradle`:

    ```groovy
    dependencies {
        implementation 'org.jgrapht:jgrapht-core:1.5.2' // בשימוש ב-StateMachineBase
    }
    ```

4. הריצו build. אם משהו חסר, שגיאת הקומפילציה תצביע על המחלקה הספציפית, מה שיגיד לכם איזה
   vendordep דילגתם עליו.

## הצורה של רובוט מבוסס NinjasLib

NinjasLib לא כופה מבנה פרויקט - אתם עדיין כותבים מחלקות `SubsystemBase` ו-`Command` רגילות. אבל
המודולים המרכזיים שלה (`Swerve`, `SwerveController`, `Vision`) הם **סינגלטונים** עם `periodic()`
משלהם שצריך לרוץ בכל לולאה, אז הדרך האידיומטית להשתמש בהם היא **להחזיק אחד מהם בתוך תת-מערכת
משלכם**, במקום לבנות אותם חופשיים ב-`RobotContainer`. הבנאי של תת-המערכת שלכם בונה ורושם את
הסינגלטון, וה-`periodic()` שלה מפעיל אותו - בדיוק כמו שהיא הייתה עושה עבור `Controller` או כל חלק
אחר של חומרה שהיא מחזיקה.

שתי תת-מערכות עולות כמעט בכל רובוט מבוסס NinjasLib: תת-מערכת הינע שעוטפת את
`Swerve`/`SwerveController`, ותת-מערכת ראייה שעוטפת את `Vision`. הראשונה היא באופן טבעי
[מכונת מצבים](guides/state-machine.md) - נהיגה פירושה להיות במדויק ב"מצב" אחד בכל רגע (בשליטת נהג,
עוקב אחר מסלול אוטונומי, מכוון למטרה, ...) - אז היא משתתפת במכונת
המצבים של הרובוט דרך `StateSubsystem`:

```java
public enum RobotStates { UNKNOWN, DRIVER, AUTO }

public class SwerveSubsystem extends SubsystemBase implements StateSubsystem<RobotStates> {

    private final DoubleSupplier driverLeftX, driverLeftY, driverRightX, driverRightY;
    private SwerveSpeeds autoInput = new SwerveSpeeds();

    public SwerveSubsystem(DoubleSupplier driverLeftX, DoubleSupplier driverLeftY,
                            DoubleSupplier driverRightX, DoubleSupplier driverRightY) {
        this.driverLeftX = driverLeftX;
        this.driverLeftY = driverLeftY;
        this.driverRightX = driverRightX;
        this.driverRightY = driverRightY;

        // תת-המערכת הזאת מחזיקה את Swerve ו-SwerveController: היא בונה אותם פעם אחת, כאן.
        Swerve.setInstance(new Swerve(SubsystemConstants.kSwerve));
        SwerveController.setInstance(new SwerveController(SubsystemConstants.kSwerveController));
        SwerveController.get().setChannel("Driver");
    }

    @Override
    public void defineStates(StateMachineBase<RobotStates> machine) {
        // While in a mode, claim the channel and keep feeding SwerveController.
        machine.addStateCommand(RobotStates.DRIVER, Commands.sequence(
            Commands.runOnce(() -> SwerveController.get().setChannel("Driver")),
            Commands.run(() -> SwerveController.get().setControl(getDriverInput(), "Driver"))));
        machine.addStateCommand(RobotStates.AUTO, Commands.sequence(
            Commands.runOnce(() -> SwerveController.get().setChannel("Auto")),
            Commands.run(() -> SwerveController.get().setControl(autoInput, "Auto"))));
    }

    private SwerveSpeeds getDriverInput() {
        return new SwerveSpeeds(driverLeftY.getAsDouble(), driverLeftX.getAsDouble(),
            driverRightX.getAsDouble(), GeneralConstants.Swerve.kDriverFieldRelative);
    }

    /** נקרא על ידי PathPlanner/NinjasAutoBuilder בזמן שמסלול אוטונומי רץ. */
    public void setAutoInput(ChassisVelocities speeds) {
        autoInput = new SwerveSpeeds(speeds, false);
    }

    @Override
    public void periodic() {
        SwerveController.get().periodic(); // מפעיל גם את Swerve.periodic(), שמזין את RobotPose
    }
}
```

```java
// RobotContainer
StateMachineBase<RobotStates> machine = StateMachineBase.getInstance(RobotStates.class);
machine.addOmniEdge(RobotStates.DRIVER);
machine.addOmniEdge(RobotStates.AUTO);
swerveSubsystem.defineStates(machine);
```

קראו ל־`machine.changeStateForce(RobotStates.DRIVER)` ב־`teleopInit()` ול־`machine.changeStateForce(RobotStates.AUTO)`
ב־`autonomousInit()`. זו גרסה מקוצרת בכוונה: ראו [מכונות מצבים](guides/state-machine.md) להסבר על מצבים,
קשתות ופקודות מצב, ואת [שילדת סוורב](guides/swerve.md) לכל מה ש־`Swerve`/`SwerveController` מציעים. כל
המצבים חולקים את שער הערוצים של `SwerveController`, כך שבדיוק אחד מהם נוהג בכל רגע.

`Vision` לא צריכה להיות מכונת מצבים - `SubsystemBase` פשוטה שמחזיקה אותה ומזינה את `RobotPose`
בכל לולאה מספיקה:

```java
public class VisionSubsystem extends SubsystemBase {
    public VisionSubsystem() {
        Vision.setInstance(new Vision(SubsystemConstants.kVision));
    }

    @Override
    public void periodic() {
        Vision.get().periodic();

        for (VisionOutput output : Vision.get().getVisionOutputs())
            RobotPose.get().addVisionUpdate(output, Timer.getTimestamp());
    }
}
```

`RobotPose` עצמה לא מוחזקת על ידי אף אחת מתת-המערכות - אין לה `periodic()` משלה (`Swerve` מזינה
אותה אודומטריה ישירות מתוך ה-`periodic()` שלה), אז הכי פשוט לבנות אותה פעם אחת ב-`RobotContainer`,
יחד עם תת-המערכות שלכם:

```java
public class RobotContainer {
    private final SwerveSubsystem swerveSubsystem;
    private final VisionSubsystem visionSubsystem;

    public RobotContainer() {
        swerveSubsystem = new SwerveSubsystem(
            driverController::getLeftX, driverController::getLeftY,
            driverController::getRightX, driverController::getRightY);

        RobotPose.setInstance(new RobotPose(
            SubsystemConstants.kSwerve.chassis.kinematics,
            VisionStrengthCalculator.ninjasFunction(() -> odometryDrift),
            output -> output.ambiguity < 0.2
        ));

        visionSubsystem = new VisionSubsystem();

        // ... בונים את שאר תת-המערכות שלכם כרגיל
    }
}
```

כיוון ש-`SwerveSubsystem` ו-`VisionSubsystem` הן `SubsystemBase` (וגם `StateMachineBase` היא
כזאת), ה-`CommandScheduler` של WPILib כבר קורא ל-`periodic()` שלהן בכל לולאה אוטומטית ברגע שהן
נבנות - אין צריך לקרוא ל-`Swerve.get().periodic()`/`Vision.get().periodic()` בעצמכם מתוך
`Robot.robotPeriodic()`; זאת בדיוק הסיבה שה-`periodic()` של כל תת-מערכת למעלה קורא למודול שהיא
מחזיקה.

כל אחד מהסינגלטונים של `Swerve`/`SwerveController`/`Vision`/`RobotPose` בטוח לדלג עליו לגמרי: אם
אף פעם לא קוראים ל-`setInstance`, קריאה ל-`get()` עדיין מחזירה placeholder מנוטרל במקום לזרוק
חריגה, כך שרובוט בלי ראייה ממוחשבת, למשל, פשוט אף פעם לא בונה `VisionSubsystem`, וקריאה בטעות
ל-`Vision.get()` במקום אחר מתדרדרת בעדינות במקום לקרוס.

## לאן להמשיך

- לנהוג עם הרובוט: [שילדת סוורב](guides/swerve.md)
- להגדיר מנוע/ים של מנגנון: [בקרי מנועים](guides/controllers.md)
- למדל התנהגות של תת-מערכת כמצבים: [מכונות מצבים](guides/state-machine.md)
- לדעת איפה הרובוט נמצא על המגרש: [מיקום וראייה ממוחשבת](guides/localization.md)

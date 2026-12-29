# מכונות מצבים

מכונת המצבים של NinjasLib היא **גרף מכוון של מצבים**. enum מפרט את המצבים, קשתות אומרות איזה מצב יכול
לבוא אחרי איזה, וכל מצב אומר מה החומרה עושה בו.

| מחלקה | מה היא |
|---|---|
| `StateMachine` | מכונת המצבים של הרובוט, דרך מתודות סטטיות כמו `CommandScheduler`. אין מה ליצור. |
| `StateSubsystem<S>` | מחלקת הבסיס של תת־מערכת שאומרת מה היא עושה במצבים. יורשים ממנה במקום מ־`SubsystemBase`. |
| `StateEndCommand` | רצף המתנות, משמש כתנאי ליציאה ממצב. ראו [פקודות](commands.md). |
| `BackgroundCommand` | ה"תא" שבו המכונה מריצה את פקודת המצב הנוכחית. ראו [פקודות](commands.md). |

## הרעיון: הלוגיקה במצבים, לא בקשתות

**קשת לא מכילה פקודות**. המשמעות שלה היא רק "המעבר הזה מותר". כל מה שהרובוט עושה שייך למצב:

| למצב יכולים להיות | מוסיפים עם | משמעות |
|---|---|---|
| פקודת מצב | `addStateCommand` | מה החומרה עושה כדי להגיע למצב ולהישאר בו |
| תנאי הגעה | `addAtState` | איך יודעים שהחומרה הגיעה |
| סוף מצב | `addStateEnd` | מתי לצאת מהמצב לבד, ולאן |

כותבים כל התנהגות פעם אחת לכל מצב, במקום פעם אחת לכל קשת. דרך חדשה להיכנס למצב היא שורת `addEdge` אחת.

```mermaid
stateDiagram-v2
    [*] --> UNKNOWN
    UNKNOWN --> IDLE
    IDLE --> INTAKE
    INTAKE --> IDLE: has piece
    IDLE --> PREPARE
    PREPARE --> SHOOT: at speed
    SHOOT --> IDLE: after 1 s
```

## ארכיטקטורה

יש **מכונת מצבים אחת** לכל הרובוט. שלושה מקומות מדברים איתה, ולכל אחד תפקיד אחד:

```mermaid
flowchart TD
    States["<b>States</b><br/>enum: the states of the whole robot"]
    RC["<b>RobotContainer</b><br/>defineEdges()"]
    TR["<b>Triggers, autonomous</b>"]
    subgraph SUB["Subsystems: each extends StateSubsystem&lt;States&gt;"]
        S1["<b>IntakeRail</b>"]
        S2["<b>Shooter</b>"]
        S3["<b>Indexer, ...</b>"]
    end
    SM["<b>StateMachine</b><br/>static methods, the only entry point"]
    B["<b>StateMachineBase</b><br/>the one instance: graph, conditions, transitions"]
    BG["<b>BackgroundCommand</b><br/>runs the commands of the current state"]
    HW["<b>Motors and sensors</b>"]

    States -.->|names the states| SM
    RC -->|edges| SM
    TR -->|changeState| SM
    SUB -->|state commands, at-states, state ends| SM
    SM --> B
    B --> BG
    BG -->|all subsystems in parallel| HW
```

| חלק | התפקיד שלו | מה הוא לא עושה |
|---|---|---|
| `States` | מפרט את המצבים של כל הרובוט | |
| `RobotContainer` | מגדיר את הקשתות: איזה מצב יכול לבוא אחרי איזה | לא אומר מה תת־מערכת עושה |
| כל תת־מערכת | אומרת מה **היא** עושה בכל מצב, ואיך יודעים שהגיעה | לא מגדירה קשתות |
| Triggers ואוטונומי | מבקשים מצב | לא מזיזים חומרה ישירות |
| `StateMachine` | מעבירה כל קריאה ל־`StateMachineBase` היחידה | |
| `StateMachineBase` | מחזיקה את הגרף ומריצה את המעברים. פנימית לספרייה. | |

### מי עושה מה

`StateSubsystem` מוסיפה הכול תחת תת־המערכת שקראה לה, אז המכונה יודעת למי שייכים כל פקודה, תנאי וסוף מצב:

- **מעבר תקוע אומר מי מעכב:** `Still not at RESET after 5.0 seconds: waiting for IntakeRail`.
- **סוף מצב אומר מי גרם לו:** `State end condition HUB -> UNJAM_HUB (Accelerator)`.
- **`printGraph()` מפרטת את המצבים שאין לתת־מערכת פקודה עבורם.** לפעמים זה בכוונה.
- **בלוג יש את ההגעה של כל תת־מערכת** ב־`At State/<subsystem>`, וגם `Waiting For`.

המצב עדיין משותף: הרובוט מגיע אליו רק כש**כל** תתי־המערכות הגיעו.

## איך עובד מעבר

`changeState(B)` כשנמצאים ב־`A`:

1. המכונה בודקת שיש קשת `A -> B`. אם אין, לא קורה כלום.
2. סופי המצב ופקודת המצב של `A` מבוטלים.
3. פקודת המצב של `B` מתחילה. מעכשיו `getTargetState()` הוא `B`, ו־`getCurrentState()` עדיין `A`.
4. בכל לולאה המכונה בודקת את תנאי ההגעה של `B`. הלולאה הראשונה מדולגת, כדי שהפקודה והחיישנים יספיקו
   להתעדכן. למצב בלי תנאי מגיעים בלולאה הבאה.
5. הגענו ל־`B`: הוא הופך למצב הנוכחי וסופי המצב שלו מתחילים. הפקודה שלו **ממשיכה לרוץ**.

מעבר שנמשך יותר מ־5 שניות מדווח אזהרה ב־Driver Station, וממשיך לחכות.

## הגדרת מכונת מצבים

**הקשתות נמצאות במקום אחד**, ו**כל תת־מערכת אומרת בבנאי שלה מה היא עושה** בכל מצב.

```java
public enum States { UNKNOWN, IDLE, INTAKE, PREPARE, SHOOT }
```

```java
public class Shooter extends StateSubsystem<States> {
    public Shooter() {
        addStateCommand(IDLE, stopCmd());
        addStateCommand(INTAKE, stopCmd());
        addStateCommand(PREPARE, spinUpCmd());
        addStateCommand(SHOOT, spinUpCmd());

        addAtState(PREPARE, this::atSpeed);

        addStateEnd(PREPARE, () -> true, SHOOT); // as soon as PREPARE is reached
        addStateEnd(SHOOT, Seconds.of(1), IDLE);
    }
}
```

```java
public class RobotContainer {
    private final Intake intake = new Intake();
    private final Shooter shooter = new Shooter();

    public RobotContainer() {
        defineEdges();
        StateMachine.printGraph();
    }

    private static void defineEdges() {
        StateMachine.addEdge(UNKNOWN, IDLE);
        StateMachine.addBiEdge(IDLE, INTAKE);
        StateMachine.addEdge(IDLE, PREPARE);
        StateMachine.addEdge(PREPARE, SHOOT);
        StateMachine.addEdge(SHOOT, IDLE);
    }
}
```

```java
// anywhere, for example in the triggers
controller.R1().onTrue(StateMachine.changeStateCommand(INTAKE));
```

כשכמה תת־מערכות משתמשות באותו מצב:

- פקודות המצב שלהן **רצות במקביל**,
- **כל** תנאי ההגעה שלהן צריכים להתקיים כדי להגיע למצב,
- כל אחד מסופי המצב שלהן נבדק.

## כל הפונקציות

### יצירה

| פונקציה | מה היא עושה |
|---|---|
| `extends StateSubsystem<States>` | נותן לתת־המערכת את `addStateCommand`, `addAtState`, `addStateAction` ו־`addStateEnd`. |
| `printGraph()` | מדפיסה כל מצב והקשתות שלו, ואת המצבים שאין לתת־מערכת פקודה עבורם. קוראים לה אחרי שכל תתי־המערכות נוצרו. |

המכונה נוצרת בקריאה הראשונה שמזכירה מצב, ומתחילה בערך הראשון של ה־enum. כל ערכי ה־enum הם מצבים, ואי אפשר
להשתמש בשני enums. מתודות שלא מזכירות מצב, כמו `getCurrentState()`, זורקות חריגה אם המכונה עוד לא נוצרה.

### קשתות

| פונקציה | מה היא עושה |
|---|---|
| `addEdge(start, end)` | מתירה מעבר אחד. קשת ממצב לעצמו מתעלמים ממנה. |
| `addEdge(List starts, end)` | מכל אחד מהמצבים אל מצב אחד. |
| `addEdge(start, List ends)` | ממצב אחד אל כל אחד מהמצבים. |
| `addEdge(List starts, List ends)` | מכל התחלה לכל סוף. |
| `addOmniEdge(end)` | מכל מצב אחר אל `end`. |
| `addBiEdge(first, second)` | שני הכיוונים בין השניים. כל צד יכול להיות מצב או `List`; מצבים באותה רשימה לא מתחברים זה לזה. |

### לוגיקה של מצב

בתוך תת־מערכת קוראים להן ישירות. מבחוץ מעבירים את תת־המערכת ראשונה: `StateMachine.addAtState(subsystem, state, condition)`.

| פונקציה | מה היא עושה |
|---|---|
| `addStateCommand(state, command)` | מתחילה כשמתחיל מעבר אל המצב, ומבוטלת כשמתחיל מעבר למצב אחר. רצה פעם אחת ולא חוזרת אם הסתיימה. קריאה נוספת מוסיפה פקודה במקביל. |
| `addAtState(state, condition)` | מגיעים למצב רק כשהתנאי מתקיים. קריאה נוספת מוסיפה תנאי, וכולם צריכים להתקיים. |
| `addStateAction(state, command)` | פקודה שיש לה סוף (לשאוב 3 פעמים). מגיעים למצב כשהיא מסתיימת. |
| `addStateEnd(state, BooleanSupplier, next)` | יציאה אל `next` כשהתנאי מתקיים. |
| `addStateEnd(state, Time, next)` | יציאה אל `next` אחרי הזמן הזה במצב, נספר מהרגע שהגענו אליו. |
| `addStateEnd(state, StateEndCommand, next)` | יציאה אל `next` כשרצף המתנות מסתיים. |

סופי מצב נבדקים רק אחרי שהגענו למצב, ועובדים רק אם יש קשת `state -> next`. אם שני סופים של אותו מצב
מתקיימים באותה לולאה, לא מוגדר מי מהם ינצח.

### הפעלת המכונה

| פונקציה | מה היא עושה |
|---|---|
| `changeState(state)` | הולכת בקשת מהמצב הנוכחי. מתעלמים ממנה בזמן מעבר. |
| `changeStateForce(state)` | עובדת גם בזמן מעבר: הולכת בקשת ממצב **היעד**. |
| `runStatesPath(state)` | עוברת במסלול הקצר ביותר, מצב אחרי מצב. מתעלמים ממנה בזמן מעבר. העברה של המצב הנוכחי לא עושה כלום. |
| `forceState(state)` | קופצת לשם בלי להתחשב בגרף, **ומריצה את פקודת המצב**. בלי בדיקת הגעה. |
| `assumeState(state)` | רק קובעת איפה הרובוט. מבטלת את הפקודה והסופים שרצים, ולא מריצה כלום. |
| `changeStateCommand(state)` | `changeState` כפקודה מיידית, לשימוש ב־triggers. |
| `changeStateForceCommand(state)` | `changeStateForce` כפקודה מיידית. |
| `forceStateCommand(state)` | `forceState` כפקודה מיידית. |

הפקודות המיידיות מסתיימות מיד. כדי לחכות למצב, מוסיפים
`Commands.waitUntil(() -> StateMachine.isInStates(SHOOT))`.

### קריאת המצב

| פונקציה | מה מוחזר |
|---|---|
| `getCurrentState()` | המצב שהרובוט נמצא בו. בזמן מעבר, המצב שממנו יצא. |
| `getTargetState()` | לאן הוא הולך, או `null`. |
| `isTransitioning()` | האם עוד לא הגענו ליעד. |
| `isInStates(states...)` | האם המצב הנוכחי הוא אחד מאלה. |
| `canTransitionTo(state)` | האם יש קשת מהמצב הנוכחי. |
| `canTransitionTo(start, end)` | האם יש קשת בין שני המצבים. |
| `isRunningPath()` | האם יש במסלול צעדים שמחכים. |
| `getPathTarget()` | המצב האחרון במסלול, או `null`. |
| `getCurrentPath()` | הצעדים שעוד מחכים, או `null`. |

מפתחות הלוג הם `Subsystems/Robot/State Machine/...`: `Is Transitioning`, `Current State`,
`Target State`, `Path States`, `Waiting For` ו־`At State/<subsystem>`.

## שיטות עבודה מומלצות

**תכננו את הגרף לבטיחות.** קשת היא הבטחה שמעבר ישיר ממצב אחד לשני לא ישבור את הרובוט. אם הוא יכול
לשבור, אל תוסיפו את הקשת: הוסיפו מצב באמצע.

**אמרו מה כל תת־מערכת עושה בכל מצב.** פקודת מצב מבוטלת כשיוצאים, אבל מנוע שקיבל הוראה לרוץ ממשיך לרוץ.
מצב שצריך אותו עצור חייב להגיד את זה. `switch` על ה־enum בלי `default` גורם לקומפיילר לבדוק שטיפלתם בכל
המצבים:

```java
private Command commandFor(States state) {
    return switch (state) {
        case UNKNOWN -> Commands.none();
        case IDLE, INTAKE -> stopCmd();
        case PREPARE, SHOOT -> spinUpCmd();
    };
}

for (States state : States.values())
    addStateCommand(state, commandFor(state));
```

**צרו פקודה חדשה בכל קריאה.** כתבו את `stopCmd()` כמתודה שמחזירה פקודה חדשה. אובייקט פקודה שהורכב עם
פקודה אחרת לא יכול להיות מתוזמן לבד במקום אחר.

**פקודות של אותו מצב לא יכולות לחלוק requirements.** הן רצות בקבוצה מקבילה אחת, ו־WPILib מסרבת לבנות
אותה אם שתיים מהן דורשות את אותה תת־מערכת.

**ודאו שאפשר להפעיל פקודות מצב מחדש.** שני מצבים עם אותה התנהגות עדיין מבטלים ומתחילים אותה שוב. אפסו
מונים וטיימרים כשהפקודה מתחילה.

**השוו מדידות ליעד של המצב עצמו.** מיד אחרי מעבר, ה־"at goal" של בקר עדיין יכול להתייחס ליעד הקודם.

```java
addAtState(CLOSED, () -> Math.abs(getPosition() - kClosed) < kTolerance);
```

**בסופי מצב רק מחכים.** סוף מצב מחליט *מתי לצאת*. הזזת חומרה שייכת לפקודת המצב.

**אל תשתמשו בתנאי שיכול להישאר שקרי.** מנגנון תקוע משאיר את המכונה במעבר, ובינתיים מתעלמים מ־
`changeState`. לכפתורים שחייבים תמיד לעבוד השתמשו ב־`changeStateForce`, ותנו למצבים כאלה קשת החוצה.

**התחילו מ־`UNKNOWN`.** בתחילת כל מוד קראו ל־`assumeState(UNKNOWN)`, ואז `changeStateForce` למצב האמיתי
הראשון.

**אל תחליפו מצבים כשהרובוט disabled.** WPILib לא מתזמנת פקודות רגילות במצב disabled, אז המצב ישתנה בלי
שהפקודה שלו תרוץ.

**רכזו את לוגיקת הכפתורים במקום אחד.** שימו מתודות כמו `shoot()` או `stopShooting()` ליד הקשתות, ותנו
ל־triggers לקרוא להן.

## פתרון תקלות

| בעיה | הסיבה הרגילה |
|---|---|
| `changeState` לא עושה כלום | אין קשת מהמצב הנוכחי, או שהמכונה עדיין במעבר |
| תקוע במעבר, אזהרה אחרי 5 שניות | תנאי הגעה שאף פעם לא מתקיים. האזהרה אומרת לאיזו תת־מערכת מחכים |
| סוף מצב לא מופעל | אין קשת למצב הבא, או שעוד לא הגענו למצב |
| מצב ההתחלה לא עושה כלום | הפקודה שלו רצה רק אחרי שנכנסים אליו |
| `IllegalArgumentException` על requirements | שתי פקודות של אותו מצב דורשות את אותה תת־מערכת |
| מנוע ממשיך לרוץ במצב הבא | פקודת המצב הזה לא עוצרת אותו |

## מעבר מפקודות על קשתות

| לפני | עכשיו |
|---|---|
| `addEdge(A, B, command)` | `addEdge(A, B)` ו־`addStateCommand(B, command)` |
| `addOmniEdge(B, () -> command)` | `addOmniEdge(B)` ו־`addStateCommand(B, command)` |
| פקודת קשת שמסתיימת ב־`waitUntil(...)` | `addAtState(B, ...)` |
| פקודת קשת שחייבת להסתיים | `addStateAction(B, command)` |
| `getCurrentEdgeCommand()` | הוסרה. השתמשו ב־`isTransitioning()` ו־`getTargetState()`. |

# מכונות מצבים

מכונת המצבים של NinjasLib היא **גרף מכוון של מצבים**. enum מפרט את המצבים, קשתות אומרות איזה מצב יכול
לבוא אחרי איזה, וכל מצב אומר מה החומרה עושה בו.

| מחלקה | מה היא |
|---|---|
| `StateMachineBase<S>` | מכונת המצבים: הגרף, הלוגיקה של המצבים והמעברים. זו `SubsystemBase`. |
| `StateSubsystem<S>` | ממשק לתת־מערכת שמוסיפה את הלוגיקה שלה למכונה משותפת. |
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

### מכונה אחת, כמה תת־מערכות

זה המבנה המומלץ כשהמצבים מתארים את הרובוט כולו. **הקשתות נמצאות במקום אחד**, ו**כל תת־מערכת אומרת מה
היא עושה** בכל מצב.

```java
public enum RobotStates { UNKNOWN, IDLE, INTAKE, PREPARE, SHOOT }
```

```java
public class Shooter extends SubsystemBase implements StateSubsystem<RobotStates> {
    @Override
    public void defineStates(StateMachineBase<RobotStates> machine) {
        machine.addStateCommand(IDLE, stopCmd());
        machine.addStateCommand(INTAKE, stopCmd());
        machine.addStateCommand(PREPARE, spinUpCmd());
        machine.addStateCommand(SHOOT, spinUpCmd());

        machine.addStateEnd(PREPARE, this::atSpeed, SHOOT);
        machine.addStateEnd(SHOOT, Seconds.of(1), IDLE);
    }
}
```

```java
public class RobotContainer {
    private final Intake intake = new Intake();
    private final Shooter shooter = new Shooter();
    private final StateMachineBase<RobotStates> machine =
        new StateMachineBase<>(RobotStates.class, RobotStates.UNKNOWN, "Subsystems");

    public RobotContainer() {
        machine.setName("Robot"); // part of the log keys

        machine.addEdge(UNKNOWN, IDLE);
        machine.addEdge(IDLE, INTAKE);
        machine.addEdge(INTAKE, IDLE);
        machine.addEdge(IDLE, PREPARE);
        machine.addEdge(PREPARE, SHOOT);
        machine.addEdge(SHOOT, IDLE);

        List.<StateSubsystem<RobotStates>>of(intake, shooter)
            .forEach(subsystem -> subsystem.defineStates(machine));

        machine.printGraph();
    }
}
```

כשכמה תת־מערכות משתמשות באותו מצב:

- פקודות המצב שלהן **רצות במקביל**,
- **כל** תנאי ההגעה שלהן צריכים להתקיים כדי להגיע למצב,
- כל אחד מסופי המצב שלהן נבדק.

### תת־מערכת אחת עם מכונה משלה

יורשים מהמחלקה ודורסים את `define()`:

```java
public class Indexer extends StateMachineBase<Indexer.State> {
    public enum State { UNKNOWN, IDLE, FEEDING }

    public Indexer() {
        super(State.class, State.UNKNOWN, "Subsystems");
    }

    @Override
    protected void define() {
        addEdge(State.UNKNOWN, State.IDLE);
        addEdge(State.IDLE, State.FEEDING);
        addEdge(State.FEEDING, State.IDLE);

        addStateCommand(State.IDLE, Commands.runOnce(() -> setPercent(0)));
        addStateCommand(State.FEEDING, Commands.runOnce(() -> setPercent(1)));
        addStateEnd(State.FEEDING, () -> !hasPiece(), State.IDLE);
    }

    @Override
    public void periodic() {
        // read your sensors first
        super.periodic();
    }
}
```

!!! note "`define()` רצה בתוך הבנאי של מחלקת הבסיס"
    השדות של המחלקה שלכם עוד לא מאותחלים כש־`define()` רצה. אל תקראו אותם שם ישירות (בתוך lambda שרצה
    אחר כך זה בסדר), וצרו לפני המכונה כל מה ש־`define()` צריכה.

## כל הפונקציות

### יצירה

| פונקציה | מה היא עושה |
|---|---|
| `StateMachineBase(states, startingState, logPrefix)` | יוצרת את הגרף עם כל ערכי ה־enum כמצבים, ואז קוראת ל־`define()`. מצב ההתחלה הוא רק תווית: שום דבר לא רץ עבורו עד שנכנסים אליו. |
| `createShared(states, startingState, logPrefix)` | סטטית. יוצרת את המכונה המשותפת היחידה של הרובוט. קריאה שנייה זורקת חריגה. |
| `getShared(states)` | סטטית. מחזירה את המכונה המשותפת. זורקת חריגה אם לא נוצרה, או אם נוצרה עם enum אחר. |
| `define()` | דורסים כדי לבנות את הגרף. כברירת מחדל לא עושה כלום. |
| `defineStates(machine)` | המתודה היחידה של `StateSubsystem`: הוספת הפקודות, התנאים וסופי המצב של תת־המערכת. |
| `printGraph()` | מדפיסה כל מצב והקשתות שלו. רצה לבד אחרי `define()` אם היא הוסיפה קשתות. |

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
`Commands.waitUntil(() -> machine.isInStates(SHOOT))`.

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
| `periodic()` | בודקת סופים והגעה, וכותבת לוג. רצה לבד; אם דורסים אותה, קוראים ל־`super.periodic()`. |

מפתחות הלוג הם `<logPrefix>/<name>/State Machine/...`: `Is Transitioning`, `Current State`,
`Target State` ו־`Path States`.

## שיטות עבודה מומלצות

**תכננו את הגרף לבטיחות.** קשת היא הבטחה שמעבר ישיר ממצב אחד לשני לא ישבור את הרובוט. אם הוא יכול
לשבור, אל תוסיפו את הקשת: הוסיפו מצב באמצע.

**אמרו מה כל תת־מערכת עושה בכל מצב.** פקודת מצב מבוטלת כשיוצאים, אבל מנוע שקיבל הוראה לרוץ ממשיך לרוץ.
מצב שצריך אותו עצור חייב להגיד את זה. `switch` על ה־enum בלי `default` גורם לקומפיילר לבדוק שטיפלתם בכל
המצבים:

```java
private Command commandFor(RobotStates state) {
    return switch (state) {
        case UNKNOWN -> Commands.none();
        case IDLE, INTAKE -> stopCmd();
        case PREPARE, SHOOT -> spinUpCmd();
    };
}

for (RobotStates state : RobotStates.values())
    machine.addStateCommand(state, commandFor(state));
```

**צרו פקודה חדשה בכל קריאה.** כתבו את `stopCmd()` כמתודה שמחזירה פקודה חדשה. אובייקט פקודה שהורכב עם
פקודה אחרת לא יכול להיות מתוזמן לבד במקום אחר.

**פקודות של אותו מצב לא יכולות לחלוק requirements.** הן רצות בקבוצה מקבילה אחת, ו־WPILib מסרבת לבנות
אותה אם שתיים מהן דורשות את אותה תת־מערכת.

**ודאו שאפשר להפעיל פקודות מצב מחדש.** שני מצבים עם אותה התנהגות עדיין מבטלים ומתחילים אותה שוב. אפסו
מונים וטיימרים כשהפקודה מתחילה.

**השוו מדידות ליעד של המצב עצמו.** מיד אחרי מעבר, ה־"at goal" של בקר עדיין יכול להתייחס ליעד הקודם.

```java
machine.addAtState(CLOSED, () -> Math.abs(getPosition() - kClosed) < kTolerance);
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
| תקוע במעבר, אזהרה אחרי 5 שניות | תנאי הגעה שאף פעם לא מתקיים |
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

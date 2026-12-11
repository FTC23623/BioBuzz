package org.firstinspires.ftc.teamcode.opMode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathSegment;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.bot.Bot;
import org.firstinspires.ftc.teamcode.bot.BotProperties;
import org.firstinspires.ftc.teamcode.objects.AimAssist;
import org.firstinspires.ftc.teamcode.objects.HeadingHandoff;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.subsystems.LaunchGates;
import org.firstinspires.ftc.teamcode.subsystems.LaunchChoice;
import org.firstinspires.ftc.teamcode.types.HiveUp;
import org.firstinspires.ftc.teamcode.types.TelemetryGroup;

/**
 * Everything the Pedro autos share. An auto only has to say which paths to drive, in its
 * own {@link #BuildPaths()}; this class drives them one after another, then holds the robot
 * still at the end. To write a new auto, copy {@link AutoShapeZ} and change its paths.
 *
 * <p><b>How Pedro measures</b>: inches and radians. The robot starts at {@link #StartPose()},
 * {@code (0, 0)} facing heading 0, unless the auto says otherwise. From there:
 * <ul>
 *   <li>x grows as the robot drives FORWARD
 *   <li>y grows as the robot drives LEFT
 *   <li>heading grows as the robot turns LEFT. 90 degrees is {@code Math.toRadians(90)}.
 * </ul>
 *
 * <p>How following works: {@code follower.follow(path)} starts a path. Then, every loop,
 * {@code follower.update()} reads where the robot is and sets the motor powers. When a path
 * is done, the follower stops "following" and holds the robot in place, and we start the
 * next path. See docs/decisions/0008.
 *
 * <p><b>Alliance</b>: read from the magnet on the robot, like TeleOp (docs/decisions/0021).
 * The camera only sees our hive's tags. A backup auto (group "Backup") skips the magnet
 * and sets the alliance itself, in case the sensor plays up.
 *
 * <p><b>Scoring</b>: with {@code autoRunScoring} on, the launchers spin and the transfer runs
 * from START to the end. The intake roller stays off except during a FLOWER step
 * ({@code autoIntakeRoller}, docs/decisions/0043), or between an INTAKE_ON and an INTAKE_OFF
 * step (docs/decisions/0047). A LAUNCH step opens both launch gates, and while they are open
 * the intake roller runs too, so it pushes up any ball stuck low: the intake feeds at
 * {@code launchFeedIntakeScale} (80%) and the transfer at {@code launchFeedTransferScale} (80%).
 * With {@code autoTransferPauses} on, the transfer stops between launches while the robot
 * holds more than {@code autoTransferPauseAboveBalls} (3) balls, so they are not packed
 * against the closed gates ({@link org.firstinspires.ftc.teamcode.subsystems.Intake#TransferPauses}).
 *
 * <p><b>Tipped or not</b> (docs/decisions/0057): a {@link #CHECK_TIPPED} step looks at the hive,
 * and the steps under {@link #IF_GARDEN_SIDE_UP}, {@link #IF_FLOWER_SIDE_UP},
 * {@link #IF_TIPPED} or {@link #IF_NOT_TIPPED}, up to the {@link #END_IF}, run only for the
 * answer they are under. See {@link #IF_TIPPED} for an example.
 */
public abstract class PedroAuto extends LinearOpMode {

    /**
     * The robot's settings, so paths can use numbers stored about the bot. Every auto gets a
     * normal {@link BotProperties}; an auto may change a field on it inside {@link #BuildPaths()}
     * (for example {@code properties.someValue = 12;}). Replace the object only before START.
     * Changing it does not change the Bot's drive or launcher switches, which are set in
     * {@link #runOpMode()}.
     */
    protected BotProperties botProperties = new BotProperties();

    /**
     * Put this in the list from {@link #BuildPaths()} to stop and launch there. It is not a
     * real path: when the auto reaches it, the robot holds still where the last path ended,
     * waits for the launchers to reach speed (at most {@code autoSpinUpSeconds}), then opens
     * both launch gates for {@code autoLaunchSeconds}. Once the gates are open, the intake and
     * transfer push the balls in. Then the gates close and the next path starts. The
     * indicator light blinks yellow for the whole stop.
     *
     * <pre>
     *     paths.add(driveToLaunchSpot);
     *     paths.add(LAUNCH);
     *     paths.add(driveAway);
     * </pre>
     */
    // Pedro will not build a line with zero length, so the marker is one inch long. It is
    // never driven: the loop only checks "is this step LAUNCH?".
    protected static final Path LAUNCH = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * Like {@link #LAUNCH}, but the robot first holds still until the camera sees an
     * AprilTag. The indicator light blinks orange while it waits. Once a tag is seen, the
     * robot turns in place to face the middle of that tag's group, from
     * {@code botProperties.tagGroups} (the light stays orange), then launches just like
     * LAUNCH: blinks yellow for {@code botProperties.autoLaunchSeconds}. The aim is picked
     * once, from the first look at the tag, and is not corrected during the launch. Only our
     * hive's tags count (blue: 38-45). If none is seen by {@code autoLaunchAnywayAtSeconds}
     * after START, it launches anyway, facing the way it is.
     */
    // A different marker from LAUNCH, so the loop can tell the two apart.
    protected static final Path LAUNCH_WHEN_TAG_SEEN = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * Put this in the list after the path to a flower to work it there (docs/decisions/0042).
     * From where the last path ended the robot:
     * <ol>
     *   <li>backs up {@code autoFlowerBackIn} (7 in), and holds that spot
     *       {@code autoFlowerSettleSeconds} (0.3 s) so the robot has stopped,
     *   <li>swings the extractor out, and holds still {@code autoExtractorSeconds} (0.5 s)
     *       before the first stroke,
     *   <li>strokes forward {@code autoFlowerStrokeIn} (9 in), holds there
     *       {@code autoFlowerDwellSeconds} (1 s), strokes back, {@code autoFlowerPasses} times (1),
     *   <li>swings the extractor in.
     * </ol>
     * Every move is along the way the robot faces, so it ends {@code autoFlowerBackIn} behind
     * the spot, still facing the flower. Tool: Pose Recorder writes it after a circle press.
     *
     * <p>The intake runs from the first back-up until the extractor has finished swinging
     * out ({@link #FlowerIntakeOn}). The strokes and the swing back in run with the intake
     * as it was between steps (INTAKE_ON / INTAKE_OFF, docs/decisions/0047).
     */
    // A third marker, like LAUNCH, so the loop can tell it apart.
    protected static final Path FLOWER = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * Put this in the list to turn the intake on: the intake roller and the transfer both run
     * from here on, until an {@link #INTAKE_OFF}. It takes no time: the next path starts
     * straight away. Tool: Pose Recorder writes it after a D-pad up press.
     *
     * <pre>
     *     paths.add(toBalls);
     *     paths.add(INTAKE_ON);
     *     paths.add(driveThroughBalls);
     *     paths.add(INTAKE_OFF);
     * </pre>
     */
    // Markers, like LAUNCH, so the loop can tell them apart.
    protected static final Path INTAKE_ON = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * Put this in the list to turn the intake roller off again. The transfer keeps running
     * if {@code autoRunScoring} is on, so LAUNCH steps still feed. Takes no time. Tool: Pose
     * Recorder writes it after a D-pad down press.
     */
    protected static final Path INTAKE_OFF = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * Put this in the list to swing the flower extractor OUT and carry on at once, so it is
     * open by the time the robot reaches the flower. Takes no time: the next path starts
     * straight away. The FLOWER step that follows sees the arm already out and skips its
     * wait for the swing (docs/decisions/0058).
     *
     * <pre>
     *     paths.add(FLOWER_OUT);
     *     paths.add(toFlower);
     *     paths.add(FLOWER);
     * </pre>
     */
    protected static final Path FLOWER_OUT = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * Put this in the list to hold still for {@code autoFlowerDwellStepSeconds} (0.25 s) before
     * the next step, e.g. right after the path into the flower, so the extractor and the
     * intake get a moment on it. The intake and the arm stay as they were.
     *
     * <pre>
     *     paths.add(FLOWER_OUT);
     *     paths.add(toFlower);
     *     paths.add(FLOWER_DWELL);
     *     paths.add(INTAKE_OFF);
     * </pre>
     */
    protected static final Path FLOWER_DWELL = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * Put this in the list once the robot holds nectar too: from here on, launches face the
     * heading the auto drove to ("dead heading"), without the {@code autoPollenAimDeg} (4)
     * degrees to the right that favors pollen. It takes no time and lasts to the end.
     *
     * <pre>
     *     paths.add(toHumanPlayer);
     *     paths.add(DWELL(1.5));
     *     paths.add(DEAD_HEADING);   // nectar now: no pollen offset
     *     paths.add(toLaunchSpot);
     *     paths.add(LAUNCH_UNTIL_EMPTY);
     * </pre>
     */
    protected static final Path DEAD_HEADING = line(new Pose(0, 0), new Pose(1, 0)).constant(0);
    /** true until a DEAD_HEADING: launches first turn autoPollenAimDeg to the right. */
    private boolean mPollenAimOn = true;
    /** true once the pollen offset turn has been made at this spot, so it is only made once. */
    private boolean mHeadingOffsetApplied = false;

    /** How long each DWELL step holds, by step. */
    private static final java.util.Map<Path, Double> DWELL_SECONDS = new java.util.IdentityHashMap<>();

    /**
     * A hold of your own length: like FLOWER_DWELL, but this many seconds. The intake and
     * the arm stay as they were.
     *
     * <pre>
     *     paths.add(toFlowerIntake);
     *     paths.add(DWELL(1.0));   // a full second on the flower
     * </pre>
     */
    protected static Path DWELL(double seconds) {
        Path dwell = line(new Pose(0, 0), new Pose(1, 0)).constant(0);
        synchronized (DWELL_SECONDS) {
            DWELL_SECONDS.put(dwell, seconds);
        }
        return dwell;
    }

    /** true for a DWELL(seconds) step. */
    static boolean IsDwell(Path step) {
        synchronized (DWELL_SECONDS) {
            return DWELL_SECONDS.containsKey(step);
        }
    }

    /** A DWELL step's seconds. 0 for any other step. */
    static double DwellSeconds(Path step) {
        synchronized (DWELL_SECONDS) {
            Double seconds = DWELL_SECONDS.get(step);
            return seconds == null ? 0 : seconds;
        }
    }

    /**
     * Put this in the list to hold still, with the intake as it is, until only
     * {@code autoWaitUntilSecondsLeft} (10) seconds of the {@code autoLengthSeconds} (30) auto
     * are left. Time counts from START. Use it to give a partner time to do their side, then
     * go on with just enough time left for the last launch and the trip home. Past that time
     * already, it takes no time.
     *
     * <pre>
     *     paths.add(INTAKE_ON);
     *     paths.add(WAIT_UNTIL_SECONDS_LEFT);
     *     paths.add(backToLaunchSpot);
     *     paths.add(LAUNCH_UNTIL_EMPTY);
     * </pre>
     */
    protected static final Path WAIT_UNTIL_SECONDS_LEFT = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * Put this in the list to hold still until the camera sees the GARDEN side cell up, e.g.
     * after a partner has tipped the hive back. It ends the moment it is seen. It gives up once
     * only {@code autoTipAgainSecondsLeft} (8.5) seconds of the auto are left. The answer is
     * kept, like CHECK_TIPPED's, so put the steps that need it under IF_GARDEN_SIDE_UP.
     *
     * <pre>
     *     paths.add(WAIT_FOR_GARDEN_SIDE_UP);
     *     paths.add(IF_GARDEN_SIDE_UP);
     *     paths.add(LAUNCH_UNTIL_EMPTY);
     *     paths.add(END_IF);
     * </pre>
     */
    protected static final Path WAIT_FOR_GARDEN_SIDE_UP = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * Like {@link #WAIT_FOR_GARDEN_SIDE_UP}, for the FLOWER side cell, but it gives up
     * {@code autoFlowerSideWaitSeconds} (6) after START. Seen: IF_FLOWER_SIDE_UP runs. Not
     * seen in time: IF_NOT_TIPPED runs.
     */
    protected static final Path WAIT_FOR_FLOWER_SIDE_UP = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * Put this in the list to watch the hive for EITHER side to come up, for at most
     * {@code autoTipWaitSeconds} (3). It looks every {@code autoTipPollSeconds} (0.1) at every
     * tag in view and ends the moment a side is up. The answer is kept like CHECK_TIPPED's:
     * IF_FLOWER_SIDE_UP, IF_GARDEN_SIDE_UP or (nothing seen in time) IF_NOT_TIPPED runs.
     */
    protected static final Path WAIT_FOR_TIP = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * Put this in the list at home, facing the human player: hold still until the robot has
     * been fed ({@code autoFedBallCount} balls for {@code autoFedSettleSeconds}) AND the camera
     * sees the flower side up, then go on at once. At the latest it goes on with
     * {@code autoWaitUntilSecondsLeft} (7) left, after a last look of up to
     * {@code autoTipLookSeconds}, fed or not. IF_FLOWER_SIDE_UP runs when the flower side was
     * seen up; otherwise IF_NOT_TIPPED. With {@code autoFedLaunchEarly} off it never leaves early.
     *
     * <pre>
     *     paths.add(toHome);
     *     paths.add(WAIT_FOR_FED_FLOWER_SIDE_UP);
     *     paths.add(IF_FLOWER_SIDE_UP);
     *     paths.add(homeToLaunchSpot);
     *     paths.add(LAUNCH_UNTIL_EMPTY);
     *     paths.add(END_IF);
     * </pre>
     */
    protected static final Path WAIT_FOR_FED_FLOWER_SIDE_UP = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * Put this right before a launch on the GARDEN side: a quick look at the hive, at most
     * {@code autoLaunchLookSeconds} (0.5). Garden side seen up: launch at once. The FLOWER side
     * seen up instead: the launch after this step is skipped and the balls are kept. Nothing
     * of ours in view: launch anyway. It does not change the IF steps' answer. If the skipped
     * launch is the last step, it keeps looking and launches when the side comes up.
     *
     * <pre>
     *     paths.add(toGardenLaunch);
     *     paths.add(LOOK_BEFORE_GARDEN_LAUNCH);
     *     paths.add(LAUNCH_UNTIL_EMPTY);
     * </pre>
     */
    protected static final Path LOOK_BEFORE_GARDEN_LAUNCH = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /** Like {@link #LOOK_BEFORE_GARDEN_LAUNCH}, before a launch on the FLOWER side. */
    protected static final Path LOOK_BEFORE_FLOWER_LAUNCH = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /** true once a LOOK_BEFORE_..._LAUNCH step says: skip the launch that comes next. */
    private boolean mSkipNextLaunch = false;
    /** true once this LOOK_BEFORE_..._LAUNCH step has seen the other side up. */
    private boolean mLookOtherSeen = false;
    /** When the robot was first seen fed in this WAIT_FOR_FED_FLOWER_SIDE_UP, on the step timer. -1: not fed. */
    private double mFedSince = -1;

    /** true for the steps that watch the hive on a timer (all but CHECK_TIPPED). */
    static boolean IsTipLookStep(Path step) {
        return step == WAIT_FOR_GARDEN_SIDE_UP || step == WAIT_FOR_FLOWER_SIDE_UP || step == WAIT_FOR_TIP
                || step == WAIT_FOR_FED_FLOWER_SIDE_UP
                || step == LOOK_BEFORE_GARDEN_LAUNCH || step == LOOK_BEFORE_FLOWER_LAUNCH;
    }

    /** A look step skips the launch only when the other side was seen up and ours never was. */
    static boolean SkipsLaunch(boolean wantedSeen, boolean otherSeen, BotProperties p) {
        return p.autoLaunchLooks && !wantedSeen && otherSeen;
    }

    /** Has the robot held balls long enough to count as fed by the human player? */
    static boolean Fed(boolean sensorsFound, double fedForSeconds, BotProperties p) {
        return p.autoFedLaunchEarly && sensorsFound && fedForSeconds >= p.autoFedSettleSeconds;
    }

    /** One look's answer: to the Driver Station, and to TipLog.csv when it changes or is the last. */
    private void LogTipLook(Bot bot, Path step, double autoSeconds, String result, boolean last) {
        String look = bot.TipLookText();
        mTipLooks = mTipLooks + 1;
        mTipLookNow = String.format(Locale.US, "look %d: %s -> %s", mTipLooks, look, result);
        if (!result.equals(mLastTipResult) || last) {
            mLastTipResult = result;
            mRpmFileStatus = AppendRow(LogFolder(), TIP_LOG_FILE, TIP_LOG_HEADER,
                    String.format(Locale.US, "%s,%s,%s,%.2f,%s,%s", Now(), getClass().getSimpleName(),
                            StepText(step, null), autoSeconds, look, result));
        }
    }

    /** Swing the flower extractor back IN and carry on at once. Takes no time. FLOWER does this itself at its end. */
    protected static final Path FLOWER_IN = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * Like {@link #LAUNCH}, but only the NECTAR launcher: waits for the nectar wheel to reach
     * {@code autoNectarLaunchMinRpm}, settles it when {@code autoLaunchSettles} is on, then
     * opens only the nectar gate for {@code autoLaunchSeconds}. The pollen gate stays shut.
     */
    protected static final Path LAUNCH_NECTAR = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * Like {@link #LAUNCH}, but the gates stay open until every ball switch
     * (pollenSensor1-4, nectorSensor1-4) has read empty for {@code autoEmptyClearSeconds}, or
     * {@code autoLaunchUntilEmptyMaxSeconds} after they opened. With no ball switch in the
     * configuration it runs {@code autoLaunchSeconds}, like LAUNCH.
     */
    protected static final Path LAUNCH_UNTIL_EMPTY = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * Put this in the list to look at the hive: has its basket tipped up? The robot holds still
     * where the last path ended for at most {@code autoTipLookSeconds} (1 s). It counts as
     * tipped the moment the camera sees one of our hive's tags with its roll in the UP
     * window ({@code autoTagUpMinDeg} to {@code autoTagUpMaxDeg}). No such tag by then: not
     * tipped. The tag also says WHICH cell tipped, the garden side's or the flower side's
     * ({@code gardenSideTags}, {@code flowerSideTags}). The answer is kept until the next
     * CHECK_TIPPED, for the IF steps after it. Before any CHECK_TIPPED the answer is "not
     * tipped". Stop with the robot's back (the camera) to the hive, so the camera can see it.
     * Only the nearest tag is looked at.
     *
     * <p>With {@code autoDownMeansOtherSideUp} on, a tag in the DOWN window (the underside of a
     * cell that is down, seen from close and at an angle) also answers: the OTHER side is up.
     * A roll in the buffer between the two windows answers nothing.
     */
    // Markers, like LAUNCH, so the loop can tell them apart.
    protected static final Path CHECK_TIPPED = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * The steps after this run only if the last {@link #CHECK_TIPPED} said the hive tipped.
     * They end at an {@link #IF_NOT_TIPPED} (the steps for "not tipped" follow it) or at an
     * {@link #END_IF}. The auto carries on after the END_IF either way. These markers take no
     * time.
     *
     * <pre>
     *     paths.add(toLaunchSpot);
     *     paths.add(LAUNCH);
     *     paths.add(CHECK_TIPPED);     // look at the hive: has it tipped?
     *     paths.add(IF_TIPPED);
     *     paths.add(toFlower);         //   yes: work the flower, come back
     *     paths.add(FLOWER);
     *     paths.add(backFromFlower);
     *     paths.add(IF_NOT_TIPPED);
     *     paths.add(LAUNCH);           //   no: launch again from here
     *     paths.add(END_IF);
     *     paths.add(toLoadingZone);    // both ways end here
     * </pre>
     *
     * <p>When the route depends on WHICH cell tipped, use the side steps instead:
     *
     * <pre>
     *     paths.add(CHECK_TIPPED);
     *     paths.add(IF_GARDEN_SIDE_UP);
     *     paths.add(toGardenLaunchSpot);   //   the garden side cell is up
     *     paths.add(IF_FLOWER_SIDE_UP);
     *     paths.add(toFlowerLaunchSpot);   //   the flower side cell is up
     *     paths.add(IF_NOT_TIPPED);
     *     paths.add(toWaitingSpot);        //   neither is up
     *     paths.add(END_IF);
     * </pre>
     *
     * <p>Three rules. <b>Every way must end where the robot stands at the END_IF</b>, since the
     * next path starts from there. <b>No IF inside an IF</b>: one level only. And each IF step
     * is asked by itself: IF_TIPPED is true for either side, so don't mix it with the side
     * steps in one IF, or both would run. Any of them may be left out.
     */
    protected static final Path IF_TIPPED = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * The steps after this run only if the last {@link #CHECK_TIPPED} saw nothing of ours
     * tipped. They end at the next IF step or the {@link #END_IF}.
     */
    protected static final Path IF_NOT_TIPPED = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * The steps after this run only if the last {@link #CHECK_TIPPED} saw the GARDEN side
     * cell tipped up. They end at the next IF step or the {@link #END_IF}. See
     * {@link #IF_TIPPED} for an example.
     */
    protected static final Path IF_GARDEN_SIDE_UP = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /** Like {@link #IF_GARDEN_SIDE_UP}, for the FLOWER side cell. */
    protected static final Path IF_FLOWER_SIDE_UP = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /** Ends the IF steps. The steps after it always run. */
    protected static final Path END_IF = line(new Pose(0, 0), new Pose(1, 0)).constant(0);

    /**
     * Put this in the list after a drive to a launch spot: hold still {@code autoLogRpmWaitSeconds}
     * (2), so the robot has really stopped, then write down the launcher speeds the camera's
     * distance asks for. They go on the Driver Station (they stay there to the end) and in the
     * robot log, tagged "RPM_LOG". Nothing is launched. For setting fixed speeds per spot.
     */
    protected static final Path LOG_RPM = line(new Pose(0, 0), new Pose(1, 0)).constant(0);
    /** Where LOG_RPM rows go: /sdcard/FIRST/logs/RpmLog.csv. */
    static final String RPM_LOG_FILE = "RpmLog.csv";
    /** The columns of RpmLog.csv. The aim columns: where aim assist would turn to, had it launched. */
    static final String RPM_LOG_HEADER = "time,auto,spot,x,y,heading_deg,pollen_rpm,nectar_rpm,range_in,group_range_in,tag,aim_heading_deg,aim_change_deg";
    /** Where each launch's aim turn goes: /sdcard/FIRST/logs/AimLog.csv. */
    static final String AIM_LOG_FILE = "AimLog.csv";
    /** The columns of AimLog.csv: the heading the auto drove to, and the one aim assist turned to. */
    static final String AIM_LOG_HEADER = "time,auto,spot,x,y,planned_heading_deg,aim_heading_deg,aim_change_deg,reached,final_heading_deg,range_in,tag";
    /** Where the last log row went, or what went wrong, for the Driver Station. */
    private String mRpmFileStatus = "";

    /**
     * Add one row to a CSV file in this folder, with the header first if the file is new.
     * Every run adds to the same file, and it is closed after each row, so STOP loses nothing.
     *
     * @return where it went, or what went wrong, for the Driver Station.
     */
    static String AppendRow(File folder, String fileName, String header, String row) {
        File file = new File(folder, fileName);
        try {
            if (!folder.isDirectory() && !folder.mkdirs()) {
                return "could not make " + folder;
            }
            boolean isNew = !file.exists() || file.length() == 0;
            try (FileWriter out = new FileWriter(file, true)) {
                if (isNew) {
                    out.write(header + "\n");
                }
                out.write(row + "\n");
            }
            return "written to " + file;
        } catch (IOException e) {
            return "could not write " + file + ": " + e.getMessage();
        }
    }

    /** The logs folder on the hub: /sdcard/FIRST/logs. */
    private static File LogFolder() {
        return new File(AppUtil.FIRST_FOLDER, "logs");
    }

    /** Now, for a log row. */
    private static String Now() {
        return new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date());
    }

    /** The LaunchSpots name for where the robot is, or "" off every spot. */
    private String SpotName(Pose at) {
        LaunchSpots.Spot named = LaunchSpots.Nearest(at.x(), at.y(), botProperties.autoFixedRpmRadiusIn);
        return named == null ? "" : named.name;
    }

    /** -180 to 180 degrees. */
    private static double Wrap180(double deg) {
        return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(deg)), Math.cos(Math.toRadians(deg))));
    }

    /** Where each tip-wait look goes: /sdcard/FIRST/logs/TipLog.csv. */
    static final String TIP_LOG_FILE = "TipLog.csv";
    /** The columns of TipLog.csv. tags: each tag in view as id:angle. */
    static final String TIP_LOG_HEADER = "time,auto,step,auto_seconds,tags,result";
    /** When the next look of a WAIT_FOR_..._SIDE_UP is due, on the step's clock, in seconds. */
    private double mNextTipLookAt = 0;
    /** How many looks this wait has had, and the last one, for the Driver Station. */
    private int mTipLooks = 0;
    private String mTipLookNow = "";
    /** The last answer written to TipLog.csv, so only changes are written. */
    private String mLastTipResult = "";
    /** true once this garden side wait has seen the hive tipped away (flower side up). */
    private boolean mTipAwaySeen = false;

    /** Where the launch speed comes from now: "camera", or a LaunchSpots spot. */
    private String mLaunchRpmSource = "camera";
    /** What each LOG_RPM wrote down, in order, for the Driver Station. */
    private final List<String> mRpmLog = new ArrayList<>();

    /** The last CHECK_TIPPED's answer: which cell of our hive has tipped up, if any. */
    private HiveUp mHiveUp = HiveUp.NOTHING;
    /** What the last WAIT_FOR_..._SIDE_UP saw when it ended, for the Driver Station and the log. */
    private String mTipWaitResult = "";
    /** true once a CHECK_TIPPED has run, for the Driver Station. */
    private boolean mTipChecked = false;

    /** true while the flower extractor is out because FLOWER_OUT swung it, until FLOWER_IN or the end of a FLOWER. */
    private boolean mArmOut = false;

    /** true while the intake roller should run between steps: INTAKE_ON / INTAKE_OFF set it. */
    private boolean mRollerOn = false;
    /** true while the intake and transfer should run between steps. */
    private boolean mIntakeRunning = false;

    /**
     * One thing the FLOWER step does: drive to a spot, hold still for a time, or swing the
     * extractor out or in (and hold still while it swings).
     */
    static final class FlowerAction {
        static final int MOVE = 0;
        static final int HOLD = 1;
        static final int ARM_OUT = 2;
        static final int ARM_IN = 3;

        final int kind;
        /** MOVE: where to drive. HOLD and the arm: where to hold still. */
        final Pose spot;
        /** HOLD and the arm: how long. */
        final double seconds;
        /** For the Driver Station: "back up", "settle", "stroke forward", ... */
        final String name;

        FlowerAction(int kind, Pose spot, double seconds, String name) {
            this.kind = kind;
            this.spot = spot;
            this.seconds = seconds;
            this.name = name;
        }
    }

    // The FLOWER step's state while it runs.
    private List<FlowerAction> mFlowerActions = new ArrayList<>();
    private Pose mFlowerStart = new Pose(0, 0, 0);
    /** Where the robot is meant to be when the first FLOWER move starts. */
    private Pose mFlowerFrom = new Pose(0, 0, 0);
    /** Balls on the switches when the FLOWER step began, to tell if it picked any up. */
    private int mFlowerStartBalls = 0;
    /** true once this FLOWER step has used its one retry. */
    private boolean mFlowerRetried = false;
    /** Which action is running. -1 before the first; past the end when done. */
    private int mFlowerIndex = 0;
    private final ElapsedTime mFlowerTimer = new ElapsedTime();
    private double mFlowerGiveUpSeconds = 0;
    /** The robot's top speed, for each flower move's give-up time. Set in runOpMode. */
    private double mTopSpeed = 1;

    /** The paths this auto drives, in order. Runs after {@link #properties} is set up. */
    protected abstract List<Path> BuildPaths();

    /**
     * Where the robot starts, in the same measure as the auto's paths: (0, 0), facing forward,
     * for an auto measured from its start. An auto whose paths are field spots (copied from
     * the Pedro Pathing Visualizer, like Garden Side E) returns its field start here, so Pedro
     * knows where the robot really is before the first path.
     */
    protected Pose StartPose() {
        return new Pose(0, 0, 0);
    }

    /**
     * The TeleOp heading to hand over (docs/decisions/0046): which way the robot faced at its
     * start, seen from the driver, plus how far Pedro has turned it SINCE THE START. Pedro's
     * heading is measured in the auto's own measure, so the start pose's heading comes off
     * first: 0 for an auto measured from its start, the field heading for a field-spot auto.
     *
     * <pre>
     *     start facing the driver's right (-90), start pose heading 270 (field), now 300:
     *     turned 30 left since the start, so TeleOp yaw -90 + 30 = -60
     * </pre>
     *
     * @param startFacingDeg  {@link #StartFacingDeg()}, seen from the driver
     * @param startPose       {@link #StartPose()}
     * @param pedroHeadingRad Pedro's heading now, radians
     */
    static double HandoffYaw(double startFacingDeg, Pose startPose, double pedroHeadingRad) {
        double turnedDeg = Math.toDegrees(pedroHeadingRad - startPose.heading());
        return HeadingHandoff.TeleOpYaw(startFacingDeg, turnedDeg);
    }

    /**
     * Which way the robot faces on its start spot, seen from the driver, in degrees: 0 away
     * from the driver, 90 to the driver's left, -90 to the driver's right, 180 toward the
     * driver. The driver faces the hive, with the flower side to the left and the garden
     * side to the right, so a garden side auto (front at the garden) is -90 and a flower side
     * auto (front at the flowers) is 90. TeleOp uses it to keep "forward" away from the driver
     * after the auto (docs/decisions/0046). NaN (the default) = not known: TeleOp then zeroes the heading
     * at INIT, as before.
     */
    protected double StartFacingDeg() {
        return Double.NaN;
    }

    /**
     * Where the robot starts on the field, on the BLUE alliance, for the Pedro Pathing
     * Visualizer: inches from the bottom-left corner of its BIOBUZZ field (x right, y up),
     * heading in radians, 0 pointing right (docs/decisions/0051). The walls cover the outer
     * 1.25 in of the edge tiles, so the tile seams are at 22.75, 46.75, 70.75, 94.75 and
     * 118.75 in, and a robot's center against a wall is half its length off it. Red is the same spot with
     * the field turned half a turn. The robot never uses it: only the laptop tool that draws
     * the autos on the field. null (the default) = not placed, not drawn.
     */
    protected Pose FieldStartBlue() {
        return null;
    }

    @Override
    public void runOpMode() {
        // In an auto, Pedro Pathing drives the wheels, so driver control is switched off.
        botProperties.driveDisabled = true;
        // An old heading from an earlier auto must never reach TeleOp (docs/decisions/0046).
        HeadingHandoff.Clear();

        Bot bot = new Bot(this, botProperties);

        if (!PedroConstants.foresightTuned) {
            // Without tuned numbers, Pedro does not know how hard to push or when to brake.
            while (!isStopRequested()) {
                telemetry.addLine("PEDRO IS NOT TUNED YET. This auto will not move.");
                telemetry.addLine("Run AutoTune, paste the results into PedroConstants,");
                telemetry.addLine("then set foresightTuned to true. See docs/decisions/0008.");
                telemetry.update();
                idle();
            }
            return;
        }

        // Paths first, so a setting the auto changes in BuildPaths() (like autoSpeedScale)
        // is in place before the follower is built.
        List<Path> paths = BuildPaths();
        Follower follower = bot.CreateFollower();
        follower.setPose(StartPose());

        // How long each path may take before we give up on it, worked out now from how long
        // it is. Strafing is the robot's slower way to drive, so use that speed: it can only
        // give more time, never less.
        double topSpeed = PedroConstants.ForesightConfig().maxAchievableStrafeVelocity.get();
        mTopSpeed = topSpeed;
        double[] giveUpSeconds = new double[paths.size()];
        for (int i = 0; i < paths.size(); i++) {
            giveUpSeconds[i] = GiveUpSeconds(paths.get(i), botProperties, topSpeed);
        }
        bot.Init();

        while (opModeInInit()) {
            bot.StartLoop();
            bot.ShowStatus();
            telemetry.addLine("Put the robot on its start spot, facing forward.");
            telemetry.addData("Paths to drive", paths.size());
            if (botProperties.autoSpeedScale < 1) {
                telemetry.addLine(String.format("SLOW AUTO: %.0f%% speed. Put autoSpeedScale back to 1 for matches.",
                        botProperties.autoSpeedScale * 100));
            }
            bot.EndLoop();
        }

        // What the intake does between steps, until an INTAKE_ON or INTAKE_OFF changes it.
        mIntakeRunning = botProperties.autoRunScoring;
        mRollerOn = botProperties.autoIntakeRoller;
        // Autos only: with more than autoTransferPauseAboveBalls (3) balls on board, the
        // transfer waits for the next launch, so it does not pack the balls against the gates.
        bot.SetAutoTransferPause(true);
        if (botProperties.autoRunScoring) {
            // Spin up now, so the launchers are at speed by the first LAUNCH.
            bot.SpinLaunchers(true);
            // The transfer runs the whole auto. The intake roller only if autoIntakeRoller
            // says so; otherwise FLOWER steps turn it on (docs/decisions/0043).
            bot.RunIntake(true);
            bot.SetIntakeRoller(botProperties.autoIntakeRoller);
        }

        // Times how long the robot has been on this step: a path, or a LAUNCH stop.
        ElapsedTime stepTimer = new ElapsedTime();
        // Times the whole auto, from START, for "launch anyway".
        ElapsedTime autoTimer = new ElapsedTime();
        // The first step to run: an IF marker at the top is skipped like any other.
        int pathNumber = NextStep(paths, -1, mHiveUp);
        if (pathNumber >= paths.size()) {
            // Only IF markers in the list: nothing to drive. Step 0 is one; it does nothing.
            pathNumber = 0;
        }
        int pathsGivenUp = 0;
        // true while a LAUNCH_WHEN_TAG_SEEN step is still waiting for the camera.
        boolean waitingForTag = paths.get(pathNumber) == LAUNCH_WHEN_TAG_SEEN;
        // true while a LAUNCH_WHEN_TAG_SEEN step is turning to face the tag it saw.
        boolean aiming = false;
        // The heading that faces the tag, in radians. Picked once, when the tag is first seen.
        double aimHeading = 0;
        // The heading before the aim turn: where the auto's path pointed the robot. For AimLog.csv.
        double aimFromHeading = 0;
        // true while a launch step waits for the launchers to reach speed, gates still shut.
        boolean spinningUp = IsPlainLaunch(paths.get(pathNumber));
        // How many launches have opened the gates so far. The first one waits longer.
        int launchesDone = 0;
        // true for one loop when a plain launch starts: if a tag is in view, aim at it first.
        boolean aimNow = CorrectsAim(paths.get(pathNumber), botProperties);
        // true while a launch, already fast enough, waits for the speed to settle
        // (autoLaunchSettles, docs/decisions/0056).
        boolean settling = false;
        // true while the robot makes the pollen offset turn, not an aim to the tag.
        boolean offsetTurn = false;
        // Away from the LaunchSpots spots, the camera sets the speed only with autoCameraRpm.
        bot.SetCameraSetsLauncherSpeed(botProperties.autoCameraRpm);
        StartStep(bot, follower, paths.get(pathNumber), stepTimer);

        while (opModeIsActive()) {
            bot.StartLoop();
            follower.update();

            Path step = paths.get(pathNumber);
            if (waitingForTag && !botProperties.autoTagLaunchAims && bot.SeesTag()) {
                // A tag, but autos don't turn (autoTagLaunchAims off): launch the way we face.
                waitingForTag = false;
                spinningUp = true;
                bot.ShowWaitingForTag(false);
                bot.ShowLaunching(true);
                stepTimer.reset();
            } else if ((waitingForTag || aimNow) && bot.SeesTag()) {
                // A tag! Aim at the middle of its group (a hive's tags), not just this one tag.
                // Bearing is left-positive, like heading, so add it to face that middle.
                // Hold at the same spot with that heading: the robot turns in place.
                waitingForTag = false;
                spinningUp = false;
                aiming = true;
                Pose here = follower.pose();
                aimFromHeading = here.heading();
                // Aim a little off the hive's middle: the side offset for where the robot
                // stands (docs/decisions/0044) plus the pollen launcher's offset.
                aimHeading = AimHeading(here.heading(), bot.GetTagGroupBearing(),
                        bot.GetHiveSideDegrees(), bot.GetTagRange(), botProperties);
                follower.hold(new Pose(here.x(), here.y(), aimHeading));
                stepTimer.reset();
            }
            // One look only: no tag now means launch the way we are, with no waiting.
            aimNow = false;
            if (IsLaunch(step) && mPollenAimOn && !mHeadingOffsetApplied && !waitingForTag && !aiming
                    && botProperties.autoPollenAimDeg != 0) {
                // Pollen only so far: turn a few degrees to the right of the dead heading,
                // once, in place. The aim wait below holds the gates shut until it is there.
                mHeadingOffsetApplied = true;
                offsetTurn = true;
                Pose here = follower.pose();
                aimFromHeading = here.heading();
                aimHeading = here.heading() - Math.toRadians(botProperties.autoPollenAimDeg);
                follower.hold(new Pose(here.x(), here.y(), aimHeading));
                aiming = true;
                spinningUp = false;
                stepTimer.reset();
            }
            if (waitingForTag && autoTimer.seconds() >= botProperties.autoLaunchAnywayAtSeconds) {
                // No tag, and the auto is nearly over. Launch anyway, facing the way we are.
                waitingForTag = false;
                spinningUp = true;
                bot.ShowWaitingForTag(false);
                bot.ShowLaunching(true);
                stepTimer.reset();
            }
            if (aiming) {
                boolean onTarget = Math.abs(AngleBetween(follower.pose().heading(), aimHeading))
                        <= Math.toRadians(botProperties.aimDoneDegrees);
                boolean aimTookTooLong = stepTimer.seconds() >= botProperties.autoAimSeconds;
                if (onTarget || aimTookTooLong) {
                    // Facing the tag (or close enough). Now launch, like LAUNCH. The follower
                    // keeps holding this heading; the camera is not asked again.
                    aiming = false;
                    // The pollen offset turn is not an aim: nothing to write down for it.
                    boolean wasOffset = offsetTurn;
                    offsetTurn = false;
                    if (!wasOffset) {
                        // Write the turn down, so the auto's heading for this spot can be fixed.
                        Pose at = follower.pose();
                        double changeDeg = Wrap180(Math.toDegrees(aimHeading - aimFromHeading));
                        String row = String.format(Locale.US, "%s,%s,%s,%.2f,%.2f,%.1f,%.1f,%.1f,%s,%.1f,%.1f,%d",
                                Now(), getClass().getSimpleName(), SpotName(at), at.x(), at.y(),
                                Wrap180(Math.toDegrees(aimFromHeading)), Wrap180(Math.toDegrees(aimHeading)), changeDeg,
                                onTarget ? "yes" : "timed out", Wrap180(Math.toDegrees(at.heading())),
                                bot.GetTagRange(), bot.GetTagId());
                        mRpmFileStatus = AppendRow(LogFolder(), AIM_LOG_FILE, AIM_LOG_HEADER, row);
                        RobotLog.ii("AIM_LOG", "%s", row);
                    }
                    spinningUp = true;
                    bot.ShowWaitingForTag(false);
                    bot.ShowLaunching(true);
                    stepTimer.reset();
                }
            }
            if (spinningUp) {
                // Fast enough to launch: the pollen wheel at autoLaunchMinRpm or more.
                boolean nectarOnly = step == LAUNCH_NECTAR;
                boolean fastEnough;
                if (nectarOnly) {
                    fastEnough = bot.NectarLauncherAtLeast(botProperties.autoNectarLaunchMinRpm);
                } else {
                    fastEnough = bot.PollenLauncherAtLeast(botProperties.autoLaunchMinRpm);
                }
                boolean openNow = false;
                if (settling) {
                    // Speed locked: open once it has settled, or the settle timed out.
                    boolean settled = nectarOnly ? bot.NectarLaunchSettled() : bot.LaunchSettled();
                    if (settled) {
                        settling = false;
                        if (nectarOnly) {
                            bot.CancelNectarLaunchSettle();
                        } else {
                            bot.CancelLaunchSettle();
                        }
                        openNow = true;
                    }
                } else if (ReadyToOpen(fastEnough, stepTimer.seconds(), launchesDone == 0, botProperties)) {
                    if (SettlesBeforeLaunch(step, botProperties)) {
                        // Fast enough: now lock the speed and let it settle (0056).
                        settling = true;
                        if (nectarOnly) {
                            bot.BeginNectarLaunchSettle();
                        } else {
                            bot.BeginLaunchSettle();
                        }
                    } else {
                        openNow = true;
                    }
                }
                if (openNow) {
                    // Up to speed (or waited as long as allowed): open the gates. The launch
                    // time counts from now. The rollers start once the gates are fully open.
                    spinningUp = false;
                    launchesDone = launchesDone + 1;
                    if (!aimedThisLaunch(step) && bot.SeesTag()) {
                        // Not turned to the hive: write down the turn aim would have made.
                        Pose at = follower.pose();
                        double wouldDeg = Math.toDegrees(AimHeading(at.heading(), bot.GetTagGroupBearing(),
                                bot.GetHiveSideDegrees(), bot.GetTagRange(), botProperties));
                        double nowDeg = Math.toDegrees(at.heading());
                        String row = String.format(Locale.US, "%s,%s,%s,%.2f,%.2f,%.1f,%.1f,%.1f,%s,%.1f,%.1f,%d",
                                Now(), getClass().getSimpleName(), SpotName(at), at.x(), at.y(),
                                Wrap180(nowDeg), Wrap180(wouldDeg), Wrap180(wouldDeg - nowDeg),
                                "not turned", Wrap180(nowDeg), bot.GetTagRange(), bot.GetTagId());
                        mRpmFileStatus = AppendRow(LogFolder(), AIM_LOG_FILE, AIM_LOG_HEADER, row);
                        RobotLog.ii("AIM_LOG", "%s", row);
                    }
                    bot.OpenLaunchGates(true, !nectarOnly, true);
                    // The intake roller feeds the launch too, even where it is off between
                    // steps, so a ball stuck low is pushed up. Back to before at the end.
                    bot.SetIntakeRoller(true);
                    stepTimer.reset();
                }
            }
            boolean launching = IsLaunch(step);
            boolean pathFinished;
            if (waitingForTag || aiming || spinningUp) {
                pathFinished = false;
            } else if (step == FLOWER) {
                pathFinished = FlowerStep(bot, follower);
            } else if (step == INTAKE_ON || step == INTAKE_OFF || step == FLOWER_OUT || step == FLOWER_IN
                    || step == DEAD_HEADING) {
                // Done the moment it starts: StartStep already switched the intake or the arm.
                pathFinished = true;
            } else if (step == LOG_RPM) {
                // Hold still until the robot has really stopped, then write the speeds down.
                pathFinished = stepTimer.seconds() >= botProperties.autoLogRpmWaitSeconds;
                if (pathFinished) {
                    Pose at = follower.pose();
                    // The camera's speeds, even where LaunchSpots already holds a fixed one.
                    String line = String.format("at (%.1f, %.1f) facing %.0f: pollen %.0f, nectar %.0f RPM, range %.1f in (group %.1f), tag %d",
                            at.x(), at.y(), Math.toDegrees(at.heading()), bot.CameraPollenRpm(),
                            bot.CameraNectarRpm(), bot.GetTagRange(), bot.GetTagGroupRange(), bot.GetTagId());
                    mRpmLog.add(line);
                    RobotLog.ii("RPM_LOG", "spot %d %s", mRpmLog.size(), line);
                    // Where aim assist would turn to from here, had this been a launch.
                    String aimCols = ",";
                    if (bot.SeesTag()) {
                        double aimDeg = Math.toDegrees(AimHeading(at.heading(), bot.GetTagGroupBearing(),
                                bot.GetHiveSideDegrees(), bot.GetTagRange(), botProperties));
                        aimCols = String.format(Locale.US, "%.1f,%.1f", Wrap180(aimDeg),
                                Wrap180(aimDeg - Math.toDegrees(at.heading())));
                        mRpmLog.set(mRpmLog.size() - 1, line + String.format(Locale.US, ", aim turns %+.1f deg",
                                Wrap180(aimDeg - Math.toDegrees(at.heading()))));
                    }
                    String row = String.format(Locale.US, "%s,%s,%s,%.2f,%.2f,%.1f,%.0f,%.0f,%.1f,%.1f,%d,%s",
                            Now(), getClass().getSimpleName(), SpotName(at), at.x(), at.y(),
                            Math.toDegrees(at.heading()), bot.CameraPollenRpm(), bot.CameraNectarRpm(),
                            bot.GetTagRange(), bot.GetTagGroupRange(), bot.GetTagId(), aimCols);
                    mRpmFileStatus = AppendRow(LogFolder(), RPM_LOG_FILE, RPM_LOG_HEADER, row);
                }
            } else if (IsDwell(step)) {
                // Hold still for this DWELL's own seconds.
                pathFinished = stepTimer.seconds() >= DwellSeconds(step);
            } else if (step == FLOWER_DWELL) {
                // Hold still where the last path ended, then go on.
                pathFinished = stepTimer.seconds() >= botProperties.autoFlowerDwellStepSeconds;
            } else if (step == WAIT_UNTIL_SECONDS_LEFT) {
                // Hold still until the auto is down to its last autoWaitUntilSecondsLeft seconds.
                pathFinished = WaitOver(autoTimer.seconds(), botProperties);
            } else if (step == WAIT_FOR_GARDEN_SIDE_UP || step == WAIT_FOR_FLOWER_SIDE_UP) {
                // Watch the hive until the side we want is up, or the time limit.
                HiveUp wanted = HiveUp.GARDEN_SIDE;
                boolean timeUp = TipWaitOver(autoTimer.seconds(), botProperties);
                if (step == WAIT_FOR_FLOWER_SIDE_UP) {
                    wanted = HiveUp.FLOWER_SIDE;
                    timeUp = autoTimer.seconds() >= botProperties.autoFlowerSideWaitSeconds;
                }
                // Always look this long, even if we got here after the time limit.
                timeUp = timeUp && stepTimer.seconds() >= botProperties.autoTipLookSeconds;
                // Ask "did it tip?" every autoGardenTipPollSeconds (0.05) for the garden side,
                // autoTipPollSeconds (0.1) for the flower side, every tag in view, and once
                // more at the time limit. TipLog.csv gets each change of answer.
                // The garden side wait is for the SECOND tip: with autoGardenWaitNeedsTipAway,
                // garden side up only counts once the hive has been seen tipped away (flower
                // side up), so a hive still garden-up from the start is not taken for it.
                boolean needsAway = step == WAIT_FOR_GARDEN_SIDE_UP && botProperties.autoGardenWaitNeedsTipAway;
                boolean seenUp = false;
                if (stepTimer.seconds() >= mNextTipLookAt || timeUp) {
                    double every = step == WAIT_FOR_GARDEN_SIDE_UP
                            ? botProperties.autoGardenTipPollSeconds : botProperties.autoTipPollSeconds;
                    mNextTipLookAt = stepTimer.seconds() + every;
                    String result;
                    if (needsAway && !mTipAwaySeen) {
                        mTipAwaySeen = bot.SeesSideUp(wanted.OtherSide());
                        result = mTipAwaySeen ? "tipped away" : "waiting for it to tip away";
                    } else {
                        seenUp = bot.SeesSideUp(wanted);
                        result = seenUp ? "UP" : "not yet";
                    }
                    String look = bot.TipLookText();
                    mTipLooks = mTipLooks + 1;
                    mTipLookNow = String.format(Locale.US, "look %d: %s -> %s", mTipLooks, look, result);
                    // To the file only when the answer changes (and the first and last look),
                    // so writing doesn't slow the loop that is watching the hive.
                    boolean answerDone = seenUp || timeUp;
                    if (!result.equals(mLastTipResult) || answerDone) {
                        mLastTipResult = result;
                        mRpmFileStatus = AppendRow(LogFolder(), TIP_LOG_FILE, TIP_LOG_HEADER,
                                String.format(Locale.US, "%s,%s,%s,%.2f,%s,%s", Now(), getClass().getSimpleName(),
                                        StepText(step, null), autoTimer.seconds(), look, result));
                    }
                }
                HiveUp seen = seenUp ? wanted : HiveUp.NOTHING;
                if (seenUp || timeUp) {
                    String gaveUp = needsAway && !mTipAwaySeen ? "GAVE UP, never saw it tip away" : "GAVE UP";
                    mTipWaitResult = String.format("%s after %.1f s, %d looks: %s",
                            seenUp ? "SEEN" : gaveUp, autoTimer.seconds(), mTipLooks, bot.TipLookText());
                    RobotLog.ii("PedroAuto", "%s %s", StepText(step, null), mTipWaitResult);
                }
                if (seenUp) {
                    mHiveUp = seen;
                    mTipChecked = true;
                    pathFinished = true;
                } else if (timeUp) {
                    mHiveUp = HiveUp.NOTHING;
                    mTipChecked = true;
                    pathFinished = true;
                } else {
                    pathFinished = false;
                }
            } else if (step == WAIT_FOR_TIP) {
                // Watch for either side to come up, for at most autoTipWaitSeconds.
                boolean timeUp = stepTimer.seconds() >= botProperties.autoTipWaitSeconds;
                HiveUp seen = HiveUp.NOTHING;
                if (stepTimer.seconds() >= mNextTipLookAt) {
                    mNextTipLookAt = stepTimer.seconds() + botProperties.autoTipPollSeconds;
                    if (bot.SeesSideUp(HiveUp.FLOWER_SIDE)) {
                        seen = HiveUp.FLOWER_SIDE;
                    } else if (bot.SeesSideUp(HiveUp.GARDEN_SIDE)) {
                        seen = HiveUp.GARDEN_SIDE;
                    }
                    LogTipLook(bot, step, autoTimer.seconds(), HiveUpText(seen), seen.Tipped() || timeUp);
                }
                pathFinished = seen.Tipped() || timeUp;
                if (pathFinished) {
                    mHiveUp = seen;
                    mTipChecked = true;
                }
            } else if (step == WAIT_FOR_FED_FLOWER_SIDE_UP) {
                // Fed and the flower side up: go now. If not, the last looks start with
                // autoWaitUntilSecondsLeft left and go on for autoTipLookSeconds.
                boolean lastLooks = WaitOver(autoTimer.seconds(), botProperties);
                boolean timeUp = WaitOver(autoTimer.seconds() - botProperties.autoTipLookSeconds, botProperties);
                if (bot.BallsSeen() < botProperties.autoFedBallCount) {
                    mFedSince = -1;
                } else if (mFedSince < 0) {
                    mFedSince = stepTimer.seconds();
                }
                double fedFor = mFedSince < 0 ? 0 : stepTimer.seconds() - mFedSince;
                boolean fed = Fed(bot.BallSensorsFound(), fedFor, botProperties);
                boolean up = false;
                if ((fed || lastLooks) && stepTimer.seconds() >= mNextTipLookAt) {
                    mNextTipLookAt = stepTimer.seconds() + botProperties.autoTipPollSeconds;
                    up = bot.SeesSideUp(HiveUp.FLOWER_SIDE);
                    String result = (up ? "flower side UP" : "not up") + (fed ? ", fed" : ", time");
                    LogTipLook(bot, step, autoTimer.seconds(), result, up || timeUp);
                } else if (!fed && !lastLooks) {
                    mTipLookNow = String.format(Locale.US, "waiting to be fed: %d balls", bot.BallsSeen());
                }
                pathFinished = up || timeUp;
                if (pathFinished) {
                    mHiveUp = up ? HiveUp.FLOWER_SIDE : HiveUp.NOTHING;
                    mTipChecked = true;
                }
            } else if (step == LOOK_BEFORE_GARDEN_LAUNCH || step == LOOK_BEFORE_FLOWER_LAUNCH) {
                // A quick look: is the side this launch needs up? The other side seen up
                // (and ours never): skip the launch that comes next.
                HiveUp wanted = step == LOOK_BEFORE_GARDEN_LAUNCH ? HiveUp.GARDEN_SIDE : HiveUp.FLOWER_SIDE;
                boolean timeUp = stepTimer.seconds() >= botProperties.autoLaunchLookSeconds
                        || !botProperties.autoLaunchLooks;
                boolean wantedSeen = false;
                if (botProperties.autoLaunchLooks && stepTimer.seconds() >= mNextTipLookAt) {
                    mNextTipLookAt = stepTimer.seconds() + botProperties.autoTipPollSeconds;
                    wantedSeen = bot.SeesSideUp(wanted);
                    if (!wantedSeen && bot.SeesSideUp(wanted.OtherSide())) {
                        mLookOtherSeen = true;
                    }
                    String result = wantedSeen ? "UP: launch" : (mLookOtherSeen ? "other side up" : "nothing seen");
                    LogTipLook(bot, step, autoTimer.seconds(), result, wantedSeen || timeUp);
                }
                pathFinished = wantedSeen || timeUp;
                if (pathFinished) {
                    mSkipNextLaunch = SkipsLaunch(wantedSeen, mLookOtherSeen, botProperties);
                }
            } else if (step == CHECK_TIPPED) {
                // Look at the hive until a tipped tag is seen, or the look time is up.
                HiveUp seen = bot.SeesHiveUp();
                if (seen.Tipped()) {
                    mHiveUp = seen;
                    mTipChecked = true;
                    pathFinished = true;
                } else if (stepTimer.seconds() >= botProperties.autoTipLookSeconds) {
                    mHiveUp = HiveUp.NOTHING;
                    mTipChecked = true;
                    pathFinished = true;
                } else {
                    pathFinished = false;
                }
            } else if (IsBranchMarker(step)) {
                // The IF steps and END_IF: NextStep() skips them. Only here when the
                // list holds nothing else.
                pathFinished = true;
            } else if (launching) {
                pathFinished = LaunchDone(step, stepTimer.seconds(), bot.BallsEmptyForSeconds(),
                        bot.BallSensorsFound(), botProperties);
            } else {
                boolean tookTooLong = stepTimer.seconds() >= giveUpSeconds[pathNumber];
                if (follower.following() && tookTooLong) {
                    // Stuck, maybe on a ball pinned against the wall. Stop pushing: hold
                    // where the robot is now, and count this path as done.
                    follower.hold(follower.pose());
                    pathsGivenUp = pathsGivenUp + 1;
                }
                pathFinished = !follower.following();
            }
            if (launching && pathFinished) {
                // The launch time is up: close the gates and stop flashing the light. The
                // intake roller goes back to what it did before the launch.
                bot.ShowLaunching(false);
                bot.OpenLaunchGates(false);
                bot.SetIntakeRoller(mRollerOn);
            }
            // The next step, skipping the IF steps that don't match the hive.
            int nextStep = NextStep(paths, pathNumber, mHiveUp);
            if (pathFinished && mSkipNextLaunch) {
                // A look step said no: jump over the launch that comes next.
                mSkipNextLaunch = false;
                if (nextStep < paths.size() && IsLaunch(paths.get(nextStep))) {
                    int afterLaunch = NextStep(paths, nextStep, mHiveUp);
                    // Nothing after that launch: look again, in case the side comes up.
                    nextStep = afterLaunch < paths.size() ? afterLaunch : pathNumber;
                }
            }
            boolean morePathsLeft = nextStep < paths.size();
            if (pathFinished && morePathsLeft) {
                pathNumber = nextStep;
                waitingForTag = paths.get(pathNumber) == LAUNCH_WHEN_TAG_SEEN;
                spinningUp = IsPlainLaunch(paths.get(pathNumber));
                aimNow = CorrectsAim(paths.get(pathNumber), botProperties);
                StartStep(bot, follower, paths.get(pathNumber), stepTimer);
            }

            // An auto has no gamepads, so there is no HandleUserInput() here.
            bot.Process();

            Pose where = follower.pose();
            // Every loop, so TeleOp gets the heading from the moment the auto stops.
            if (!Double.isNaN(StartFacingDeg())) {
                HeadingHandoff.Save(HandoffYaw(StartFacingDeg(), StartPose(), where.heading()),
                        HeadingHandoff.NowSeconds());
            }
            // Grouped, so each block can be switched off on the dashboard (Telemetry group).
            if (bot.TelemetryOn(TelemetryGroup.AUTO_STEP)) {
                telemetry.addData("Step", "%d of %d: %s", pathNumber + 1, paths.size(),
                        StepText(step, where));
                int upNext = NextStep(paths, pathNumber, mHiveUp);
                if (upNext < paths.size()) {
                    telemetry.addData("Next step", "%d: %s", upNext + 1, StepText(paths.get(upNext), null));
                } else {
                    telemetry.addData("Next step", "none: the last step");
                }
                if (step == FLOWER) {
                    String doing = "done";
                    if (mFlowerIndex >= 0 && mFlowerIndex < mFlowerActions.size()) {
                        doing = mFlowerActions.get(mFlowerIndex).name;
                    }
                    telemetry.addData("Flower", "%d of %d: %s%s", mFlowerIndex + 1, mFlowerActions.size(), doing,
                            mFlowerRetried ? " (retry)" : "");
                } else if (!launching && !IsMarker(step)) {
                    telemetry.addData("Give up on this step after (s)", "%.1f (now %.1f)",
                            giveUpSeconds[pathNumber], stepTimer.seconds());
                }
                telemetry.addData("Steps given up (took too long)", pathsGivenUp);
                telemetry.addData("Done", pathFinished && !morePathsLeft);
                telemetry.addData("Auto time (s)", "%.1f", autoTimer.seconds());
            }
            if (bot.TelemetryOn(TelemetryGroup.AUTO_LAUNCH)) {
                telemetry.addData("Waiting for a tag", waitingForTag);
                telemetry.addData("Aiming at the tag", aiming);
                if (settling) {
                    telemetry.addData("Waiting for launchers to reach speed", "settling: %s",
                            step == LAUNCH_NECTAR ? bot.NectarLaunchSettleStatus() : bot.LaunchSettleStatus());
                } else if (spinningUp) {
                    double limit = botProperties.autoSpinUpSeconds;
                    if (launchesDone == 0) {
                        limit = botProperties.autoFirstSpinUpSeconds;
                    }
                    boolean nectarOnly = step == LAUNCH_NECTAR;
                    telemetry.addData("Waiting for launchers to reach speed", "yes, %s %.0f of %.0f RPM, %.1f of at most %.1f s%s",
                            nectarOnly ? "nectar" : "pollen",
                            nectarOnly ? bot.NectarLauncherRpm() : bot.PollenLauncherRpm(),
                            nectarOnly ? botProperties.autoNectarLaunchMinRpm : botProperties.autoLaunchMinRpm,
                            stepTimer.seconds(), limit, launchesDone == 0 ? " (first launch)" : "");
                } else {
                    telemetry.addData("Waiting for launchers to reach speed", "no");
                }
                telemetry.addData("Launching", !waitingForTag && !aiming && !spinningUp && launching);
                if (launching && !spinningUp) {
                    telemetry.addData("Balls left", "%d on the switches, empty for %.2f of %.2f s",
                            bot.BallsSeen(), bot.BallsEmptyForSeconds(), botProperties.autoEmptyClearSeconds);
                }
                if (launching || aiming || waitingForTag) {
                    // How far the hive is from the middle of the camera: 0 is centered.
                    telemetry.addData("Hive bearing off center (deg)", "%.1f (aim done within %.1f)",
                            bot.GetTagGroupBearing(), botProperties.aimDoneDegrees);
                }
                if (step == WAIT_FOR_FLOWER_SIDE_UP) {
                    telemetry.addData("Hive tipped", "waiting for flower side up, auto %.1f of at most %.1f s",
                            autoTimer.seconds(), botProperties.autoFlowerSideWaitSeconds);
                } else if (step == WAIT_FOR_GARDEN_SIDE_UP) {
                    telemetry.addData("Hive tipped", "waiting for garden side up, auto %.1f of at most %.1f s",
                            autoTimer.seconds(),
                            botProperties.autoLengthSeconds - botProperties.autoTipAgainSecondsLeft);
                } else if (step == CHECK_TIPPED) {
                    telemetry.addData("Hive tipped", "looking, %.1f of at most %.1f s",
                            stepTimer.seconds(), botProperties.autoTipLookSeconds);
                } else if (mTipChecked) {
                    telemetry.addData("Hive tipped", HiveUpText(mHiveUp));
                } else {
                    telemetry.addData("Hive tipped", "not checked yet");
                }
                if (IsTipLookStep(step)) {
                    telemetry.addData("Tip look now", mTipLookNow);
                }
                if (!mTipWaitResult.isEmpty()) {
                    telemetry.addData("Last tip wait", mTipWaitResult);
                }
                if (!mRpmFileStatus.isEmpty()) {
                    telemetry.addData("Log file", mRpmFileStatus);
                }
                for (int i = 0; i < mRpmLog.size(); i++) {
                    telemetry.addData("RPM spot " + (i + 1), mRpmLog.get(i));
                }
                telemetry.addData("Launchers at speed", bot.LaunchersAtSpeed());
                telemetry.addData("Launch speed", mLaunchRpmSource);
                telemetry.addData("Flower arm", mArmOut ? "out" : "in");
            }
            if (bot.TelemetryOn(TelemetryGroup.POSE)) {
                telemetry.addData("x (forward, in)", where.x());
                telemetry.addData("y (left, in)", where.y());
                telemetry.addData("Heading (deg)", Math.toDegrees(where.heading()));
                if (!Double.isNaN(StartFacingDeg())) {
                    // What TeleOp will be told: 0 = facing away from the driver, 90 = to the left.
                    telemetry.addData("TeleOp yaw to hand over (deg)",
                            HandoffYaw(StartFacingDeg(), StartPose(), where.heading()));
                }
            }
            bot.EndLoop();
        }

        follower.stop();
    }

    /**
     * The most time a path may take, in seconds, before the auto gives up on it:
     *
     * <pre>
     *     (drive time + turn time) x margin + extra
     * </pre>
     *
     * Drive time is the path's length at the auto's speed. Turn time is how far the heading
     * changes, in quarter turns, times the time one quarter turn takes. The margin and the
     * extra are room for speeding up and slowing down. Every number is in BotProperties.
     *
     * @param topSpeed the robot's top speed, in inches per second
     */
    static double GiveUpSeconds(Path path, BotProperties properties, double topSpeed) {
        double lengthIn = 0;
        for (PathSegment segment : path.getSegments()) {
            lengthIn = lengthIn + segment.curve.length();
        }
        double driveSeconds = lengthIn / topSpeed;

        // The heading change, from -180 to 180 degrees, so a turn from -90 to 180 counts
        // as the 90 it really is and not 270.
        double headingChange = AngleBetween(path.get(0).heading(), path.endPose().heading());
        double quarterTurns = Math.abs(headingChange) / Math.toRadians(90);
        double turnSeconds = quarterTurns * properties.autoQuarterTurnSeconds;

        // A slower auto needs more time for the same path.
        double seconds = (driveSeconds + turnSeconds) / properties.autoSpeedScale;
        return seconds * properties.autoGiveUpMargin + properties.autoGiveUpExtraSeconds;
    }

    /**
     * The heading that aims the pollen launcher at the hive, from the heading now and the
     * hive's bearing in the camera: turn by the bearing, less where the hive should sit once
     * aimed for pollen ({@link LaunchChoice#AimAtDeg}: the side offset plus the pollen
     * launcher's offset from the camera). Radians in and out, the bearing and side in
     * degrees, the range in inches (0 = not known).
     */
    static double AimHeading(double headingNow, double hiveBearingDeg, double sideDeg,
                             double rangeIn, BotProperties properties) {
        double aimAt = LaunchChoice.POLLEN.AimAtDeg(sideDeg, rangeIn, properties);
        double turnDeg = AimAssist.AimError(hiveBearingDeg, aimAt);
        return headingNow + Math.toRadians(turnDeg);
    }

    /**
     * Does this step turn to a tag before it launches, if one is in view as it starts? The
     * plain launches, with autoLaunchesCorrectAim on. LAUNCH_WHEN_TAG_SEEN always aims, and
     * waits for its tag.
     */
    static boolean CorrectsAim(Path step, BotProperties properties) {
        return properties.autoLaunchesCorrectAim && IsPlainLaunch(step);
    }

    /**
     * Does this launch step lock the speed and wait for it to settle before the gates open
     * (docs/decisions/0056)? Every launch with autoLaunchSettles on; LAUNCH_WHEN_TAG_SEEN
     * also with autoTagLaunchSettles on, since the tag has just set a new target.
     */
    static boolean SettlesBeforeLaunch(Path step, BotProperties properties) {
        if (properties.autoLaunchSettles) {
            return true;
        }
        return step == LAUNCH_WHEN_TAG_SEEN && properties.autoTagLaunchSettles;
    }

    /**
     * May a LAUNCH step open the gates yet? Yes once the pollen launcher spins at
     * autoLaunchMinRpm or faster. If it never gets there, yes anyway after autoSpinUpSeconds, or
     * after autoFirstSpinUpSeconds for the first launch of the auto, so a slow or broken
     * launcher can't freeze the auto.
     *
     * @param fastEnough    true when the pollen launcher is at autoLaunchMinRpm or faster
     * @param waitedSeconds how long this launch has waited so far
     * @param firstLaunch   true for the first launch of this auto
     */
    static boolean ReadyToOpen(boolean fastEnough, double waitedSeconds, boolean firstLaunch,
                               BotProperties properties) {
        if (fastEnough) {
            return true;
        }
        double limit = properties.autoSpinUpSeconds;
        if (firstLaunch) {
            limit = properties.autoFirstSpinUpSeconds;
        }
        return waitedSeconds >= limit;
    }

    /**
     * How far to turn from one heading to another, in radians, from -180 to 180 degrees.
     * So a turn from -90 to 180 counts as the 90 it really is, not 270.
     */
    static double AngleBetween(double fromHeading, double toHeading) {
        double change = toHeading - fromHeading;
        return Math.atan2(Math.sin(change), Math.cos(change));
    }

    /** true for the IF steps and END_IF: steps that only choose what runs next. */
    static boolean IsBranchMarker(Path step) {
        return step == IF_TIPPED || step == IF_NOT_TIPPED || step == IF_GARDEN_SIDE_UP
                || step == IF_FLOWER_SIDE_UP || step == END_IF;
    }

    /** Is this IF step true for what the last CHECK_TIPPED saw? */
    static boolean IfMatches(Path ifStep, HiveUp hiveUp) {
        if (ifStep == IF_TIPPED) {
            return hiveUp.Tipped();
        }
        if (ifStep == IF_NOT_TIPPED) {
            return hiveUp == HiveUp.NOTHING;
        }
        if (ifStep == IF_GARDEN_SIDE_UP) {
            return hiveUp == HiveUp.GARDEN_SIDE;
        }
        if (ifStep == IF_FLOWER_SIDE_UP) {
            return hiveUp == HiveUp.FLOWER_SIDE;
        }
        return false;
    }

    /** The last CHECK_TIPPED's answer, for the Driver Station. */
    static String HiveUpText(HiveUp hiveUp) {
        if (hiveUp == HiveUp.GARDEN_SIDE) {
            return "YES, garden side";
        }
        if (hiveUp == HiveUp.FLOWER_SIDE) {
            return "YES, flower side";
        }
        if (hiveUp == HiveUp.UNKNOWN_SIDE) {
            return "YES, side not known (tag on neither side's list)";
        }
        return "no";
    }

    /**
     * Is a WAIT_UNTIL_SECONDS_LEFT over? Yes once the auto has run
     * {@code autoLengthSeconds - autoWaitUntilSecondsLeft} seconds from START.
     */
    static boolean WaitOver(double autoSeconds, BotProperties p) {
        return autoSeconds >= p.autoLengthSeconds - p.autoWaitUntilSecondsLeft;
    }

    /**
     * Has a WAIT_FOR_GARDEN_SIDE_UP run out of time? Yes once the auto has run
     * {@code autoLengthSeconds - autoTipAgainSecondsLeft} seconds from START.
     */
    static boolean TipWaitOver(double autoSeconds, BotProperties p) {
        return autoSeconds >= p.autoLengthSeconds - p.autoTipAgainSecondsLeft;
    }

    /** The LaunchSpots spot with fixed speeds at this pose, or null (the camera sets them). */
    static LaunchSpots.Spot FixedRpmSpot(Pose at, BotProperties p) {
        if (!p.autoFixedRpm) {
            return null;
        }
        return LaunchSpots.Near(at.x(), at.y(), p.autoFixedRpmRadiusIn);
    }

    /** Hold a spot's fixed speeds, or (null) go back to the camera. Logged on each change. */
    private void UseLaunchSpot(Bot bot, LaunchSpots.Spot spot, String why) {
        String text = spot == null ? "camera"
                : String.format("FIXED %s: pollen %.0f, nectar %.0f", spot.name, spot.pollenRpm, spot.nectarRpm);
        if (spot == null) {
            bot.ClearFixedLauncherRpm();
        } else {
            bot.SetFixedLauncherRpm(spot.pollenRpm, spot.nectarRpm);
        }
        if (!text.equals(mLaunchRpmSource)) {
            RobotLog.ii("PedroAuto", "launch speed (%s): %s", why, text);
        }
        mLaunchRpmSource = text;
    }

    /** Did this launch step turn to the hive before launching? */
    private boolean aimedThisLaunch(Path step) {
        if (step == LAUNCH_WHEN_TAG_SEEN) {
            return botProperties.autoTagLaunchAims;
        }
        return CorrectsAim(step, botProperties);
    }

    /** true for any marker step: one the robot never drives (LAUNCH, FLOWER, IF_TIPPED, ...). */
    static boolean IsMarker(Path step) {
        return IsLaunch(step) || step == FLOWER || step == FLOWER_OUT || step == FLOWER_IN
                || step == DEAD_HEADING || step == FLOWER_DWELL || IsDwell(step) || step == LOG_RPM || step == WAIT_UNTIL_SECONDS_LEFT || step == INTAKE_ON || step == INTAKE_OFF || step == CHECK_TIPPED
                || IsTipLookStep(step)
                || IsBranchMarker(step);
    }

    /**
     * What a step is, for the Driver Station: a marker's name, or where a drive goes.
     *
     * @param where where the robot is now, to show how far is left. null: leave that out.
     */
    static String StepText(Path step, Pose where) {
        if (step == LAUNCH) {
            return "LAUNCH";
        } else if (step == LAUNCH_WHEN_TAG_SEEN) {
            return "LAUNCH_WHEN_TAG_SEEN";
        } else if (step == LAUNCH_NECTAR) {
            return "LAUNCH_NECTAR";
        } else if (step == LAUNCH_UNTIL_EMPTY) {
            return "LAUNCH_UNTIL_EMPTY";
        } else if (step == FLOWER) {
            return "FLOWER";
        } else if (step == FLOWER_OUT) {
            return "FLOWER_OUT";
        } else if (step == FLOWER_IN) {
            return "FLOWER_IN";
        } else if (step == FLOWER_DWELL) {
            return "FLOWER_DWELL";
        } else if (step == DEAD_HEADING) {
            return "DEAD_HEADING";
        } else if (IsDwell(step)) {
            return String.format(Locale.US, "DWELL %.1f s", DwellSeconds(step));
        } else if (step == LOG_RPM) {
            return "LOG_RPM";
        } else if (step == WAIT_UNTIL_SECONDS_LEFT) {
            return "WAIT_UNTIL_SECONDS_LEFT";
        } else if (step == INTAKE_ON) {
            return "INTAKE_ON";
        } else if (step == INTAKE_OFF) {
            return "INTAKE_OFF";
        } else if (step == WAIT_FOR_GARDEN_SIDE_UP) {
            return "WAIT_FOR_GARDEN_SIDE_UP";
        } else if (step == WAIT_FOR_FLOWER_SIDE_UP) {
            return "WAIT_FOR_FLOWER_SIDE_UP";
        } else if (step == WAIT_FOR_TIP) {
            return "WAIT_FOR_TIP";
        } else if (step == WAIT_FOR_FED_FLOWER_SIDE_UP) {
            return "WAIT_FOR_FED_FLOWER_SIDE_UP";
        } else if (step == LOOK_BEFORE_GARDEN_LAUNCH) {
            return "LOOK_BEFORE_GARDEN_LAUNCH";
        } else if (step == LOOK_BEFORE_FLOWER_LAUNCH) {
            return "LOOK_BEFORE_FLOWER_LAUNCH";
        } else if (step == CHECK_TIPPED) {
            return "CHECK_TIPPED";
        } else if (IsBranchMarker(step)) {
            return "IF marker";
        }
        Pose end = step.endPose();
        String text = String.format("drive to (%.1f, %.1f) facing %.0f deg",
                end.x(), end.y(), Math.toDegrees(end.heading()));
        if (where != null) {
            text = text + String.format(", %.1f in left", Math.hypot(end.x() - where.x(), end.y() - where.y()));
        }
        return text;
    }

    /** true for a launch that stops where the robot is and spins up first: LAUNCH, LAUNCH_NECTAR, LAUNCH_UNTIL_EMPTY. */
    static boolean IsPlainLaunch(Path step) {
        return step == LAUNCH || step == LAUNCH_NECTAR || step == LAUNCH_UNTIL_EMPTY;
    }

    /** true for any launch step, with or without waiting for a tag. */
    static boolean IsLaunch(Path step) {
        return IsPlainLaunch(step) || step == LAUNCH_WHEN_TAG_SEEN;
    }

    /**
     * Is this launch over? Every launch ends once every ball switch has read empty for
     * {@code autoEmptyClearSeconds} (the balls have all cleared the transfer and launcher) and
     * the gates have had time to swing open, or at its time limit, whichever comes first. The
     * time limit is {@code autoLaunchSeconds}, or {@code autoLaunchUntilEmptyMaxSeconds} for
     * LAUNCH_UNTIL_EMPTY, which waits longer. With no ball switch in the robot, or with
     * {@code autoLaunchEndsWhenEmpty} off, only LAUNCH_UNTIL_EMPTY still watches the switches;
     * the others just run {@code autoLaunchSeconds}.
     *
     * @param secondsOpen how long since the gates opened
     * @param emptyFor    how long every ball switch has read empty, in a row
     */
    static boolean LaunchDone(Path step, double secondsOpen, double emptyFor,
                              boolean sensorsFound, BotProperties p) {
        boolean untilEmpty = step == LAUNCH_UNTIL_EMPTY;
        if (!sensorsFound) {
            return secondsOpen >= p.autoLaunchSeconds;
        }
        double timeLimit = untilEmpty ? p.autoLaunchUntilEmptyMaxSeconds : p.autoLaunchSeconds;
        if (secondsOpen >= timeLimit) {
            return true;
        }
        if (!untilEmpty && !p.autoLaunchEndsWhenEmpty) {
            return false;
        }
        // Not before the gates have swung open: balls can't have gone yet.
        boolean gatesOpen = secondsOpen >= LaunchGates.OpenSeconds(p);
        return gatesOpen && emptyFor >= p.autoEmptyClearSeconds;
    }

    /**
     * Which step runs after step {@code from}, given the hive's answer. IF steps are never
     * run themselves: they only choose. The steps under an IF step, up to the next IF step
     * or END_IF, run when that IF step is true for the answer ({@link #IfMatches}).
     *
     * <pre>
     *     0 CHECK_TIPPED  1 IF_TIPPED  2 toFlower  3 IF_NOT_TIPPED  4 LAUNCH  5 END_IF  6 toEnd
     *     tipped:     after 0 comes 2; after 2 comes 6 (the not-tipped steps are skipped)
     *     not tipped: after 0 comes 4; after 4 comes 6
     * </pre>
     *
     * @param from   the step that just finished. -1 for the first step of the auto.
     * @param hiveUp the last CHECK_TIPPED's answer
     * @return the next step's number, or {@code paths.size()} when no steps are left
     */
    static int NextStep(List<Path> paths, int from, HiveUp hiveUp) {
        int i = from + 1;
        while (i < paths.size()) {
            Path step = paths.get(i);
            if (step == END_IF) {
                i = i + 1;
            } else if (IsBranchMarker(step)) {
                if (IfMatches(step, hiveUp)) {
                    i = i + 1;   // into this IF step's steps
                } else {
                    // Skip its steps: on to the next IF step, or the END_IF.
                    i = NextBranchMarker(paths, i);
                }
            } else {
                return i;
            }
        }
        return paths.size();
    }

    /**
     * The next IF step or END_IF after step {@code from}. None found: {@code paths.size()},
     * so the rest of the list is skipped.
     */
    private static int NextBranchMarker(List<Path> paths, int from) {
        for (int i = from + 1; i < paths.size(); i++) {
            if (IsBranchMarker(paths.get(i))) {
                return i;
            }
        }
        return paths.size();
    }

    /** Start one step from the list: drive a path, stop and launch, or stop and wait for a tag. */
    private void StartStep(Bot bot, Follower follower, Path step, ElapsedTime stepTimer) {
        stepTimer.reset();
        if (IsTipLookStep(step)) {
            // The first look right away.
            mLookOtherSeen = false;
            mFedSince = -1;
            mTipLooks = 0;
            mTipLookNow = "first look";
            mTipAwaySeen = false;
            mLastTipResult = "";
            mNextTipLookAt = 0;
        }
        if (!IsMarker(step) || step == FLOWER) {
            // The robot is about to move: the next launch gets its pollen offset turn again.
            mHeadingOffsetApplied = false;
        }
        // Fixed launcher speeds (LaunchSpots): a drive picks them by where it ends, so the
        // wheels spin up on the way; a launch by where the robot is.
        if (IsLaunch(step)) {
            UseLaunchSpot(bot, FixedRpmSpot(follower.pose(), botProperties), "launch");
        } else if (!IsMarker(step)) {
            UseLaunchSpot(bot, FixedRpmSpot(step.endPose(), botProperties), "drive");
        }
        if (step == LAUNCH) {
            // Nothing new to follow, so the follower keeps holding the robot where it is.
            // Blink the light yellow. The gates open once the launchers are at speed.
            bot.ShowLaunching(true);
        } else if (step == LAUNCH_NECTAR || step == LAUNCH_UNTIL_EMPTY) {
            // Like LAUNCH: hold still, blink yellow. The gates open once the wheel is ready.
            bot.ShowLaunching(true);
        } else if (step == LAUNCH_WHEN_TAG_SEEN) {
            // Hold still, like LAUNCH, but blink orange until the camera sees a tag.
            bot.ShowWaitingForTag(true);
        } else if (step == FLOWER) {
            // Work the flower from here. NextFlowerAction turns the intake on for the back-up
            // and the arm swinging out.
            mFlowerStart = follower.pose();
            mFlowerFrom = mFlowerStart;
            mFlowerActions = FlowerActions(mFlowerStart, botProperties, mArmOut);
            mFlowerIndex = -1;
            mFlowerStartBalls = bot.BallsSeen();
            mFlowerRetried = false;
            NextFlowerAction(bot, follower);
        } else if (step == FLOWER_OUT || step == FLOWER_IN) {
            // Swing the arm and carry on: the servo moves while the robot drives.
            mArmOut = step == FLOWER_OUT;
            bot.SetFlowerExtractor(mArmOut);
        } else if (step == INTAKE_ON) {
            // Roller and transfer on. The follower keeps holding the robot where it is.
            mIntakeRunning = true;
            mRollerOn = true;
            bot.RunIntake(true);
            bot.SetIntakeRoller(true);
        } else if (step == INTAKE_OFF) {
            // Back to what the auto does between steps: the transfer with autoRunScoring,
            // the roller with autoIntakeRoller (on: INTAKE_OFF leaves it running).
            mIntakeRunning = botProperties.autoRunScoring;
            mRollerOn = botProperties.autoIntakeRoller;
            bot.RunIntake(mIntakeRunning);
            bot.SetIntakeRoller(mRollerOn);
        } else if (step == DEAD_HEADING) {
            // Nectar from here on: no pollen offset for the rest of the auto.
            mPollenAimOn = false;
        } else if (step == CHECK_TIPPED || step == FLOWER_DWELL || IsDwell(step) || step == LOG_RPM || step == WAIT_UNTIL_SECONDS_LEFT
                || IsTipLookStep(step)
                || IsBranchMarker(step)) {
            // Nothing new to follow: the follower keeps holding the robot where it is.
            // CHECK_TIPPED looks at the hive in the loop.
        } else {
            follower.follow(step);
        }
    }

    /**
     * Where each FLOWER move ends, worked out from where the robot is and the way it faces:
     * first the back-up, then each stroke forward and back. Every pose keeps the heading.
     *
     * <pre>
     *     facing 0 at (0, 0), back 6, strokes of 8, 2 passes (today's 1 pass stops after the third):
     *     (-6, 0)  (2, 0)  (-6, 0)  (2, 0)  (-6, 0)
     * </pre>
     */
    static List<Pose> FlowerMoves(Pose spot, BotProperties p) {
        double heading = spot.heading();
        // One inch "forward" on the field, for a robot facing this heading.
        double forwardX = Math.cos(heading);
        double forwardY = Math.sin(heading);
        List<Pose> moves = new ArrayList<>();
        double alongIn = -p.autoFlowerBackIn;
        moves.add(new Pose(spot.x() + forwardX * alongIn, spot.y() + forwardY * alongIn, heading));
        for (int pass = 0; pass < p.autoFlowerPasses; pass++) {
            alongIn = alongIn + p.autoFlowerStrokeIn;
            moves.add(new Pose(spot.x() + forwardX * alongIn, spot.y() + forwardY * alongIn, heading));
            alongIn = alongIn - p.autoFlowerStrokeIn;
            moves.add(new Pose(spot.x() + forwardX * alongIn, spot.y() + forwardY * alongIn, heading));
        }
        return moves;
    }

    /**
     * The FLOWER step in order, from the recorded spot:
     *
     * <pre>
     *     move: back up                 autoFlowerBackIn (7)       intake ON from here...
     *     hold: settle                  autoFlowerSettleSeconds (0.3)
     *     arm out                       autoExtractorSeconds (0.5)  ...to here
     *     move: stroke forward          autoFlowerStrokeIn (9)
     *     hold: at the flower           autoFlowerDwellSeconds (1)
     *     move: stroke back             autoFlowerStrokeIn (9)
     *     ... again, if autoFlowerPasses (1) is more than 1 ...
     *     arm in                        autoExtractorSeconds (0.5)
     * </pre>
     */
    static List<FlowerAction> FlowerActions(Pose spot, BotProperties p) {
        return FlowerActions(spot, p, false);
    }

    /**
     * The same, with {@code armAlreadyOut} true when a FLOWER_OUT swung the arm earlier: the
     * "arm out" action then takes no time, so the robot goes straight into the first stroke.
     */
    static List<FlowerAction> FlowerActions(Pose spot, BotProperties p, boolean armAlreadyOut) {
        List<Pose> moves = FlowerMoves(spot, p);
        List<FlowerAction> actions = new ArrayList<>();
        Pose backedUp = moves.get(0);
        actions.add(new FlowerAction(FlowerAction.MOVE, backedUp, 0, "back up"));
        actions.add(new FlowerAction(FlowerAction.HOLD, backedUp, p.autoFlowerSettleSeconds, "settle"));
        if (armAlreadyOut) {
            actions.add(new FlowerAction(FlowerAction.ARM_OUT, backedUp, 0, "arm already out"));
        } else {
            actions.add(new FlowerAction(FlowerAction.ARM_OUT, backedUp, p.autoExtractorSeconds, "arm out"));
        }
        // moves 1, 3, 5... are forward strokes; 2, 4, 6... are back strokes.
        for (int i = 1; i < moves.size(); i++) {
            Pose to = moves.get(i);
            boolean forward = i % 2 == 1;
            if (forward) {
                actions.add(new FlowerAction(FlowerAction.MOVE, to, 0, "stroke forward"));
                if (p.autoFlowerDwellSeconds > 0) {
                    actions.add(new FlowerAction(FlowerAction.HOLD, to, p.autoFlowerDwellSeconds, "at the flower"));
                }
            } else {
                actions.add(new FlowerAction(FlowerAction.MOVE, to, 0, "stroke back"));
            }
        }
        Pose last = moves.get(moves.size() - 1);
        actions.add(new FlowerAction(FlowerAction.ARM_IN, last, p.autoExtractorSeconds, "arm in"));
        return actions;
    }

    /**
     * Is the intake on for this FLOWER action? On from the first back-up until the arm has
     * finished swinging out: the actions up to and including "arm out". After that it goes
     * back to what the auto does between steps.
     */
    static boolean FlowerIntakeOn(List<FlowerAction> actions, int index) {
        for (int i = 0; i < actions.size(); i++) {
            if (actions.get(i).kind == FlowerAction.ARM_OUT) {
                return index <= i;
            }
        }
        return true;
    }

    /**
     * Should a FLOWER step try once more? Yes when retries are on, it hasn't retried yet,
     * there are ball switches to tell, and no ball has been added since it began.
     */
    static boolean FlowerNeedsRetry(boolean retried, boolean sensorsFound, int startBalls,
                                    int ballsNow, BotProperties p) {
        return p.autoFlowerRetry && !retried && sensorsFound && ballsNow <= startBalls;
    }

    /** Start the next FLOWER action. */
    private void NextFlowerAction(Bot bot, Follower follower) {
        mFlowerIndex = mFlowerIndex + 1;
        mFlowerTimer.reset();
        if (mFlowerIndex >= mFlowerActions.size()) {
            return;
        }
        if (FlowerIntakeOn(mFlowerActions, mFlowerIndex)) {
            bot.RunIntake(true);
            bot.SetIntakeRoller(true);
        } else {
            // The arm is out: the intake goes back to what the auto does between steps.
            bot.RunIntake(mIntakeRunning);
            bot.SetIntakeRoller(mRollerOn);
        }
        FlowerAction action = mFlowerActions.get(mFlowerIndex);
        if (action.kind == FlowerAction.MOVE) {
            // From where the last action meant the robot to be, not where it happens to be.
            Pose from = mFlowerFrom;
            if (mFlowerIndex > 0) {
                from = mFlowerActions.get(mFlowerIndex - 1).spot;
            }
            if (Math.hypot(action.spot.x() - from.x(), action.spot.y() - from.y()) < 0.01) {
                // A zero-inch move (a setting of 0): Pedro won't build it, so skip it.
                NextFlowerAction(bot, follower);
                return;
            }
            Path path = line(from, action.spot).constant(mFlowerStart.heading());
            mFlowerGiveUpSeconds = GiveUpSeconds(path, botProperties, mTopSpeed);
            follower.follow(path);
            return;
        }
        // HOLD and the arm: hold the PLANNED spot, not wherever the robot was when the last
        // move ended: it may still be braking short of it.
        follower.hold(action.spot);
        if (action.kind == FlowerAction.ARM_OUT) {
            bot.SetFlowerExtractor(true, mFlowerRetried ? botProperties.autoFlowerRetryArmLessDeg : 0);
            mArmOut = true;
        } else if (action.kind == FlowerAction.ARM_IN) {
            bot.SetFlowerExtractor(false);
            mArmOut = false;
        }
    }

    /** One loop of the FLOWER step. @return true once the arm is back in. */
    private boolean FlowerStep(Bot bot, Follower follower) {
        if (mFlowerIndex >= mFlowerActions.size()) {
            return true;
        }
        FlowerAction action = mFlowerActions.get(mFlowerIndex);
        boolean actionDone;
        if (action.kind == FlowerAction.MOVE) {
            boolean tookTooLong = mFlowerTimer.seconds() >= mFlowerGiveUpSeconds;
            if (follower.following() && tookTooLong) {
                // Stuck on the flower: stop pushing and carry on.
                follower.hold(follower.pose());
            }
            actionDone = !follower.following();
        } else {
            actionDone = mFlowerTimer.seconds() >= action.seconds;
        }
        if (actionDone) {
            NextFlowerAction(bot, follower);
        }
        if (mFlowerIndex >= mFlowerActions.size()
                && FlowerNeedsRetry(mFlowerRetried, bot.BallSensorsFound(), mFlowerStartBalls,
                        bot.BallsSeen(), botProperties)) {
            // Nothing picked up: once more, autoFlowerRetryBackIn further back, the arm a
            // little less far out. The first move is that short back-up.
            mFlowerRetried = true;
            Pose last = mFlowerActions.get(mFlowerActions.size() - 1).spot;
            double heading = mFlowerStart.heading();
            double back = botProperties.autoFlowerRetryBackIn;
            mFlowerStart = new Pose(mFlowerStart.x() - Math.cos(heading) * back,
                    mFlowerStart.y() - Math.sin(heading) * back, heading);
            mFlowerFrom = last;
            mFlowerActions = FlowerActions(mFlowerStart, botProperties, false);
            mFlowerIndex = -1;
            NextFlowerAction(bot, follower);
            return false;
        }
        if (mFlowerIndex >= mFlowerActions.size()) {
            // Done. The intake goes back to what it did before the flower: the start
            // settings, or the last INTAKE_ON / INTAKE_OFF.
            bot.RunIntake(mIntakeRunning);
            bot.SetIntakeRoller(mRollerOn);
            return true;
        }
        return false;
    }
}

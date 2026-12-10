package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.bot.BotProperties;
import org.firstinspires.ftc.teamcode.types.TelemetryGroup;
import org.firstinspires.ftc.teamcode.objects.Debouncer;
import org.firstinspires.ftc.teamcode.objects.HydraOpMode;
import org.firstinspires.ftc.teamcode.objects.RpmTable;
import org.firstinspires.ftc.teamcode.objects.SpeedSettle;
import org.firstinspires.ftc.teamcode.objects.Subsystem;

/**
 * The two launcher wheels, pollen and nectar, each held at its own target speed.
 *
 * <p>The launchers spin from START to the end: HyDrive and the autos call
 * {@code Bot.SpinLaunchers(true)} the moment START is pressed, so the first shot is ready,
 * and there is no button to turn them off (coach, 2026-11-02 and 2026-11-03). A launcher
 * stopped for spinning the wrong way (docs/decisions/0029) therefore stays stopped until
 * the OpMode is restarted.
 *
 * <p>Controls (operator, gamepad 2):
 * <ul>
 *   <li><b>D-pad up / down</b>: pollen launcher {@code launcherRpmStep} (25) RPM faster /
 *       slower. With range tuning on (below) this trims the pollen curve instead, by the same 25.
 *   <li><b>D-pad right / left</b>: the same for nectar: with range tuning on it trims the
 *       nectar curve ({@code nectarRangeTrimRpm}), off it sets the nectar speed itself.
 *   <li>Steady range (docs/decisions/0048) is a dashboard setting only: cross runs the
 *       intake now.
 *   <li><b>Circle / B</b>: always-track range on / off (docs/decisions/0049): the speed
 *       follows the distance whenever a tipped-up tag of ours is seen, not only while aiming.
 * </ul>
 *
 * <p><b>Steady range</b> ({@code steadyRange}, off unless switched on): the distance is the
 * average of our hive's tags in view, not just the biggest one ({@code steadyRangeAverage}),
 * and the speed only moves to the next 2-inch step once the distance is
 * {@code launchBandHoldIn} past that step's edge, so a reading that wobbles on an edge does
 * not flip the speed every loop.
 *
 * <p><b>Speed from distance</b> (docs/decisions/0038): in TeleOp, while the operator holds an
 * aim bumper or a launch trigger ({@link LaunchChoice}) and the camera sees our hive, each
 * launcher's target follows its own four measured shots joined by straight lines, in 2-inch
 * steps. Pollen: 2635 at 110 in, 2706 at 120, 2858 at 130, 2990 from 140 in, plus
 * {@code launcherRangeTrimRpm}. Nectar: 2810, 2881, 3033, 3165, plus
 * {@code nectarRangeTrimRpm} (docs/decisions/0057). The wheels are then already at the right
 * speed when a trigger is pulled. With no tag in view the targets stay where they were.
 * {@code launcherRangeTuning = false} turns this off for both.
 *
 * <p>The targets ARE {@code pollenLauncherRpm} and {@code nectarLauncherRpm} in
 * BotProperties. The D-pad and the distance table change them there, so the dashboard shows
 * the change, and a change on the dashboard reaches the wheel. Every 50 ms each
 * {@link LauncherWheel} measures its speed and picks a new power. See docs/decisions/0009
 * and 0023.
 *
 * <p><b>Settle before launch</b> (docs/decisions/0056): on the launch command,
 * {@link #BeginSettle} LOCKS the pollen target (the distance stops moving it) and waits for
 * the wheel to stay within {@code launchSettleBandRpm} of it for
 * {@code launchSettleHoldSeconds}, or at most {@code launchSettleTimeoutSeconds}. The gates
 * (TeleOp) or the auto ask {@link #SettleDone} before they open.
 *
 * <p>Nectar settles the same way in TeleOp ({@link #BeginNectarSettle}, teleopNectarSettles):
 * the one transfer presses a ball against the closed nectar gate, so it would go the moment
 * the gate opens.
 *
 * <p>The balls are let go by {@link LaunchGates}, on the operator's launch triggers.
 */
public class Launcher implements Subsystem {
    private final HydraOpMode mOp;
    private final BotProperties mProperties;
    private final Gamepad mGamepad;
    /** The camera, for the speed-from-distance table. null when there is none. */
    private final Vision mVision;
    /** The launch gates, for launchLocksRpm. null until the Bot hands them over, or none. */
    private LaunchGates mLaunchGates = null;
    private final LauncherWheel mPollen;
    private final LauncherWheel mNectar;
    private final Debouncer mPollenFasterButton;
    private final Debouncer mPollenSlowerButton;
    private final Debouncer mNectarFasterButton;
    private final Debouncer mNectarSlowerButton;
    private final Debouncer mAlwaysTrackButton;
    private final ElapsedTime mTimeSinceUpdate;

    private boolean mSpinning = false;
    // TeleOp only: the camera sets the speed only while the operator holds aim or launch
    // (coach, 2026-11-03). An auto never calls HandleUserInput, so it keeps following.
    private boolean mFromGamepad = false;
    private boolean mOperatorAiming = false;
    /** A fixed speed for this launch spot (an auto's LaunchSpots), RPM. NaN = the camera sets it. */
    private double mFixedPollenRpm = Double.NaN;
    private double mFixedNectarRpm = Double.NaN;
    /** false: the camera's distance is worked out and kept, but never sets the speed. */
    private boolean mCameraSetsSpeed = true;
    /** What the camera's distance last asked for, fixed speed or not, RPM. NaN = not yet. */
    private double mCameraPollenRpm = Double.NaN;
    private double mCameraNectarRpm = Double.NaN;
    /** What the distance table last said, for the Driver Station. */
    private String mRangeStatus = "no tag seen yet";
    /** Steady range: the step start, in inches, the speed is held on. NaN = none yet. */
    private double mHeldStepIn = Double.NaN;
    /** The pollen curve, one RPM per step, looked up each loop instead of worked out. */
    private final RpmTable mRpmTable = new RpmTable();
    /** The nectar curve, the same way (docs/decisions/0057). */
    private final RpmTable mNectarRpmTable = new RpmTable();
    /** Settle before launch: the pollen wheel on its locked target (0056). */
    private final SpeedSettle mSettle = new SpeedSettle();
    /** The same for the nectar wheel, TeleOp only: its ball waits at the gate (2026-11-25). */
    private final SpeedSettle mNectarSettle = new SpeedSettle();
    /** The clock the settle is timed with. */
    private final ElapsedTime mSettleClock = new ElapsedTime();

    /**
     * @param vision the camera, so the pollen launcher's speed can follow the distance to the
     *               tag. null for a robot with no camera: the table is then never used.
     */
    public Launcher(HydraOpMode op, BotProperties properties, Gamepad gamepad, Vision vision) {
        mOp = op;
        mProperties = properties;
        mGamepad = gamepad;
        mVision = vision;

        // FORWARD, unless BotProperties says a motor is reversed.
        mPollen = new LauncherWheel("Pollen launcher", op, properties, properties.cfgLaunchPollen,
                LauncherWheel.Direction(properties.pollenLauncherReversed));
        mNectar = new LauncherWheel("Nectar launcher", op, properties, properties.cfgLaunchNectar,
                LauncherWheel.Direction(properties.nectarLauncherReversed));

        mPollenFasterButton = new Debouncer(properties.debounce);
        mPollenSlowerButton = new Debouncer(properties.debounce);
        mNectarFasterButton = new Debouncer(properties.debounce);
        mNectarSlowerButton = new Debouncer(properties.debounce);
        mAlwaysTrackButton = new Debouncer(properties.debounce);
        mTimeSinceUpdate = new ElapsedTime();
    }

    /**
     * The launch gates, so the speed can hold still while they are open (launchLocksRpm,
     * docs/decisions/0050). The Bot calls this once, after building them.
     */
    public void SetLaunchGates(LaunchGates gates) {
        mLaunchGates = gates;
    }

    @Override
    public boolean Init() {
        ShowStatus();
        return true;
    }

    @Override
    public void HandleUserInput() {
        mFromGamepad = true;
        // Either launcher's aim bumper or launch trigger: the pollen speed tracks the distance.
        mOperatorAiming = LaunchChoice.Aiming(mGamepad, mProperties) != LaunchChoice.NONE
                || LaunchChoice.Launching(mGamepad, mProperties) != LaunchChoice.NONE;
        // Each press counts once, however long it is held. With range tuning on, up / down
        // nudge the whole distance table; the table then sets the target. Off, they set the
        // target itself.
        if (Pressed(mPollenFasterButton, mGamepad.dpad_up)) {
            if (mProperties.launcherRangeTuning) {
                mProperties.launcherRangeTrimRpm = mProperties.launcherRangeTrimRpm + mProperties.launcherRpmStep;
            } else {
                ChangePollenRpm(mProperties.launcherRpmStep);
            }
        }
        if (Pressed(mPollenSlowerButton, mGamepad.dpad_down)) {
            if (mProperties.launcherRangeTuning) {
                mProperties.launcherRangeTrimRpm = mProperties.launcherRangeTrimRpm - mProperties.launcherRpmStep;
            } else {
                ChangePollenRpm(-mProperties.launcherRpmStep);
            }
        }
        // Right / left: the same for nectar, with its own trim.
        if (Pressed(mNectarFasterButton, mGamepad.dpad_right)) {
            if (mProperties.launcherRangeTuning) {
                mProperties.nectarRangeTrimRpm = mProperties.nectarRangeTrimRpm + mProperties.launcherRpmStep;
            } else {
                ChangeNectarRpm(mProperties.launcherRpmStep);
            }
        }
        if (Pressed(mNectarSlowerButton, mGamepad.dpad_left)) {
            if (mProperties.launcherRangeTuning) {
                mProperties.nectarRangeTrimRpm = mProperties.nectarRangeTrimRpm - mProperties.launcherRpmStep;
            } else {
                ChangeNectarRpm(-mProperties.launcherRpmStep);
            }
        }
        // Circle: always-track range on / off. Rumble 1 on, 2 off.
        if (Pressed(mAlwaysTrackButton, mGamepad.circle)) {
            mProperties.rangeAlwaysTracks = !mProperties.rangeAlwaysTracks;
            if (mProperties.rangeAlwaysTracks) {
                mGamepad.rumbleBlips(1);
            } else {
                mGamepad.rumbleBlips(2);
            }
        }
    }

    /** true once per press: the button was held long enough, and this press is now used up. */
    private static boolean Pressed(Debouncer button, boolean down) {
        button.In(down);
        if (button.Out()) {
            button.Used();
            return true;
        }
        return false;
    }

    @Override
    public void Process() {
        FollowDistance();
        // Update every 50 ms, like Decode. Measuring more often than that gives noisy speeds.
        double secondsPassed = mTimeSinceUpdate.seconds();
        if (secondsPassed * 1000 >= mProperties.launcherUpdateMs) {
            mTimeSinceUpdate.reset();
            Update(secondsPassed);
        }
        if (mSettle.IsActive() && !mSettle.IsDone()) {
            mSettle.Update(mSettleClock.seconds(), mPollen.GetMeasuredRpm(), mProperties.pollenLauncherRpm,
                    mProperties.launchSettleBandRpm, mProperties.launchSettleHoldSeconds,
                    mProperties.launchSettleTimeoutSeconds);
        }
        if (mNectarSettle.IsActive() && !mNectarSettle.IsDone()) {
            mNectarSettle.Update(mSettleClock.seconds(), mNectar.GetMeasuredRpm(), mProperties.nectarLauncherRpm,
                    mProperties.launchSettleBandRpm, mProperties.launchSettleHoldSeconds,
                    mProperties.launchSettleTimeoutSeconds);
        }
        if (mOp.Shows(TelemetryGroup.LAUNCHER)) {
            ShowStatus();
        } else if (mProperties.launcherOnlyTelemetry && mProperties.TelemetryOn(TelemetryGroup.LAUNCHER)) {
            // Everything else is hushed; the launchers keep their numbers, for tuning.
            ShowStats();
        }
    }

    /**
     * Both launchers' targets from the distance to the tag, while a tag of ours is in view,
     * each from its own curve. With no tag the targets stay where they were, so a shot can
     * still be taken.
     */
    private void FollowDistance() {
        if (!mProperties.launcherRangeTuning) {
            mRangeStatus = "OFF (launcherRangeTuning): D-pad sets the speed";
            return;
        }
        // A launcher can be LOCKED: its target holds still while the rest keep following.
        // Pollen locks for a settle (0056) and while its gate is open (0050). Nectar locks
        // while its gate is open.
        boolean pollenSettling = mSettle.IsActive();
        boolean pollenLocked = pollenSettling
                || (mProperties.launchLocksRpm && mLaunchGates != null && mLaunchGates.IsPollenOpen());
        boolean nectarSettling = mNectarSettle.IsActive();
        boolean nectarLocked = nectarSettling
                || (mProperties.launchLocksRpm && mLaunchGates != null && mLaunchGates.IsNectarOpen());
        if (pollenLocked && nectarLocked) {
            mRangeStatus = String.format(Locale.US, "LOCKED for the launch, holding %.0f / %.0f",
                    mProperties.pollenLauncherRpm, mProperties.nectarLauncherRpm);
            return;
        }
        if (mFromGamepad && !mOperatorAiming) {
            // TeleOp, no aim button down: the speed holds, unless always-track is on and a
            // tag of ours is seen, tipped up (docs/decisions/0049).
            String why = AlwaysTrackBlocked();
            if (why != null) {
                mRangeStatus = String.format(Locale.US, "not tracking (%s), holding %.0f / %.0f",
                        why, mProperties.pollenLauncherRpm, mProperties.nectarLauncherRpm);
                return;
            }
        }
        if (mVision == null || !mVision.SeesTag()) {
            // The held step is forgotten: the next tag starts on its own step.
            mHeldStepIn = Double.NaN;
            mRangeStatus = String.format(Locale.US, "no tag in view, holding %.0f / %.0f",
                    mProperties.pollenLauncherRpm, mProperties.nectarLauncherRpm);
            return;
        }
        boolean steady = mProperties.steadyRange;
        double rangeIn = mVision.GetRange();
        if (steady && mProperties.steadyRangeAverage) {
            rangeIn = mVision.GetGroupRange();
        }
        if (rangeIn <= 0) {
            // The camera sees the tag but could not work out how far it is.
            mRangeStatus = String.format(Locale.US, "tag seen, no distance, holding %.0f / %.0f",
                    mProperties.pollenLauncherRpm, mProperties.nectarLauncherRpm);
            return;
        }
        // Which step of the curves the distance falls on. Both launchers use the same step.
        double stepIn;
        String mode;
        if (steady && mProperties.launchBandHoldIn > 0) {
            mHeldStepIn = StepFor(rangeIn, mHeldStepIn, mProperties);
            stepIn = mHeldStepIn;
            mode = String.format(Locale.US, "STEADY (%d tags, step %.0f in) ", mVision.CountTags(), mHeldStepIn);
        } else {
            mHeldStepIn = Double.NaN;
            stepIn = StepStart(rangeIn, mProperties);
            if (steady) {
                mode = String.format(Locale.US, "STEADY (%d tags) ", mVision.CountTags());
            } else {
                mode = "raw ";
            }
        }
        if (mFromGamepad && !mOperatorAiming) {
            // Following with no aim button down: always-track did it.
            mode = "ALWAYS " + mode;
        }
        mRpmTable.UpdateFrom(mProperties);
        mNectarRpmTable.UpdateNectarFrom(mProperties);
        double pollenTableRpm = mRpmTable.Rpm(stepIn);
        double nectarTableRpm = mNectarRpmTable.Rpm(stepIn);
        mCameraPollenRpm = KeepInRange(pollenTableRpm + mProperties.launcherRangeTrimRpm);
        mCameraNectarRpm = KeepInRange(nectarTableRpm + mProperties.nectarRangeTrimRpm);
        String pollenPart;
        if (pollenLocked) {
            String why = pollenSettling ? "LOCKED to settle" : "LOCKED for the launch";
            pollenPart = String.format(Locale.US, "pollen %s, holding %.0f", why, mProperties.pollenLauncherRpm);
        } else if (!Double.isNaN(mFixedPollenRpm)) {
            mProperties.pollenLauncherRpm = mFixedPollenRpm;
            pollenPart = String.format(Locale.US, "pollen FIXED %.0f (camera %.0f)", mFixedPollenRpm, mCameraPollenRpm);
        } else if (!mCameraSetsSpeed) {
            pollenPart = String.format(Locale.US, "pollen camera off, holding %.0f (camera %.0f)",
                    mProperties.pollenLauncherRpm, mCameraPollenRpm);
        } else {
            mProperties.pollenLauncherRpm = KeepInRange(pollenTableRpm + mProperties.launcherRangeTrimRpm);
            pollenPart = String.format(Locale.US, "pollen %.0f trim %+.0f = %.0f",
                    pollenTableRpm, mProperties.launcherRangeTrimRpm, mProperties.pollenLauncherRpm);
        }
        String nectarPart;
        if (nectarLocked) {
            String why = nectarSettling ? "LOCKED to settle" : "LOCKED for the launch";
            nectarPart = String.format(Locale.US, "nectar %s, holding %.0f", why, mProperties.nectarLauncherRpm);
        } else if (!Double.isNaN(mFixedNectarRpm)) {
            mProperties.nectarLauncherRpm = mFixedNectarRpm;
            nectarPart = String.format(Locale.US, "nectar FIXED %.0f (camera %.0f)", mFixedNectarRpm, mCameraNectarRpm);
        } else if (!mCameraSetsSpeed) {
            nectarPart = String.format(Locale.US, "nectar camera off, holding %.0f (camera %.0f)",
                    mProperties.nectarLauncherRpm, mCameraNectarRpm);
        } else {
            mProperties.nectarLauncherRpm = KeepInRange(nectarTableRpm + mProperties.nectarRangeTrimRpm);
            nectarPart = String.format(Locale.US, "nectar %.0f trim %+.0f = %.0f",
                    nectarTableRpm, mProperties.nectarRangeTrimRpm, mProperties.nectarLauncherRpm);
        }
        mRangeStatus = String.format(Locale.US, "%s%.0f in -> %s; %s", mode, rangeIn, pollenPart, nectarPart);
    }

    /**
     * Why always-track may not follow the distance right now, or null when it may.
     * Only asked in TeleOp with no aim button down.
     */
    private String AlwaysTrackBlocked() {
        if (!mProperties.rangeAlwaysTracks) {
            return "hold aim or launch";
        }
        if (mVision == null || !mVision.SeesTag()) {
            return "always-track: no tag";
        }
        if (mProperties.rangeNeedsTipped && !Tipped(mVision.GetTagTiltDegrees(), mProperties)) {
            return String.format(Locale.US, "always-track: tag not tipped, tilt %.0f", mVision.GetTagTiltDegrees());
        }
        return null;
    }

    /**
     * true when a tag's tilt says the hive has tipped up: from tagTippedMinDeg to
     * tagTippedMaxDeg. An unknown tilt (NaN) is never tipped.
     */
    public static boolean Tipped(double tiltDeg, BotProperties p) {
        if (Double.isNaN(tiltDeg)) {
            return false;
        }
        return tiltDeg >= p.tagTippedMinDeg && tiltDeg <= p.tagTippedMaxDeg;
    }

    /**
     * Steady range: the step the speed sits on, in inches, with some give at the edges. The
     * step only changes once the distance is {@code launchBandHoldIn} past its edge.
     *
     * <pre>
     *     steps of 2 in, hold 1 in, held on the 120 step (120 to 122):
     *     119.2 -> stays 120    122.8 -> stays 120    118.9 -> 118    123.1 -> 122
     * </pre>
     *
     * @param heldStepIn the step held last loop, or NaN for none yet
     * @return the start of the step to use, in inches
     */
    static double StepFor(double rangeIn, double heldStepIn, BotProperties p) {
        double plainStep = StepStart(rangeIn, p);
        if (Double.isNaN(heldStepIn)) {
            return plainStep;
        }
        double lowEdge = heldStepIn - p.launchBandHoldIn;
        double highEdge = heldStepIn + p.launchBandIn + p.launchBandHoldIn;
        if (rangeIn >= lowEdge && rangeIn <= highEdge) {
            return heldStepIn;
        }
        return plainStep;
    }

    /**
     * Where the step a distance falls in starts, in inches. Nearer than nearIn is nearIn,
     * farther than farIn is farIn, so the ends never change step.
     */
    static double StepStart(double rangeIn, BotProperties p) {
        if (rangeIn <= p.launchNearIn) {
            return p.launchNearIn;
        }
        if (rangeIn >= p.launchFarIn) {
            return p.launchFarIn;
        }
        if (p.launchBandIn <= 0) {
            return rangeIn;
        }
        double steps = Math.floor((rangeIn - p.launchNearIn) / p.launchBandIn);
        return p.launchNearIn + steps * p.launchBandIn;
    }

    /**
     * The POLLEN RPM for a distance, from the four measured shots in BotProperties joined by
     * straight lines, in steps of launchBandIn inches. A worked example:
     *
     * <pre>
     *     step start = nearIn + whole steps past nearIn
     *     rpm = the line between the measured shots on either side of the step start
     *
     *     110 in 2635, 120 in 2706, 130 in 2858, 140 in 2990, steps of 2 in:
     *     110: 2635   112: 2649   120: 2706   125: 2767   130: 2858   139: 2964   140 and up: 2990
     * </pre>
     *
     * Nearer than nearIn: the near speed. Farther than farIn: the far speed.
     *
     * @return whole RPM
     */
    public static double RpmForRange(double rangeIn, BotProperties p) {
        return RpmForStep(StepStart(rangeIn, p), p);
    }

    /**
     * The RPM on the lines for a step that starts at stepStartIn inches, worked out. The
     * launcher itself looks it up in an {@link RpmTable}; this is for tests and tools.
     *
     * @return whole RPM
     */
    static double RpmForStep(double stepStartIn, BotProperties p) {
        return RpmTable.LineRpm(stepStartIn, RpmTable.PointsIn(p), RpmTable.PointsRpm(p));
    }

    /** The NECTAR RPM for a distance: the same rule, from the nectar curve (0057). */
    public static double NectarRpmForRange(double rangeIn, BotProperties p) {
        return RpmTable.LineRpm(StepStart(rangeIn, p), RpmTable.PointsIn(p), RpmTable.NectarPointsRpm(p));
    }

    /** Measure both speeds and set both powers. Process() calls this every 50 ms. */
    void Update(double secondsPassed) {
        mPollen.Update(mProperties.pollenLauncherRpm, secondsPassed);
        mNectar.Update(mProperties.nectarLauncherRpm, secondsPassed);
    }

    /**
     * true: both wheels spin at their targets. false: both off. HyDrive and the autos call
     * this with true at START. Nothing on a gamepad calls it with false.
     */
    public void SetSpinning(boolean spinning) {
        mSpinning = spinning;
        mPollen.SetOn(spinning);
        mNectar.SetOn(spinning);
    }

    public boolean IsSpinning() {
        return mSpinning;
    }

    /** Raise or lower the pollen target, staying between 0 and the maximum. */
    public void ChangePollenRpm(double change) {
        mProperties.pollenLauncherRpm = KeepInRange(mProperties.pollenLauncherRpm + change);
    }

    /** Raise or lower the nectar target, staying between 0 and the maximum. */
    public void ChangeNectarRpm(double change) {
        mProperties.nectarLauncherRpm = KeepInRange(mProperties.nectarLauncherRpm + change);
    }

    private double KeepInRange(double rpm) {
        return Math.max(0, Math.min(rpm, mProperties.launcherMaxRpm));
    }

    /**
     * Autos: hold these speeds instead of following the camera, until ClearFixedRpm. 0 (or
     * less) for a launcher leaves that one on the camera. A launch already locked keeps its
     * speed until the gates close.
     */
    public void SetFixedRpm(double pollenRpm, double nectarRpm) {
        mFixedPollenRpm = pollenRpm > 0 ? KeepInRange(pollenRpm) : Double.NaN;
        mFixedNectarRpm = nectarRpm > 0 ? KeepInRange(nectarRpm) : Double.NaN;
        if (!Double.isNaN(mFixedPollenRpm) && !mSettle.IsActive()) {
            mProperties.pollenLauncherRpm = mFixedPollenRpm;
        }
        if (!Double.isNaN(mFixedNectarRpm) && !mNectarSettle.IsActive()) {
            mProperties.nectarLauncherRpm = mFixedNectarRpm;
        }
    }

    /** false: the camera's distance never sets the speed (autos with autoCameraRpm off). */
    public void SetCameraSetsSpeed(boolean cameraSetsSpeed) {
        mCameraSetsSpeed = cameraSetsSpeed;
    }

    /** Back to the camera for both launchers. */
    public void ClearFixedRpm() {
        mFixedPollenRpm = Double.NaN;
        mFixedNectarRpm = Double.NaN;
    }

    /** What the camera's distance last asked for, even while a fixed speed holds. NaN = not yet. */
    public double GetCameraPollenRpm() {
        return mCameraPollenRpm;
    }

    public double GetCameraNectarRpm() {
        return mCameraNectarRpm;
    }

    public double GetPollenTargetRpm() {
        return mProperties.pollenLauncherRpm;
    }

    public double GetNectarTargetRpm() {
        return mProperties.nectarLauncherRpm;
    }

    /** true when the pollen wheel spins at least this fast, or is not in the configuration. */
    public boolean PollenAtLeast(double rpm) {
        if (!mPollen.IsPresent()) {
            return true;
        }
        return mPollen.GetMeasuredRpm() >= rpm;
    }

    /** true when the nectar wheel spins at least this fast, or is not in the configuration. */
    public boolean NectarAtLeast(double rpm) {
        if (!mNectar.IsPresent()) {
            return true;
        }
        return mNectar.GetMeasuredRpm() >= rpm;
    }

    public double GetPollenMeasuredRpm() {
        return mPollen.GetMeasuredRpm();
    }

    /**
     * The launch command: lock the pollen target where it is now and start waiting for the
     * wheel to settle on it. A robot with no pollen wheel counts as settled at once.
     */
    public void BeginSettle() {
        if (!mPollen.IsPresent()) {
            mSettle.Finish();
            return;
        }
        mSettle.Start(mSettleClock.seconds());
    }

    /**
     * The same launch command for the nectar wheel: lock its target and wait for it to settle.
     * A robot with no nectar wheel counts as settled at once.
     */
    public void BeginNectarSettle() {
        if (!mNectar.IsPresent()) {
            mNectarSettle.Finish();
            return;
        }
        mNectarSettle.Start(mSettleClock.seconds());
    }

    /** Stop waiting on the nectar wheel and unlock its target. */
    public void CancelNectarSettle() {
        mNectarSettle.Cancel();
    }

    /** true from BeginNectarSettle() until CancelNectarSettle(): the nectar target is locked. */
    public boolean IsNectarSettling() {
        return mNectarSettle.IsActive();
    }

    /** true once the nectar wheel has settled, or the wait timed out. */
    public boolean NectarSettleDone() {
        return mNectarSettle.IsDone();
    }

    /** One line for the Driver Station: the nectar wheel settling, settled, or timed out. */
    public String NectarSettleStatus() {
        return mNectarSettle.Status();
    }

    /** Stop waiting and unlock the target: the distance may move it again. */
    public void CancelSettle() {
        mSettle.Cancel();
    }

    /** true from BeginSettle() until CancelSettle(): the target is locked. */
    public boolean IsSettling() {
        return mSettle.IsActive();
    }

    /** true once the wheel has settled, or the wait timed out. */
    public boolean SettleDone() {
        return mSettle.IsDone();
    }

    /** One line for the Driver Station: settling, settled, or timed out. */
    public String SettleStatus() {
        return mSettle.Status();
    }

    public double GetNectarMeasuredRpm() {
        return mNectar.GetMeasuredRpm();
    }

    /**
     * true when every wheel on the robot is spinning within launcherAtSpeedRpm of its target.
     * A wheel missing from the robot configuration does not count, so it can't hold up a launch.
     * With neither wheel there, false.
     */
    public boolean AtSpeed() {
        if (!mPollen.IsPresent() && !mNectar.IsPresent()) {
            return false;
        }
        boolean pollenReady = !mPollen.IsPresent() || mPollen.AtSpeed();
        boolean nectarReady = !mNectar.IsPresent() || mNectar.AtSpeed();
        return pollenReady && nectarReady;
    }

    private void ShowStatus() {
        mOp.mTelemetry.addLine("Launchers (gamepad 2): always on from START. D-pad up/down pollen, right/left nectar");
        ShowStats();
    }

    /** The numbers only: speed from distance, and each wheel's speeds and power. */
    private void ShowStats() {
        mOp.mTelemetry.addData("Launcher speed from distance", mRangeStatus);
        mOp.mTelemetry.addData("Launcher settle", mSettle.Status());
        mOp.mTelemetry.addData("Nectar settle", mNectarSettle.Status());
        mPollen.ShowStatus();
        mNectar.ShowStatus();
    }
}

package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.bot.BotProperties;
import org.firstinspires.ftc.teamcode.types.TelemetryGroup;
import org.firstinspires.ftc.teamcode.objects.HydraOpMode;
import org.firstinspires.ftc.teamcode.objects.Subsystem;

/**
 * The intake (picks balls up off the floor) and the transfer (carries them up to the
 * launchers). They run together.
 *
 * <p>Controls (operator, gamepad 2):
 * <ul>
 *   <li><b>Cross / A (hold)</b>: intake and transfer on while held. Let go: off. Not a
 *       toggle since 2026-11-21 (coach). (The bumpers and triggers aim and launch, see
 *       {@link LaunchChoice}.)
 *   <li><b>Square (hold)</b>: both run BACKWARD, slower than forward, to spit balls out
 *       one at a time when the robot has picked up too many. Let go and they go back to
 *       what they were doing.
 * </ul>
 *
 * <p><b>Launching</b> (the operator's launch triggers, {@link LaunchGates}): while the gates are
 * still swinging open, the transfer STOPS, even if it was running, so no ball is pushed
 * against a half-open gate (docs/decisions/0034). The intake, if it was running, drops to
 * its launch-feed speed the moment the trigger is pulled. Once the gates are fully open, the intake AND the transfer run forward even if they
 * were off, each at a share of its speed ({@code launchFeedIntakeScale} 80%,
 * {@code launchFeedTransferScale} 80%), so balls go into the launcher one at a time: the
 * transfer pushes the balls into the launchers, the intake pushes along any ball stuck
 * lower down. Launching wins over the bumper: the feed speed is
 * about the launcher, not the operator (docs/decisions/0037). Square still wins over both:
 * reverse is for jams.
 *
 * <p><b>Auto-reject</b> (docs/decisions/0040, needs {@code pollenAutoReject}): with
 * {@code rejectAtBallCount} (4) or more balls on the pollen and nectar switches together, the
 * robot is full: running the intake runs the intake roller BACKWARD, so no ball can come in,
 * and the transfer keeps pushing forward to hold the balls against the switches. It carries on
 * {@code rejectReverseHoldSeconds} after the count drops. With {@code rejectTransferBallCount}
 * (5) or more, the transfer also blips backward for {@code rejectFullTransferBlipSeconds},
 * once, so the extra ball can drop back. A launch ends both. A robot with no ball switches
 * watches the pollen switch instead: pollen detected for {@code pollenRejectAfterSeconds}
 * spits the ball out for {@code pollenRejectSeconds}, then the operator's intake and transfer
 * stop, and stay stopped until cross is let go. Launching and square are never interrupted.
 *
 * <p><b>Auto transfer pause</b> ({@code autoTransferPauses}, autos only): with more than
 * {@code autoTransferPauseAboveBalls} (3) balls on the switches, the transfer STOPS between
 * launches, so it is not packing the balls against the closed gates. A launch still feeds
 * as above, and the 5-ball backward blip still happens. See {@link #TransferPauses}.
 *
 * <p>Each roller has its own speed in BotProperties: {@code intakeRpm}, {@code transferRpm},
 * and the backward ones {@code intakeReverseRpm}, {@code transferReverseRpm}. They are read
 * every loop, so a change on the dashboard counts right away. See docs/decisions/0023.
 */
public class Intake implements Subsystem {
    private final HydraOpMode mOp;
    private final BotProperties mProperties;
    private final Gamepad mGamepad;
    private final Roller mIntake;
    private final Roller mTransfer;
    /** null when the launch gates are switched off in this OpMode. */
    private final LaunchGates mLaunchGates;

    private boolean mOn = false;
    /** Tool: Pose Recorder's blip, this loop only. 0 = none. */
    private double mBlipRpm = 0;
    private boolean mReverseHeld = false;
    /** The intake button (cross), held right now. */
    private boolean mOnOffHeld = false;

    /** null when there is no pollen sensor: then nothing is ever rejected. */
    private final PollenSensor mPollenSensor;
    /** null when there are no ball switches: the pollen switch decides instead. */
    private final BallSensors mBallSensors;
    /** true while too many balls have been seen, without a break, during intaking. */
    private boolean mPollenSeen = false;
    private final ElapsedTime mPollenSince = new ElapsedTime();
    /** true while the intake is spitting an extra ball out. */
    private boolean mRejecting = false;
    private final ElapsedTime mRejectTimer = new ElapsedTime();
    /** Has a full reject run since the last launch, for the intake roller and for the transfer. */
    private boolean mIntakeBackedOut = false;
    /** How long since each one was last too full: it keeps reversing a while after. */
    private final ElapsedTime mIntakeBackTimer = new ElapsedTime();
    /** true once this over-full has had its short transfer blip, so it only gets one. */
    private boolean mFullBlipDone = false;
    private final ElapsedTime mFullBlipTimer = new ElapsedTime();
    /** How long since the switches last showed rejectTransferBallCount (5) or more. */
    private final ElapsedTime mAtLimitTimer = new ElapsedTime();
    /** true after a reject, until the operator lets go of cross. */
    private boolean mBlocked = false;
    /**
     * false: the intake roller stays off and only the transfer runs, whatever else says.
     * TeleOp leaves it true. Autos turn it off between FLOWER steps (docs/decisions/0043).
     */
    private boolean mIntakeRollerOn = true;
    /** true in an auto: the transfer may pause while the robot is full. TeleOp leaves it false. */
    private boolean mAutoTransferPause = false;

    /** No pollen sensor: never rejects. Tests and robots without the switch use this. */
    public Intake(HydraOpMode op, BotProperties properties, Gamepad gamepad, LaunchGates launchGates) {
        this(op, properties, gamepad, launchGates, null);
    }

    /**
     * @param launchGates  the launch gates, so the transfer can feed the launchers while they
     *                     are open. null when there are none.
     * @param pollenSensor the pollen switch, to reject an extra ball. null when there is none.
     */
    public Intake(HydraOpMode op, BotProperties properties, Gamepad gamepad, LaunchGates launchGates,
                  PollenSensor pollenSensor) {
        this(op, properties, gamepad, launchGates, pollenSensor, null);
    }

    /**
     * @param ballSensors the pollen and nectar switches: too many balls on them together rejects
     *                    one. null (or none in the configuration) falls back to the pollen switch.
     */
    public Intake(HydraOpMode op, BotProperties properties, Gamepad gamepad, LaunchGates launchGates,
                  PollenSensor pollenSensor, BallSensors ballSensors) {
        mOp = op;
        mPollenSensor = pollenSensor;
        mBallSensors = ballSensors;
        mProperties = properties;
        mGamepad = gamepad;
        mLaunchGates = launchGates;
        mIntake = new Roller("Intake", op, properties, properties.cfgIntake, properties.intakeReversed);
        mTransfer = new Roller("Transfer", op, properties, properties.cfgTransfer, properties.transferReversed);
    }

    @Override
    public boolean Init() {
        ShowStatus();
        return true;
    }

    @Override
    public void HandleUserInput() {
        // On only while cross is held: no debounce, so it stops the moment it is let go.
        // After a reject, IsRunning() stays false until cross has been let go.
        mOnOffHeld = mGamepad.cross;
        mOn = mOnOffHeld;
        // Reverse only while held: no debounce, so it stops the moment it is let go.
        mReverseHeld = mGamepad.square;
    }

    /**
     * Tool: Pose Recorder: run the intake roller at this speed for this one loop, whatever
     * the buttons say, and the transfer not at all. Shows a recorded INTAKE step (0055).
     */
    public void BlipIntakeRpm(double rpm) {
        mBlipRpm = rpm;
    }

    @Override
    public void Process() {
        WatchForAnExtraBall();
        // Full (4): the intake roller backs out, and keeps on rejectReverseHoldSeconds after
        // the count drops. The transfer keeps pushing forward.
        boolean full = IsRunning() && FullLock();
        boolean overFull = full && mBallSensors.BallsSeen() >= mProperties.rejectTransferBallCount;
        if (full) {
            mIntakeBackedOut = true;
            mIntakeBackTimer.reset();
        }
        // Over full (5 or more): the transfer also blips backward, once, for
        // rejectFullTransferBlipSeconds. Ready again once the count has stayed under 5 for
        // rejectReverseHoldSeconds, or after a launch.
        boolean atLimit = UsesBallSwitches() && mBallSensors.BallsSeen() >= mProperties.rejectTransferBallCount;
        if (atLimit) {
            mAtLimitTimer.reset();
        } else if (mAtLimitTimer.seconds() >= mProperties.rejectReverseHoldSeconds) {
            mFullBlipDone = false;
        }
        if (overFull && !mFullBlipDone) {
            mFullBlipDone = true;
            mFullBlipTimer.reset();
        }
        if (IsLaunching() || IsGateOpening()) {
            // A launch ends the reverse for good.
            mFullBlipDone = false;
            mIntakeBackedOut = false;
        }
        double hold = mProperties.rejectReverseHoldSeconds;
        boolean backIntake = full || (mIntakeBackedOut && mIntakeBackTimer.seconds() < hold);
        boolean backTransfer = backIntake && mFullBlipDone
                && mFullBlipTimer.seconds() < mProperties.rejectFullTransferBlipSeconds;
        boolean pauseTransfer = TransferPaused();
        if (mBlipRpm != 0) {
            mIntake.SetRpm(mBlipRpm);
            mTransfer.SetRpm(0);
        } else if (mReverseHeld) {
            mIntake.SetRpm(-mProperties.intakeReverseRpm);
//            mTransfer.SetRpm(-mProperties.transferReverseRpm);
        } else if (IsGateOpening()) {
            // The driver just pulled the trigger and the gate is still swinging open. Stop
            // the transfer so it is not pushing a ball against the gate. The intake drops to
            // its launch-feed speed right away, not when the gate is open, so balls are
            // already slowing when the launch starts (coach, 2026-11-04). Once the gate is
            // fully open, the next branch feeds the launch.
            if (IsRunning()) {
                mIntake.SetRpm(IntakeRoller(mProperties.intakeRpm * mProperties.launchFeedIntakeScale));
            } else {
                mIntake.SetRpm(0);
            }
            mTransfer.SetRpm(0);
        } else if (IsLaunching()) {
            // Feeding the launch: slower, so balls go into the launcher one at a time at a
            // steady rate. The transfer feeds, the intake pushes up any ball stuck below it.
            mIntake.SetRpm(IntakeRoller(mProperties.intakeRpm * mProperties.launchFeedIntakeScale));
            mTransfer.SetRpm(mProperties.transferRpm * mProperties.launchFeedTransferScale);
        } else if (backIntake) {
            // Full: the intake roller backs out whatever comes in, and the transfer keeps
            // pushing forward so the balls sit against the switches and the count stays true.
            // With rejectTransferBallCount (5) or more, one is past the limit: the transfer backs
            // out too, so the extra ball can go back down whichever switch it is on.
            mIntake.SetRpm(IntakeRoller(-mProperties.intakeReverseRpm));
            // Both carry on for rejectReverseHoldSeconds after the count drops, even if cross
            // has been let go.
            if (backTransfer) {
                mTransfer.SetRpm(-mProperties.transferReverseRpm);
            } else if (pauseTransfer) {
                // An auto, full: wait for the launch, don't pack the balls against the gates.
                mTransfer.SetRpm(0);
            } else if (IsRunning()) {
                mTransfer.SetRpm(mProperties.transferRpm);
            } else {
                mTransfer.SetRpm(0);
            }
        } else if (mRejecting) {
            // One ball too many (no ball switches): spit it out the bottom, keep the rest moving up.
            mIntake.SetRpm(-mProperties.intakeReverseRpm);
            mTransfer.SetRpm(mProperties.transferRpm);
        } else if (IsRunning()) {
            // Intaking on purpose (cross, or an auto): full speed.
            mIntake.SetRpm(IntakeRoller(mProperties.intakeRpm));
            if (pauseTransfer) {
                // An auto, full: wait for the launch, don't pack the balls against the gates.
                mTransfer.SetRpm(0);
            } else {
                mTransfer.SetRpm(mProperties.transferRpm);
            }
        } else {
            mIntake.SetRpm(0);
            mTransfer.SetRpm(0);
        }
        // A blip lasts one loop: the recorder asks again while it wants more.
        mBlipRpm = 0;
        if (mOp.Shows(TelemetryGroup.INTAKE)) {
            ShowStatus();
        }
    }

    /**
     * Auto-reject: count how long pollen has been detected while intaking, start a reject
     * past pollenRejectAfterSeconds, end it after pollenRejectSeconds, and lift the block
     * once the operator lets go of the intake button.
     */
    private void WatchForAnExtraBall() {
        if (mRejecting && mRejectTimer.seconds() >= mProperties.pollenRejectSeconds) {
            mRejecting = false;
            mOn = false;
            mBlocked = true;
        }
        if (mBlocked && !mOnOffHeld) {
            mBlocked = false;
        }
        // Only while the intake roller itself is picking balls up: with it off (an auto between
        // FLOWER steps), nothing is coming in, and a reject would stop the transfer too.
        boolean intakingOnPurpose = IsRunning() && mIntakeRollerOn && !mReverseHeld && !IsLaunching()
                && !IsGateOpening();
        // With ball switches, FullLock() handles being full, with no timed reject. The timed
        // reject is only for a robot that has no ball switches and the pollen switch to go by.
        boolean watching = mProperties.pollenAutoReject && !UsesBallSwitches() && CanSeeBalls() && !mRejecting
                && intakingOnPurpose;
        if (!watching || !TooManyBalls()) {
            mPollenSeen = false;
            return;
        }
        if (!mPollenSeen) {
            mPollenSeen = true;
            mPollenSince.reset();
        }
        if (mPollenSince.seconds() >= mProperties.pollenRejectAfterSeconds) {
            mPollenSeen = false;
            mRejecting = true;
            mRejectTimer.reset();
        }
    }

    /** Is there anything to count balls with? The ball switches, or else the pollen switch. */
    private boolean CanSeeBalls() {
        return UsesBallSwitches() || mPollenSensor != null;
    }

    /**
     * Full: rejectAtBallCount balls or more on the switches, and auto-reject on. While it is
     * true, running the intake runs the intake roller BACKWARD (so no ball can come in), and
     * the transfer still runs forward to hold the balls against the switches for a true count.
     */
    private boolean FullLock() {
        return mProperties.pollenAutoReject && UsesBallSwitches()
                && mBallSensors.BallsSeen() >= mProperties.rejectAtBallCount;
    }

    private boolean UsesBallSwitches() {
        return mBallSensors != null && mBallSensors.AnyFound();
    }

    /** rejectAtBallCount balls or more on the switches. With no ball switches: pollen detected. */
    private boolean TooManyBalls() {
        if (UsesBallSwitches()) {
            return mBallSensors.BallsSeen() >= mProperties.rejectAtBallCount;
        }
        return mPollenSensor.IsDetected();
    }

    /**
     * true while cross is held (or an auto has them on), and no reject has stopped them
     * (they stay stopped until cross is let go).
     */
    public boolean IsRunning() {
        return mOn && !mBlocked;
    }

    /** The intake roller's forward speed, or 0 while the roller is switched off. */
    private double IntakeRoller(double rpm) {
        if (!mIntakeRollerOn) {
            return 0;
        }
        return rpm;
    }

    /**
     * true: the intake roller runs whenever the rollers run (normal, TeleOp). false: only the
     * transfer runs; the intake roller stays off. An auto calls this.
     */
    public void SetIntakeRollerOn(boolean on) {
        mIntakeRollerOn = on;
    }

    /**
     * true: this is an auto, so the transfer may pause while the robot is full
     * ({@code autoTransferPauses}). TeleOp never calls this, so it never pauses there.
     */
    public void SetAutoTransferPause(boolean inAuto) {
        mAutoTransferPause = inAuto;
    }

    /**
     * Should the transfer wait for the next launch instead of pushing? Only in an auto, with
     * the setting on, with ball switches to count by, and with MORE than {@code aboveBalls}
     * balls on them. This only decides what the transfer does BETWEEN launches: while the
     * gates are open, Process() feeds the launch and never asks.
     *
     * <pre>
     *     aboveBalls 3:   3 balls: runs    4 balls: pauses    5 balls: pauses
     * </pre>
     *
     * @param inAuto       true in an auto, false in TeleOp
     * @param enabled      {@code autoTransferPauses}
     * @param sensorsFound false when no ball switch is in the robot configuration
     * @param balls        how many balls the switches see right now
     * @param aboveBalls   {@code autoTransferPauseAboveBalls}
     */
    static boolean TransferPauses(boolean inAuto, boolean enabled, boolean sensorsFound,
                                  int balls, int aboveBalls) {
        return inAuto && enabled && sensorsFound && balls > aboveBalls;
    }

    /** {@link #TransferPauses} for this robot, right now. */
    private boolean TransferPaused() {
        if (!UsesBallSwitches()) {
            return false;
        }
        return TransferPauses(mAutoTransferPause, mProperties.autoTransferPauses, true,
                mBallSensors.BallsSeen(), mProperties.autoTransferPauseAboveBalls);
    }

    /** true while the intake is spitting an extra ball out. */
    public boolean IsRejecting() {
        return mRejecting;
    }

    /** true once the launch gates are all the way open, so balls can go through. */
    private boolean IsLaunching() {
        return mLaunchGates != null && mLaunchGates.IsFullyOpen();
    }

    /** true while the launch gates have been told to open but are still swinging. */
    private boolean IsGateOpening() {
        return mLaunchGates != null && mLaunchGates.IsOpen() && !mLaunchGates.IsFullyOpen();
    }

    /**
     * true: intake and transfer run forward. false: off. An auto calls this. In TeleOp, cross
     * decides every loop, so this only lasts until the next HandleUserInput().
     */
    public void SetOn(boolean on) {
        mOn = on;
    }

    public boolean IsOn() {
        return mOn;
    }

    /** true while square is held: both rollers run backward. */
    /** The intake roller, for the test log and test telemetry (0050). */
    public Roller GetIntakeRoller() {
        return mIntake;
    }

    /** The transfer, for the test log and test telemetry (0050). */
    public Roller GetTransferRoller() {
        return mTransfer;
    }

    public boolean IsReversing() {
        return mReverseHeld;
    }

    private void ShowStatus() {
        String state = "off";
        if (mReverseHeld) {
            state = "REVERSE (spitting out)";
        } else if (IsGateOpening()) {
            state = "transfer PAUSED while the gate opens";
        } else if (IsLaunching()) {
            state = String.format("feeding the launch: intake %.0f%%, transfer %.0f%%",
                    mProperties.launchFeedIntakeScale * 100, mProperties.launchFeedTransferScale * 100);
        } else if (mRejecting) {
            state = "FULL: spitting an extra ball out";
        } else if (mBlocked) {
            state = "STOPPED after a reject: let go of cross";
        } else if (IsRunning() && TransferPaused()) {
            state = "transfer PAUSED: full, waiting for the launch";
        } else if (IsRunning() && !mIntakeRollerOn) {
            state = "transfer ON, intake roller off";
        } else if (IsRunning()) {
            state = "ON, full speed";
        }
        mOp.mTelemetry.addData("Intake + transfer (gamepad 2: hold cross to run, hold square reverse)", state);
        mIntake.ShowStatus();
        mTransfer.ShowStatus();
    }
}

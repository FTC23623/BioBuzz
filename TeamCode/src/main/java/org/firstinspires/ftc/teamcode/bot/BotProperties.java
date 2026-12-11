package org.firstinspires.ftc.teamcode.bot;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import org.firstinspires.ftc.teamcode.BuildConfig;
import org.firstinspires.ftc.teamcode.types.Alliance;

/**
 * Every setting on the robot, with a name and its normal value.
 *
 * <p>A {@code 0.05} typed straight into the code is a bug waiting to happen.
 * {@code trgBtnThresh} is something a student can find and change.
 *
 * <p><b>How an OpMode uses it.</b> Make one, change only what this OpMode needs to be
 * different, then build the {@link Bot} with it:
 *
 * <pre>
 *     BotProperties properties = new BotProperties();
 *     properties.driveDisabled = true;       // this OpMode only tests the launcher
 *     properties.pollenLauncherRpm = 2000;   // and starts it slower than normal
 *     Bot bot = new Bot(this, properties);
 * </pre>
 *
 * <p>A change made in an OpMode only counts in that OpMode. To change a setting for every
 * OpMode, change its normal value in this file.
 *
 * <p>The Safe Mode and competition settings at the bottom are locked: the same in every OpMode.
 *
 * <p><b>Live tuning.</b> With FTC Dashboard open on a laptop, the settings listed in
 * {@code Bot.LiveTuning} show up under "Config" and can be changed while the robot runs.
 * A change made there is lost at STOP: write the winning number here (docs/decisions/0022).
 *
 * <p>This file took over from types/Constants.java (docs/decisions/0010). The names are the
 * same, so {@code Constants.driveSlow} in an older note means {@code driveSlow} here.
 */
public class BotProperties {

    // ---- Which parts of the robot this OpMode uses ----------------------------------------
    // Normally all of them. Switch a part off to test another part alone. A part that is
    // off is never set up, so it does not even have to be in the robot configuration.

    /**
     * true: no driver control of the wheels. The Bot never touches the drive motors or the
     * heading sensor. Autos set this too: in an auto, Pedro Pathing drives the wheels.
     */
    public boolean driveDisabled = false;
    /** true: the Bot never touches the two launcher motors. */
    public boolean launcherDisabled = false;
    /** true: the Bot never touches the intake and transfer motors. */
    public boolean intakeDisabled = false;
    /** true: the Bot never touches the pollen and nectar launch servos. */
    public boolean launchGatesDisabled = false;
    /** true: the Bot never touches the flower extractor servo. */
    public boolean flowerExtractorDisabled = false;
    /** true: the Bot never looks for a camera. Aim assist is off. */
    public boolean visionDisabled = false;
    /** true: the Bot never touches the indicator light. */
    public boolean indicatorDisabled = false;
    /** true: the Bot never touches the headlight. */
    public boolean headlightDisabled = false;
    /** true: the Bot never touches the LED strip. */
    public boolean stripDisabled = false;
    /**
     * true: no motor tuner. Off in every OpMode except Test: Motor Tuning, because the tuner
     * uses the same launcher motor as the launcher, and gamepad 1's D-pad, which the drive
     * uses to arc around the hive.
     */
    public boolean motorTunerDisabled = true;
    /**
     * true: no launch servo tuner. Off in every OpMode except Test: Launch Servo Tuning,
     * because it uses the same D-pad as the drive and the motor tuner.
     */
    public boolean launchServoTunerDisabled = true;
    /**
     * true: no pose recorder. Off in every OpMode except Tool: Pose Recorder, because it
     * uses cross, triangle and square on gamepad 1 (docs/decisions/0024).
     */
    public boolean poseRecorderDisabled = true;

    // ---- Drive ------------------------------------------------------------------------------

    /**
     * true: forward on the stick is always away from the driver, whichever way the robot
     * faces (HyDrive, coach 2026-11-02). false: forward is the way the robot faces. The
     * Practice TeleOps and Tool: Pose Recorder pick their own.
     */
    public boolean fieldCentricDrive = true;
    /**
     * false (every match OpMode): the wheels brake when the sticks are let go. true (only
     * Tool: Launch Tuning): they coast, so the robot can be slid around by hand while
     * tuning; the camera works out where it is from the tags (docs/decisions/0054).
     */
    public boolean driveCoastWhenIdle = false;
    /**
     * true (HyDrive): circle re-sets "forward" for field-centric driving. false: circle does
     * nothing in the drive. Tool: Pose Recorder uses circle for FLOWER (0055).
     */
    public boolean circleResetsForward = true;
    /** Tool: Pose Recorder: how long a recorded step's mechanism blips, seconds (0055). */
    public double recorderBlipSeconds = 0.6;
    /**
     * true: TeleOp keeps the heading the auto left, so forward stays away from the driver
     * even though the auto turned the robot (docs/decisions/0046). Each auto says which way
     * it starts facing. Circle still re-sets forward. false: forward is the way the robot
     * faces at INIT, as before.
     */
    public boolean headingFromAuto = true;
    /**
     * A heading the auto saved longer ago than this, in seconds, is not used: the robot may
     * have been picked up and moved. A match goes from auto to TeleOp in well under this.
     */
    public double headingHandoffMaxSeconds = 120;
    /** How far a trigger has to be pulled before it counts as pressed. */
    public double trgBtnThresh = 0.05;
    /** Top drive power with no trigger held. The right trigger launches, so there is no boost. */
    public double driveNormal = 1;
    /**
     * Top drive power while holding the left bumper, for careful lining up. Half speed
     * (coach, 2026-11-03: a quarter was too slow to be useful).
     */
    public double driveSlow = 0.5;
    // Stick shaping (TeleOp only): softens the driver's sticks so a slip of the thumb doesn't
    // steer the robot. Driver feedback 2026-12-02: the drive isn't straight. Each part has its
    // own switch value (0 turns that part off), and driveShapesSticks turns all three off at
    // once for a quick A/B on the dashboard. See objects/StickShaping.
    /** true: shape the driver's sticks. false: the sticks go straight to the wheels, as before. */
    public boolean driveShapesSticks = true;
    /** A stick pushed less than this does nothing (turn, drive and strafe). 0 = off. */
    public double driveStickDeadzone = 0.08;
    /** 0 = straight response, 1 = a pure cube (gentle at the start). 0.4 is a mild softening. 0 = off. */
    public double driveStickCurve = 0.4;
    /**
     * true: square the sticks (half a push is a quarter of the power, the full push is still
     * full) instead of using driveStickCurve. Stronger softening at low speed. On by default (coach, 2026-12-02).
     */
    public boolean driveSquareSticks = true;
    /** Left stick within this many degrees of straight up, down, left or right drives dead straight. 0 = off. */
    public double driveAxisSnapDeg = 10;
    /** Mecanum wheels strafe a bit slower than they drive, so strafe gets a small boost. */
    public double driveStrafeGain = 1.1;
    /** Most a drive motor's power may change in one loop. 0.2 means 0 to full in 5 loops. */
    public double driveMotorSlewRate = 0.2;
    /** Loops a button must be held before it counts. Filters out electrical noise. */
    public int debounce = 3;
    /**
     * true: after START the Driver Station shows only the loop time and the battery, and
     * the parts skip the hardware reads they make just for the screen (the Limelight's
     * status, motor powers). For measuring loop time: tick it on the dashboard's Drive group
     * while HyDrive runs, untick it to get the full screen back. Off by default, so a match
     * (no dashboard) always has the full screen. INIT shows everything either way
     * (docs/decisions/0041).
     */
    public boolean quietTelemetry = false;
    /**
     * true: like quietTelemetry, but the launchers keep their lines: target, actual and error
     * RPM, power and its parts, at speed, and the speed from distance. For tuning the
     * launchers with the loop time as low as it goes. Off by default; on the dashboard's Drive
     * group, next to quietTelemetry (docs/decisions/0041).
     */
    public boolean launcherOnlyTelemetry = true;
    /**
     * true: every loop, send the driver's sticks (just as the gamepad reads them, -1 to 1)
     * and the yaw to the Driver Station and the dashboard, even with the quiet settings
     * above on. For telling stick drift from a wrong heading. On the dashboard's Drive group.
     * Off in a match build.
     */
    public boolean stickTelemetry = true;

    // ---- Telemetry groups --------------------------------------------------------------------
    // Each switch hides or shows one block of Driver Station lines. On the dashboard's
    // "Telemetry" group: turn on only what you are tuning. quietTelemetry and
    // launcherOnlyTelemetry above still hush everything. INIT always shows every check.
    /** An auto: step number, what the step is, how far from its end, what comes next. */
    public boolean tlmAutoStep = true;
    /** An auto: launch, aim, tip check and flower status. */
    public boolean tlmAutoLaunch = false;
    /** An auto: x, y, heading and the yaw handed to TeleOp. */
    public boolean tlmPose = false;
    /** The launchers and launch gates. */
    public boolean tlmLauncher = true;
    /** The camera: tags, range, bearing. */
    public boolean tlmVision = false;
    /** The drive: aim assist, launch hold, arc, wiggle. */
    public boolean tlmDrive = false;
    /** The intake, the pollen and nectar sensors, the flower extractor. */
    public boolean tlmIntake = false;
    /** The indicator light and light strip. */
    public boolean tlmLights = false;

    /** Is this telemetry group switched on? (The quiet settings are checked by HydraOpMode.) */
    public boolean TelemetryOn(org.firstinspires.ftc.teamcode.types.TelemetryGroup group) {
        switch (group) {
            case AUTO_STEP:
                return tlmAutoStep;
            case AUTO_LAUNCH:
                return tlmAutoLaunch;
            case POSE:
                return tlmPose;
            case LAUNCHER:
                return tlmLauncher;
            case VISION:
                return tlmVision;
            case DRIVE:
                return tlmDrive;
            case INTAKE:
                return tlmIntake;
            default:
                return tlmLights;
        }
    }
    /**
     * true: every loop, one line goes to a CSV file on the hub, in /sdcard/FIRST/logs/: the
     * buttons held (aim, launch, ...), the Limelight's distances, the launcher and roller
     * speeds and powers. For testing; costs a little loop time. Off for matches
     * (docs/decisions/0050, docs/match-day-settings.md).
     */
    public boolean testLog = false;
    /**
     * true: the Driver Station shows the same numbers as the test log, one line each ("T
     * launch: 1"), even with quiet or launcher-only telemetry on: buttons as 0 or 1,
     * distances, the transfer's RPM and power. Plain numbers, so FTC Dashboard graphs each
     * one. For testing; about 40 lines, so it costs loop time. Off for matches.
     */
    public boolean testTelemetry = false;
    /**
     * true (only Tool: Launch Tuning turns it on): the driver's cross marks the last shot
     * made and triangle missed, in the test log (docs/decisions/0052).
     */
    public boolean tuningMarks = false;
    /** A shot starts when the pollen speed falls this far under the target with the gates open, RPM. */
    public double shotDipRpm = 100;
    /** A shot is over once the speed is back within this of the target, RPM. */
    public double shotRecoveredRpm = 30;
    /** A shot that hasn't recovered after this long is over anyway, seconds. */
    public double shotTimeoutSeconds = 1.5;
    /**
     * How often the battery voltage is read, in milliseconds. Each read is an extra trip to
     * the hub, so not every loop. 250 = four times a second, more than enough for a graph.
     */
    public double batteryReadMs = 250;

    // Driver practice options, from Decode's DrivePractice (docs/decisions/0018). Swapped
    // sticks and tight turns are off in HyDrive; the Practice TeleOps switch them on. Drift
    // assist is on everywhere (0034).
    /** true: left stick X turns and right stick X strafes. Left stick Y still drives. */
    public boolean driveSwapStrafeRotate = false;
    /** Turning gets this much of the stick when swapped, since one thumb drives and turns. */
    public double driveSwappedTurnGain = 0.5;
    /** true: turning wins over driving when both sticks are pushed. Not used when swapped. */
    public boolean driveTightTurns = false;
    /** How much stronger turning is with tight turns on. 1.5 = half again as strong. */
    public double driveTightTurnGain = 1.5;
    /**
     * true: hold the LEFT TRIGGER while turning and the robot pivots on its inside back
     * corner instead of its middle, like a car drifting. On in HyDrive and the Practice
     * TeleOps (coach, 2026-11-02: it was the right bumper and Practice only; slow mode moved
     * to the right bumper to make room, then to the left bumper on 2026-11-03).
     */
    public boolean driveDriftAssist = true;
    /** Drift pivot, side to side. 0 = the robot's middle, 0.5 = the inside wheels (square robot). */
    public double driveDriftSideGain = 0.5;
    /** Drift pivot, front to back. 0 = the robot's middle, 0.5 = the back wheels (square robot). */
    public double driveDriftRearGain = 0.5;

    // ---- Drive hardware names (must match the robot configuration on the Driver Station) --

    public String cfgDriveFrontLeft = "leftFront";
    public String cfgDriveFrontRight = "rightFront";
    public String cfgDriveBackLeft = "leftBack";
    public String cfgDriveBackRight = "rightBack";
    public String cfgPinpoint = "pinpoint";
    /**
     * At INIT the Pinpoint is reset, which takes about 0.25 s. It only counts as ready once it
     * has been seen calibrating, or this many seconds after the reset was asked for, so a
     * heading kept from the auto is never set from the Pinpoint's old heading.
     */
    public double pinpointResetWaitSeconds = 0.5;
    /** The IMU inside the Control Hub. Every Control Hub configuration has it by default. */
    public String cfgHubImu = "imu";

    // ---- goBILDA Pinpoint odometry (tuned on the Decode robot) -------------------------
    // These only affect position tracking, not heading. Field-centric drive needs heading
    // alone, so a mistake here will not change how the robot drives. From Decode
    // MecanumDrive.PARAMS.inPerTick and PinpointLocalizer.PARAMS (lines 19-20).

    /** goBILDA 4-bar pod: 19.894 ticks per mm, the pod type the Pinpoint Tuner was told (2026-10-17). */
    public double pinpointInPerTick = 1 / (19.89436789 * 25.4);
    public double pinpointParYTicks = -1209.212244933345;
    public double pinpointPerpXTicks = -2661.37617633336;

    // ---- Robot size ------------------------------------------------------------------------
    // The outside of the frame, bumpers and all. This bot is 18 long and 16 wide (width was
    // listed as 18 until 2026-12-03, the old Code bot's). Used by the visualizer export, which
    // draws the robot, and by the garden pickup poses in AutoStrategyG.

    /** Frame length, front to back, in inches. */
    public double frameLengthIn = 18;
    /** Frame width, side to side, in inches. */
    public double frameWidthIn = 16;
    /** Extra room left between a spinning corner and the wall, in inches. */
    public double turnClearanceIn = 0.5;

    // ---- Control Hub IMU mounting (docs/decisions/0005) ---------------------------------
    // Which way the REV logo and the USB ports point on the robot. Wrong values make
    // turning read as tilting. Decode's robot: logo LEFT, USB UP (Decode Imu_Hub line 28).
    // Check this robot: if turning left does not raise Yaw on the Driver Station, fix these.

    public RevHubOrientationOnRobot.LogoFacingDirection hubLogoFacing =
            RevHubOrientationOnRobot.LogoFacingDirection.LEFT;
    public RevHubOrientationOnRobot.UsbFacingDirection hubUsbFacing =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;

    // ---- Odometry pods, read by Pedro Pathing (docs/decisions/0008) ---------------------
    // With no Pinpoint, the two odometry pods plug straight into the hub's encoder jacks.
    // An encoder jack belongs to a motor port, so the "name" of a pod is the name of the
    // motor on that port. CHECK THESE ON THE ROBOT: they are a guess until someone looks.

    /** Motor port whose encoder jack has the pod that rolls when the robot drives FORWARD. */
    public String cfgForwardPodPort = "leftFront";
    /** Motor port whose encoder jack has the pod that rolls when the robot drives SIDEWAYS. */
    public String cfgStrafePodPort = "rightBack";

    // ---- Nectar launcher (docs/decisions/0009-launcher-velocity-control.md) ---------------
    // The launcher holds a SPEED (RPM), not a power. Each loop it measures the wheel's
    // speed and picks the power that gets it to the target. Starting numbers are Decode's
    // (Decode subsystems/Launcher.java lines 36-48, types/Constants.java lines 17-18).

    /** The launcher motor. Must match the robot configuration on the Driver Station. */
    public String cfgLaunchNectar = "nectarLauncher";
    /**
     * Encoder ticks for one turn of the launcher motor's shaft. 28 = a motor with the
     * encoder on the bare motor shaft (no gearbox), like Decode's. CHECK THIS: a geared
     * motor has a different number, and every RPM on the screen will be wrong.
     */
    public double launcherTicksPerRev = 28;
    /**
     * Pollen launcher target speed. D-pad up / down on gamepad 2 changes it while driving,
     * and so does the dashboard. Each launcher has its own speed.
     */
    public double pollenLauncherRpm = 3100;
    /**
     * Nectar launcher target speed. With range tuning on it follows the nectar curve below,
     * and D-pad right / left on gamepad 2 trims that curve (nectarRangeTrimRpm). Off, the
     * D-pad changes this number itself.
     */
    public double nectarLauncherRpm = 3100;
    /** How much one D-pad press changes a launcher's target speed (or its trim, below). */
    public double launcherRpmStep = 25;

    // ---- Launcher speed from distance (docs/decisions/0038) --------------------------------
    // A farther shot needs a faster wheel. While the camera sees our hive, the pollen
    // launcher's target follows the table below, so the wheel is already at the right speed
    // when the trigger is pulled. Measured by the coach, 2026-11-02: 2900 at 110 in, 3300
    // past 140 in; the far row raised 25 to 3325 on 2026-11-03. The rows between are a
    // straight line from 2900 to 3325, rounded; tune each on the robot. 2026-11-04: an inertia
    // wheel went on, so the near shot came down 150 to 2750; the far shot stayed 3325, then
    // came down 100 to 3225 the same day. 2026-11-05: the whole curve up 50, 2800 to 3275.
    // Later: near shots overshot a little, so the near end came down 30 to 2770; the far end
    // stayed 3275 (about -21 at 120 in, -11 at 130 in, 0 at 140 in). Then the whole curve
    // came down another 35: 2735 to 3240. Then the whole curve back up 25: 2760 to 3265.
    // Then from the robot: 120 in down 80, 130 in down 100, 140 in and past down 150. One
    // curve could not bend that way, so the curve became four measured shots joined by
    // straight lines (launchMid1 and launchMid2 added; launchCurve removed). Then the whole
    // pollen curve down 100: 2660, 2731, 2883, 3015. Then down 25 more (coach, 2026-11-25):
    // 2635, 2706, 2858, 2990.

    /**
     * true: the pollen launcher's target follows the distance curve below whenever a tag of
     * ours is in view, and D-pad up / down trims the curve instead of setting the speed. false:
     * the D-pad and the dashboard set pollenLauncherRpm directly, as before.
     */
    public boolean launcherRangeTuning = true;
    // The speed comes from four measured shots, near to far, joined by straight lines and
    // stepped every launchBandIn inches:
    //
    //     110 in 2635   120 in 2706   130 in 2858   140 in 2990
    //     124 in = 2706 + (2858 - 2706) x 4/10 = 2767
    //
    // Nearer than nearIn uses the near speed; farther than farIn uses the far speed. To tune
    // one distance, change just its RPM: the lines on either side follow. Keep the inches in
    // order, near to far.
    /** The near measured shot: distance, in inches. */
    public double launchNearIn = 110;
    /**
     * The near measured shot: RPM that scored from there (2900, less 150 for the inertia
     * wheel, +50 on 2026-11-05, -30 for overshooting up close, -35 with the whole curve,
     * +25 with the whole curve, -100 with the whole curve, -25 with the whole curve).
     */
    public double launchNearRpm = 2635;
    /** The first middle shot: distance, in inches. */
    public double launchMid1In = 120;
    /** The first middle shot: RPM (2911 on the old curve, down 80, then -100 with the whole curve, -25 with the whole curve). */
    public double launchMid1Rpm = 2706;
    /** The second middle shot: distance, in inches. */
    public double launchMid2In = 130;
    /** The second middle shot: RPM (3083 on the old curve, down 100, then -100 with the whole curve, -25 with the whole curve). */
    public double launchMid2Rpm = 2858;
    /** The far measured shot: distance, in inches. Every distance past it uses its speed. */
    public double launchFarIn = 140;
    /**
     * The far measured shot: RPM that scored from there and past it (3300 measured, +25 on
     * 2026-11-03, -100 on 2026-11-04, +50 on 2026-11-05, -35 with the whole curve, +25 with
     * the whole curve, -150 from 145 in on the robot, -100 with the whole curve, -25 with
     * the whole curve).
     */
    public double launchFarRpm = 2990;
    // The NECTAR launcher's own curve (docs/decisions/0057). The same four distances as
    // pollen, its own four speeds. Until 2026-11-21 nectar had one fixed speed (3100). It
    // started as the pollen curve plus 50 (2760, 2831, 2983, 3115, each +50).
    /** Nectar, the near shot (at launchNearIn): RPM. */
    public double nectarNearRpm = 2810;
    /** Nectar, the first middle shot (at launchMid1In): RPM. */
    public double nectarMid1Rpm = 2881;
    /** Nectar, the second middle shot (at launchMid2In): RPM. */
    public double nectarMid2Rpm = 3033;
    /** Nectar, the far shot (at launchFarIn, and past it): RPM. */
    public double nectarFarRpm = 3165;
    /** The speed changes in steps this many inches apart, so it doesn't hunt with every reading. */
    public double launchBandIn = 2;
    /**
     * Steady range (docs/decisions/0048): true (since 2026-11-05) uses the two settings below.
     * false uses the biggest tag's distance and plain steps, as before. Gamepad 2 cross flips
     * it during a run, to compare; so does the dashboard.
     */
    public boolean steadyRange = true;
    /**
     * With steadyRange: the distance is the average of our hive's tags in view, not the
     * biggest tag's alone, so it doesn't jump when a different tag looks biggest.
     */
    public boolean steadyRangeAverage = true;
    /**
     * With steadyRange: inches past a step's edge before the speed moves to the next step, so
     * a distance wobbling on an edge doesn't flip the speed every loop. 0 = no hold.
     */
    public double launchBandHoldIn = 1;
    /**
     * Always-track range (docs/decisions/0049): true follows the distance curve in TeleOp
     * whenever a tag of ours is seen, not only while the driver holds aim or launch, so the
     * wheel is already at speed when aiming starts. Gamepad 2 circle flips it. false (today):
     * only while aiming, as before.
     */
    public boolean rangeAlwaysTracks = true;
    /**
     * With rangeAlwaysTracks: only follow while the tag reads as tipped up, by its tilt
     * below. The hive's tags can be seen before the basket tips (coach, 2026-11-05). While
     * aiming, the distance is followed either way.
     */
    public boolean rangeNeedsTipped = true;
    /**
     * Which of the tag's angles in the Limelight (camera space) is its tilt: false = pitch,
     * true = roll. CHECK: watch the "Tag tilt" line while the basket tips, and pick the one
     * that changes.
     */
    public boolean tagTiltFromRoll = false;
    /** The tag counts as tipped while its tilt is from this... CHECK, in degrees. */
    public double tagTippedMinDeg = -20;
    /** ...to this. CHECK, in degrees. */
    public double tagTippedMaxDeg = 20;
    /**
     * true: while the launch gates are open, the pollen speed stops following the distance
     * and holds the target it had when they opened, so it doesn't jump mid-launch. false
     * (today): it keeps following. TeleOp and the autos (docs/decisions/0050).
     */
    public boolean launchLocksRpm = true;
    // ---- Settle before launch (docs/decisions/0056) ----------------------------------------
    // On the launch command the pollen target stops following the distance (it is LOCKED),
    // and the gates wait until the wheel has stayed within launchSettleBandRpm of it for
    // launchSettleHoldSeconds. If it never does, they open anyway after
    // launchSettleTimeoutSeconds. While driving, the distance still keeps the speed close.
    /**
     * TeleOp: true (today) = the operator's pollen launch trigger locks the pollen speed and
     * waits for it to settle before the pollen gate opens. Nectar never waits. false = the gates open as soon as the camera lock allows.
     */
    public boolean teleopLaunchSettles = true;
    /**
     * true (today): in TeleOp the NECTAR gate settles too, before it opens. There is one
     * transfer for both launchers, so a ball is already pressed against the closed nectar gate
     * (coach, 2026-11-25): without this it left the moment the gate opened, whatever the
     * nectar wheel was doing. Needs teleopLaunchSettles on as well. Same band, hold and
     * timeout as pollen.
     */
    public boolean teleopNectarSettles = true;
    /**
     * Autos: true = each LAUNCH, once at autoLaunchMinRpm, also locks the speed and waits for
     * it to settle (on since 2026-11-27, so the curve's target is reached, not just the floor).
     * false = it opens at autoLaunchMinRpm, as before.
     */
    public boolean autoLaunchSettles = true;
    /**
     * Autos, LAUNCH_WHEN_TAG_SEEN only: true (today) = settle like above even with
     * autoLaunchSettles off. The tag sets a new, farther target just before the launch, and
     * the turn to the hive has only just stopped, so the wheel needs a moment to get there.
     */
    public boolean autoTagLaunchSettles = true;
    /** Settled means within this many RPM of the locked target, either way. 80 since the robot (was 40). */
    public double launchSettleBandRpm = 80;
    /**
     * ...for this long without a break, in seconds. 0.05 = one speed reading (50 ms each),
     * so one reading in the band is enough (was 0.15, three readings).
     */
    public double launchSettleHoldSeconds = 0.05;
    /** The most a launch waits to settle before the gates open anyway, in seconds. */
    public double launchSettleTimeoutSeconds = 1.0;
    /**
     * Added to every step of the curve. D-pad up / down on gamepad 2 moves it by
     * launcherRpmStep while range tuning is on, so the operator can nudge every shot faster
     * or slower on the day. On the dashboard's Launcher group.
     */
    public double launcherRangeTrimRpm = 0;
    /**
     * The same for the nectar curve: added to every nectar step. D-pad right / left on
     * gamepad 2 moves it by launcherRpmStep while range tuning is on (docs/decisions/0057).
     */
    public double nectarRangeTrimRpm = 0;
    /** The target speed never goes above this. */
    public double launcherMaxRpm = 6000;
    /** How often the launcher measures its speed and picks a new power, in milliseconds. */
    public double launcherUpdateMs = 50;
    /** "At speed" means the measured RPM is within this much of the target. */
    public double launcherAtSpeedRpm = 50;
    /**
     * A powered launcher reading slower than this (backward) is spinning the wrong way. A
     * ball or a bump can kick a wheel backward for a moment; that is fine.
     */
    public double launcherWrongWayRpm = -100;
    /**
     * Only a launcher that stays backward this long, in seconds, while powered, is stopped.
     * Shorter reverses are ignored. Turning the launchers off and on again clears the stop.
     */
    public double launcherWrongWaySeconds = 1.0;

    // ---- Pollen launcher, intake and transfer (docs/decisions/0019 and 0023) ---------------
    // The pollen launcher uses the nectar launcher's settings above (ticks per turn, gains,
    // steps), so the two must be the same kind of motor.

    /** The second launcher motor. Must match the robot configuration on the Driver Station. */
    public String cfgLaunchPollen = "pollenLauncher";
    /** The intake motor. Must match the robot configuration on the Driver Station. */
    public String cfgIntake = "intake";
    /** The transfer motor. Must match the robot configuration on the Driver Station. */
    public String cfgTransfer = "transfer";
    // Launcher directions, like the intake's: true = the motor is set REVERSE, false = the
    // normal way (FORWARD). If the screen says a launcher spins the wrong way and stops it,
    // flip its setting.
    /** true: the nectar launcher runs REVERSE. It is mounted the other way on this bot (coach, 2026-10-31). */
    public boolean nectarLauncherReversed = false;
    /** true: the pollen launcher runs REVERSE. false: the normal way, FORWARD. */
    public boolean pollenLauncherReversed = true;
    /** true: the intake spins the other way. CHECK on the robot: it should pull balls in. */
    public boolean intakeReversed = false;
    /** true: the transfer spins the other way. CHECK on the robot: it should carry balls up. */
    public boolean transferReversed = false;
    /**
     * Encoder ticks for one turn of the intake and transfer OUTPUT shafts. The intake and
     * transfer top out at 1150 RPM while the launchers do 6000 (coach, 2026-11-02), so they
     * are NOT the same motor as the launchers: a 1150 RPM goBILDA motor has a 5.2:1 gearbox,
     * and its encoder gives 145.1 ticks per turn of the output shaft (goBILDA's number).
     * CHECK in Test: Motor Tuning: at a 1150 target the actual RPM should read about 1150
     * with the power near 1. Actual far below target at full power means this is too big;
     * target reached at low power means it is too small.
     */
    public double intakeTicksPerRev = 145.1;
    // Speeds are in output RPM, out of a 1150 top. 100% when intaking on purpose, a share
    // of that when feeding a launch (launchFeed...Scale), about a third backward.
    /** Intake target speed, pulling balls in: full speed. Each roller has its own speed. */
    public double intakeRpm = 1150;
    /** Transfer target speed, carrying balls up to the launchers: full speed. */
    public double transferRpm = 1150;
    // While a launch is being fed (the gates fully open), each roller runs at a fraction of
    // its speed above, so balls go into the launcher one at a time at a steady rate.
    // Intaking on purpose is always 100%.
    /** The intake's share while feeding a launch: 0.8 (was 0.5, then 0.7, then 1.0). */
    public double launchFeedIntakeScale = 0.65;
    /**
     * The transfer's share while feeding a launch: 0.8. Was 0.3 (at half the balls ran into
     * each other at the launcher, coach, 2026-11-03), then 0.5, then 0.7.
     */
    public double launchFeedTransferScale = 0.8;
    // Reverse is SLOWER than forward on purpose: at full speed one tap of square emptied the
    // robot. About a third of forward lets the operator let out one ball at a time (coach,
    // 2026-11-02). Both are on the dashboard's Intake group: tune them there, then write the
    // winner here.
    /**
     * Intake speed while gamepad 2 holds square: spitting balls back out, for when the robot
     * has picked up too many. A plus number; the code turns it into backward.
     */
    public double intakeReverseRpm = 1000;
    /** Transfer speed while gamepad 2 holds square, carrying balls back down. A plus number. */
    public double transferReverseRpm = 400;
    // Auto-reject (docs/decisions/0040): while the ball switches (BallSensors) together see
    // rejectAtBallCount balls or more, the robot is full: running the intake runs the intake
    // roller BACKWARD, so nothing more comes in, while the transfer keeps pushing forward to
    // hold the balls against the switches for a true count (until rejectTransferBallCount,
    // 5, balls: then it backs out too). It lifts when the count drops.
    // A robot with no ball switches falls back to the old pollen switch: pollen detected for
    // pollenRejectAfterSeconds spits the ball out for pollenRejectSeconds, and then the
    // operator's intake and transfer stop until cross is let go.
    /** This many balls (or more) on the pollen and nectar switches together makes the robot full. */
    public int rejectAtBallCount = 4;
    /**
     * This many balls (or more) also blip the TRANSFER backward (rejectFullTransferBlipSeconds),
     * so the extra ball can go back down. At 4 only the intake roller reverses. Any mix of
     * switches counts: pollen and nectar are added together.
     */
    public int rejectTransferBallCount = 5;
    /**
     * A reject keeps reversing this long after the ball count drops, in seconds, so the extra
     * ball really leaves. 0 = stop as soon as the count drops. 0.5 since 2026-12-05: we were
     * still holding too many, with pollen sneaking into the nectar side of the transfer.
     */
    public double rejectReverseHoldSeconds = 0.5;
    /**
     * On reaching rejectTransferBallCount (5), the TRANSFER runs backward this long, in
     * seconds, once. At 4 it doesn't (coach, 2026-12-07). 0 = off.
     */
    public double rejectFullTransferBlipSeconds = 0.25;
    /**
     * true: reject an extra ball by itself. false: never auto-reject; the operator watches
     * for an extra ball and spits it out with square. Also on the dashboard's Intake group.
     */
    public boolean pollenAutoReject = true;
    /** With no ball switches: pollen must stay detected this long while intaking, in seconds, before a reject. */
    public double pollenRejectAfterSeconds = 0.75;
    /** With no ball switches (the pollen switch decides): how long the spit lasts, in seconds. */
    public double pollenRejectSeconds = 0.5;
    /** How much one D-pad press changes a roller's speed in Test: Motor Tuning. Same as the launchers'. */
    public double intakeRpmStep = 50;
    /** The intake and transfer target speed never goes above this: the motors' top speed. */
    public double intakeMaxRpm = 1150;
    /**
     * false (today): the intake and transfer hold a SPEED, by the hub's speed control and
     * the gains below. true: they get a plain POWER instead, the speed setting as a share of
     * intakeMaxRpm (1150 = full power, 575 = half). The RPM settings above work either way.
     * On the dashboard's Intake group (docs/decisions/0050).
     */
    public boolean rollerUsePower = true;
    // Hub speed-control gains for the intake and transfer (docs/decisions/0025). The hub
    // runs this loop itself; we only hand it the numbers. Starting values are the REV hub's
    // usual defaults, so nothing changes until someone tunes them. CHECK on the robot: the
    // INIT screen shows "hub started with". If it differs, copy those numbers here.
    // Tuning order: kF first, then kP, then kI. Leave kD at 0.
    /** Proportional: how hard the hub pushes back when the roller is off its target speed. */
    public double rollerKP = 10;
    /** Integral: extra push for being off target for a long time. */
    public double rollerKI = 3;
    /** Derivative: brakes fast changes. Usually 0 for a roller. */
    public double rollerKD = 0;
    /** Feed forward: a guess of the power from the target alone. */
    public double rollerKF = 0;

    // ---- Launch servos (docs/decisions/0020) ---------------------------------------------
    // A ball launches when its servo "opens". Test: Launch Servo Tuning finds the closed and
    // open spots for each one.

    /** The pollen launch servo. CHECK: must match the robot configuration on the Driver Station. */
    public String cfgPollenServo = "pollenServo";
    /** The nectar launch servo. CHECK: must match the robot configuration on the Driver Station. */
    public String cfgNectarServo = "nectarServo";
    /**
     * The flower extractor servo. Tuned in the same OpMode as the launch servos, with the
     * same range and step below, so it must be the same kind of servo.
     */
    public String cfgFlowerExtractor = "flowerExtractor";
    /**
     * How far the servo turns from position 0 to position 1, in degrees. 300 = a goBILDA
     * 2000 series servo. CHECK THIS: a REV Smart Servo is 270, and every degree on the
     * screen will be off if this is wrong. Positions (0 to 1) are right either way.
     */
    public double launchServoRangeDeg = 300;
    /** How far one D-pad press turns a launch servo while tuning, in degrees. */
    public double launchServoStepDeg = 5;
    /**
     * How long a launch servo takes to turn 60 degrees, in seconds. The transfer waits for
     * the gate to swing out of the way before pushing balls in (docs/decisions/0028).
     * goBILDA's numbers are at 7.4 V: 25-2 Torque 0.17, 25-3 Speed 0.07, 25-4 Super Speed
     * 0.035. The hub's servo ports give about 5 V, so a servo is slower there. 0.11 makes
     * the whole wait about 0.2 s (coach, 2026-10-31). If the transfer starts before the gate
     * is out of the way, raise it.
     */
    public double launchServoSecondsPer60Deg = 0.11;
    /** Extra wait after the servo should be open, in seconds, for the load on it. */
    public double launchServoExtraSeconds = 0.05;

    // Closed and open spots, measured with Test: Launch Servo Tuning. No servo goes outside
    // its closed-to-open range. The two launch servos face each other, so pollen's numbers
    // are nectar's flipped.

    /** Nectar launch servo position when closed. */
    public double nectarServoClosed = 0;
    /** Nectar launch servo position when open (launching). */
    public double nectarServoOpen = 0.267;
    /** Pollen launch servo position when closed. */
    public double pollenServoClosed = 0.267;
    /** Pollen launch servo position when open (launching). */
    public double pollenServoOpen = 0;
    /** Flower extractor position when closed (stored): gamepad 2 triangle not held. */
    public double flowerExtractorClosed = 0;
    /** Flower extractor position when open (deployed): gamepad 2 triangle held. 0.567 plus 5 degrees. */
    public double flowerExtractorOpen = 0.535;
    /**
     * Tuning only: the bumpers may push the flower extractor this many degrees past open,
     * to try a further deployed spot. Cross / A still deploys to flowerExtractorOpen. 10
     * degrees past 0.584 is about 0.617.
     */
    public double flowerExtractorTuneExtraDeg = 10;
    /**
     * How fast a Pedro auto drives, as a part of top speed: 1 = full, 0.5 = half. Lower it to
     * check a new path on the field, then put it back to 1 for matches.
     */
    public double autoSpeedScale = 1;
    // Giving up on a path. Each path gets its own time limit, worked out at INIT from its
    // length and its turning (PedroAuto.GiveUpSeconds). Past it, the robot stops pushing and
    // starts the next path, so it does not keep ramming a wall or a stuck ball. If a good
    // path gets cut short, raise the margin first.

    /** The time limit is the expected time multiplied by this. 1.5 = 50% more. */
    public double autoGiveUpMargin = 2;
    /** Then this many seconds are added, for speeding up at the start and braking at the end. */
    public double autoGiveUpExtraSeconds = 1;
    /**
     * true: in an auto, the intake and transfer run from START to the end, and the launchers
     * spin the whole time. A LAUNCH step opens both launch servos.
     */
    public boolean autoRunScoring = true;
    /**
     * In an auto, true (coach, 2026-12-08): the intake roller runs along with the transfer
     * from START to the end, and INTAKE_OFF leaves it on; the ball count reject (4 or more)
     * keeps the robot from holding too many. false: only the transfer runs, and the roller
     * comes on only for FLOWER steps and between INTAKE_ON and INTAKE_OFF (docs/decisions/0047).
     */
    public boolean autoIntakeRoller = true;
    /**
     * In an auto, true: while the ball switches see MORE than autoTransferPauseAboveBalls
     * balls, the transfer stops between launches, so it is not packing the balls against the
     * closed launch gates (coach, 2026-12-10). A launch still feeds every ball: once the gates
     * are open the transfer runs at its launch share, whatever the count. It runs again when
     * the count drops. false: the transfer never pauses (as before). TeleOp never pauses it,
     * and neither does a robot with no ball switches. Also on the dashboard's Intake group.
     */
    public boolean autoTransferPauses = true;
    /**
     * autoTransferPauses: the transfer pauses with MORE than this many balls on the pollen and
     * nectar switches together. 3 = it pauses at 4 or more.
     */
    public int autoTransferPauseAboveBalls = 3;
    /** How long a 90-degree turn takes at full speed, in seconds. A guess: CHECK on the robot. */
    public double autoQuarterTurnSeconds = 1;
    /**
     * In an auto, the most a LAUNCH step waits for the launchers to reach speed before it
     * opens the gates anyway, in seconds. Usually they are already at speed: they spin from
     * START.
     */
    public double autoSpinUpSeconds = 2;
    /**
     * The FIRST launch of an auto waits up to this long instead, in seconds. The launchers
     * only start at START, and the first LAUNCH can come a second later, so it must not give
     * up early (coach, 2026-11-03). Only a launcher that never gets there opens anyway.
     */
    public double autoFirstSpinUpSeconds = 5;
    /**
     * In an auto, a LAUNCH opens the gates once the pollen launcher is spinning at least this
     * fast, in RPM. The wheels did not hold within 50 RPM of the target long enough on the
     * robot, so the auto no longer waits for "at speed" (coach, 2026-11-03: 2800, then 2950).
     * 2800 since 2026-11-04: the near shot came down 150 with the inertia wheel, and a
     * near target of 2750 would never reach 2950. The near shot was 2800 from 2026-11-05;
     * both came down 30 to 2770 together, then 35 more to 2735, then 100 more to 2635 with
     * the pollen curve (near shot 2660), then 25 more to 2610 with the curve (near shot
     * 2635), so a near target is never below this floor. Keep this at or below launchNearRpm.
     */
    public double autoLaunchMinRpm = 2610;
    /**
     * A LAUNCH_WHEN_TAG_SEEN step still waiting for one of our hive's tags this many seconds
     * after START launches anyway, facing the way it is. AUTO is 30 seconds (Competition
     * Manual: "a 30-second AUTO period"), and a robot should never end it holding its balls.
     */
    public double autoLaunchAnywayAtSeconds = 26;
    /** How long an auto lasts, in seconds (Competition Manual: "a 30-second AUTO period"). */
    public double autoLengthSeconds = 30;
    /**
     * A WAIT_UNTIL_SECONDS_LEFT step holds still until this many seconds of the auto are left.
     * 7 (was 10, then 5): enough for the short trip from home to launch spot 3, one launch and
     * the trip back home, after a partner has had their turn.
     */
    public double autoWaitUntilSecondsLeft = 7;
    /**
     * Autos: once the wait at home is up (WAIT_UNTIL_SECONDS_LEFT), the robot drives this many
     * inches further toward the human player, so the intake reaches the balls. Along the way
     * it faces (toward the x = 0 wall), so it is taken off home's x.
     */
    public double autoHomeNudgeIn = 3;
    /**
     * A WAIT_FOR_GARDEN_SIDE_UP step (Auto H) waits for the partner to tip the hive back until
     * only this many seconds of the auto are left. Then it gives up. 8.5 (was 12, 8, then 9.5): wait longer for
     * the partner (coach, 2026-12-05). CHECK on the field that what follows still fits.
     */
    public double autoTipAgainSecondsLeft = 8.5;
    /**
     * A WAIT_FOR_FLOWER_SIDE_UP step (Auto F) gives up this many seconds after START, and F
     * goes through the hive to launch from the garden side instead. That trip is long: a
     * guess of about 20 s, so keep this small and CHECK it with a stopwatch.
     */
    public double autoFlowerSideWaitSeconds = 6;
    /** In an auto, how long the gates stay open at a LAUNCH step, in seconds. */
    public double autoLaunchSeconds = 2;
    /**
     * true: a LAUNCH, LAUNCH_NECTAR or LAUNCH_WHEN_TAG_SEEN step also ends early, before
     * autoLaunchSeconds, once every ball switch has read empty for autoEmptyClearSeconds (every
     * ball has cleared the transfer and launcher) and the gates have swung open. false: they
     * always run the full autoLaunchSeconds. With no ball switch in the configuration they
     * always run autoLaunchSeconds.
     */
    public boolean autoLaunchEndsWhenEmpty = true;
    /**
     * LAUNCH_NECTAR opens the nectar gate once the nectar launcher spins at least this fast,
     * in RPM, like autoLaunchMinRpm for pollen. 25 under nectarNearRpm (2810), so a near
     * target is never below it. CHECK on the robot.
     */
    public double autoNectarLaunchMinRpm = 2785;
    /**
     * LAUNCH_UNTIL_EMPTY ends once every ball switch has read empty this long, in seconds, so
     * a ball bouncing over a switch is not taken for "empty".
     */
    public double autoEmptyClearSeconds = 0.3;
    /**
     * LAUNCH_UNTIL_EMPTY never runs longer than this once the gates are open, in seconds, so
     * a stuck switch cannot hold the auto. With no ball switch in the configuration it runs
     * autoLaunchSeconds instead.
     */
    public double autoLaunchUntilEmptyMaxSeconds = 4;
    /**
     * A CHECK_TIPPED step holds still and looks at the hive for at most this long, in seconds
     * (docs/decisions/0057). A tipped tag seen sooner ends the look straight away. A guess:
     * CHECK on the field how long the camera needs to find the tags after a stop. 1.25 (was 1):
     * the robot is quick, so the basket can be slow to tip (coach, 2026-12-02).
     */
    public double autoTipLookSeconds = 1.25;
    /**
     * A WAIT_FOR_FLOWER_SIDE_UP asks "did it tip?" this often, in seconds (coach, 2026-12-08:
     * every loop made the looks error prone, back to 0.1).
     */
    public double autoTipPollSeconds = 0.1;
    /**
     * A WAIT_FOR_TIP step watches the hive this long for either side to come up, in seconds,
     * looking every autoTipPollSeconds. It ends the moment a side is seen up.
     */
    public double autoTipWaitSeconds = 3;
    /**
     * Autos: true = a LOOK_BEFORE_GARDEN_LAUNCH or LOOK_BEFORE_FLOWER_LAUNCH step looks at the
     * hive and skips the launch after it when the camera sees the OTHER side up. false = those
     * steps do nothing and every launch runs.
     */
    public boolean autoLaunchLooks = true;
    /**
     * How long a LOOK_BEFORE_..._LAUNCH step looks, at most, in seconds. It ends at once when
     * the side we want is seen up. Nothing of ours in view by then: launch anyway.
     */
    public double autoLaunchLookSeconds = 0.5;
    /**
     * Autos: true = a WAIT_FOR_FED_FLOWER_SIDE_UP step leaves home as soon as the robot holds
     * balls and the flower side is up. false = it always waits for autoWaitUntilSecondsLeft
     * (so a partner goes first).
     */
    public boolean autoFedLaunchEarly = true;
    /** WAIT_FOR_FED_FLOWER_SIDE_UP: this many balls on the switches count as "fed". */
    public int autoFedBallCount = 1;
    /**
     * WAIT_FOR_FED_FLOWER_SIDE_UP: the balls have to be there this long, in seconds, before
     * the robot leaves, so the human player can finish feeding.
     */
    public double autoFedSettleSeconds = 1.0;
    /** The same for WAIT_FOR_GARDEN_SIDE_UP, Auto H's wait for the second tip. */
    public double autoGardenTipPollSeconds = 0.05;
    /**
     * WAIT_FOR_GARDEN_SIDE_UP waits for the partner's SECOND tip: first the hive must be seen
     * tipped away (flower side up), then garden side up counts. false: garden side up counts
     * at once, even if the hive never moved (coach, 2026-12-08).
     */
    public boolean autoGardenWaitNeedsTipAway = true;
    /**
     * CHECK_TIPPED: true = the tag's roll must be in the "up" window below too, since the
     * hive's tags can be seen before the basket tips. false = any tag of ours counts as
     * tipped.
     */
    public boolean autoTippedNeedsTilt = true;
    // How CHECK_TIPPED reads a cell from its tag's roll in the Limelight. Measured by the
    // coach on 2026-11-24, close and at an angle, coming off the flower by the garden:
    //
    //     cell UP:    roll -34        cell DOWN (its underside): roll 25
    //
    // Each window is 20 degrees either side of its reading. Between them (-14 to 5) is the
    // buffer: a roll in there answers nothing, so a shaky reading never picks a side.
    //
    //     -54 ..... -34 ..... -14      5 ..... 25 ..... 45
    //     [         UP          ]      [      DOWN       ]
    //
    // The numbers are from that one spot. CHECK them again from any other spot an auto does
    // a CHECK_TIPPED from: the roll changes with where the robot stands.
    /**
     * Which of the tag's angles CHECK_TIPPED reads: true = roll (measured), false = pitch.
     * Only the autos use this. TeleOp's always-track has its own (tagTiltFromRoll).
     */
    public boolean autoTipFromRoll = true;
    /** The cell is UP while that angle is from this... (the reading, -34, less 20) */
    public double autoTagUpMinDeg = -54;
    /** ...to this (-34 plus 20). */
    public double autoTagUpMaxDeg = -14;
    /** The cell is DOWN while that angle is from this... (the reading, 25, less 20) */
    public double autoTagDownMinDeg = 5;
    /** ...to this (25 plus 20). */
    public double autoTagDownMaxDeg = 45;
    /**
     * The tags on the hive cells at the GARDEN side, as {lowest id, highest id}, one pair per
     * alliance. CHECK_TIPPED uses them to tell which cell tipped (IF_GARDEN_SIDE_UP).
     * Coach, 2026-11-25: blue's garden side is 42-45, red's is 34-37. (The first guess, 30-33
     * and 38-41, was the wrong way round.)
     */
    public int[][] gardenSideTags = {{34, 37}, {42, 45}};
    /** The tags on the hive cells at the FLOWER side (IF_FLOWER_SIDE_UP): red 30-33, blue 38-41. */
    public int[][] flowerSideTags = {{30, 33}, {38, 41}};
    /**
     * CHECK_TIPPED: true (today) = a tag in the DOWN window is the underside of a cell that is
     * down, and that means the OTHER side's cell is up (coach, 2026-11-24). So garden side
     * down gives IF_FLOWER_SIDE_UP, and the other way round. false = only a tag in the UP
     * window counts.
     */
    public boolean autoDownMeansOtherSideUp = true;
    // The FLOWER step (docs/decisions/0042): from the spot it was recorded at, the robot backs
    // up, swings the extractor out, works the flower with short strokes forward and back,
    // and swings the extractor in, with the intake running the whole time. Every move is
    // along the way the robot faces. Today: back 7, settle, out, forward 9, hold 1 s,
    // back 9, in. The robot ends 7 inches behind the recorded spot, and is 2 inches PAST it
    // at the flower (coach, 2026-11-25: tried back 3 / strokes of 3, then back 6, then back 7
    // with strokes of 9 again).
    // The intake runs from the first back-up until the arm has finished swinging out, then
    // goes back to what the auto does between steps. History: back 9 (coach, 2026-11-03: 6 was too close for the long
    // arm, and it went out before the robot had stopped). Then the extractor was cut about
    // 3 inches shorter, so the whole step moved 3 inches forward: back 9 became back 6. The
    // short arm's tip ends up where the long arm's did, both at arm-out and at the flower.
    // Then back 7 with strokes of 9: one more inch of clearance for the arm to swing out,
    // and the same reach into the flower as back 6 with strokes of 8.
    /** How far the robot backs up from the recorded spot before the extractor goes out, in inches. */
    public double autoFlowerBackIn = 7;
    /**
     * After the back-up, the robot holds the backed-up spot this long, in seconds, so it has
     * stopped before the arm swings out.
     */
    public double autoFlowerSettleSeconds = 0.3;
    /**
     * How long one stroke forward or back is, in inches. 8: one inch further into the flower
     * than the first 7 (coach, 2026-11-03). 9: matches the extra inch of back-up, so the
     * robot still reaches 2 inches past the recorded spot and ends autoFlowerBackIn behind it.
     * 9 again since 2026-11-25: with back 7 the robot reaches 2 inches past the recorded spot.
     */
    public double autoFlowerStrokeIn = 9;
    /** At the end of each forward stroke the robot holds still this long, in seconds, to extract. */
    public double autoFlowerDwellSeconds = 1;
    /**
     * How long a FLOWER_DWELL step holds the robot still before the next step, in seconds. Not
     * the same as autoFlowerDwellSeconds above, which is the hold inside a whole FLOWER step.
     */
    public double autoFlowerDwellStepSeconds = 0.5;
    /** How long the intake runs on the garden flower, after the push into it, in seconds (was 0.5). */
    public double autoGardenFlowerDwellSeconds = 1.0;
    /** How long Gold waits at home left for the human player's balls, in seconds (was 0.5). */
    public double autoHumanPlayerDwellSeconds = 1.5;
    /**
     * Autos: launch spots in opMode/LaunchSpots get their fixed speeds there instead of the
     * camera's, which reads the distance while the robot is still rolling in (2026-12-08).
     */
    public boolean autoFixedRpm = true;
    /**
     * Autos: true lets the camera's distance set the launcher speed away from the
     * LaunchSpots spots. false (2026-12-08): it never does; a launch off every spot uses
     * pollenLauncherRpm / nectarLauncherRpm. LOG_RPM still writes down what the camera asks.
     */
    public boolean autoCameraRpm = false;
    /** How near a LaunchSpots spot the robot must be, in inches, for its speeds. */
    public double autoFixedRpmRadiusIn = 3;
    /** How long a LOG_RPM step holds still before it writes the speeds down, in seconds. */
    public double autoLogRpmWaitSeconds = 2;
    /**
     * How many forward-and-back pairs of strokes. 1 = forward, hold, back (coach, 2026-11-03:
     * the second pass was dropped). 2 = do it twice.
     */
    public int autoFlowerPasses = 1;
    /**
     * true: a FLOWER step that ends with no more balls on the switches than it started with
     * tries once more: autoFlowerRetryBackIn further back, the arm autoFlowerRetryArmLessDeg
     * less far out (coach, 2026-12-07). Needs the ball switches.
     */
    public boolean autoFlowerRetry = true;
    /** A FLOWER retry starts this many inches further back than the first try. */
    public double autoFlowerRetryBackIn = 1;
    /** A FLOWER retry swings the arm out this many degrees less than flowerExtractorOpen. */
    public double autoFlowerRetryArmLessDeg = 2;
    /**
     * How long the extractor arm takes to swing out or in, in seconds. The robot holds still
     * meanwhile, and the first forward stroke only starts once the arm is out.
     */
    public double autoExtractorSeconds = 0.5;
    /**
     * In an auto, the most time the robot spends turning to face a tag before it launches
     * anyway, in seconds. A guess: CHECK on the robot.
     */
    public double autoAimSeconds = 0.5;
    /**
     * Autos: true = LAUNCH, LAUNCH_NECTAR and LAUNCH_UNTIL_EMPTY also turn to the hive when
     * the camera sees one of our tags as the launch starts (at most autoAimSeconds). No tag
     * in view: they launch at once, facing the way the path ended. Off (coach, 2026-12-08):
     * autos launch facing the heading the auto drove to; the turn aim would have made is
     * written to AimLog.csv instead, to set those headings from.
     */
    public boolean autoLaunchesCorrectAim = false;
    /**
     * Autos: true = LAUNCH_WHEN_TAG_SEEN turns to the hive once it sees a tag. false (coach,
     * 2026-12-08): it still waits for the tag, then launches facing the way it is.
     */
    public boolean autoTagLaunchAims = false;
    /**
     * Autos: every launch is first turned this many degrees to the RIGHT of the heading the
     * auto drove to (negative = left), to favor the pollen launcher while the robot holds only
     * pollen (coach, 2026-12-09). A DEAD_HEADING step turns it off for the rest of the auto,
     * for the launches after nectar is picked up. 0 = off.
     */
    public double autoPollenAimDeg = 4;

    // Speed control gains. Tune on the robot: kF first, then kP, then kI (see 0009).
    /** Feed forward: power per RPM of target. Does most of the work. 0.000242 x 2475 = 0.60. */
    public double launcherKF = 0.0002;
    /** Proportional: extra power per RPM the wheel is too slow. */
    public double launcherKP = 0.0025;
    /**
     * Integral: extra power for being too slow for a long time. Starts at 0: Decode's was
     * 0.0001, but FTCLib capped it so hard it never added more than 0.0001 power. Raise it
     * only if the wheel settles a little below the target and stays there.
     */
    public double launcherKI = 0;

    // ---- Vision: AprilTags and aim assist (docs/decisions/0011) ----------------------------
    // The Bot looks for a Limelight first, then a webcam. With neither, aim assist is off
    // and everything else still works.

    /** The Limelight 3A, if the robot has one. Configure it as a "Limelight 3A". */
    public String cfgLimelight = "limelight";
    /** The USB webcam, if the robot has one instead. Configure it as a "Webcam". */
    public String cfgWebcam = "Webcam 1";
    /** How many times a second the Limelight is asked for a new result. */
    public int limelightPollRateHz = 100;
    /** Which of the Limelight's pipelines (0 to 9) is set up for AprilTags. */
    public int limelightAprilTagPipeline = 0;
    /** A tag last seen longer ago than this is treated as gone. Keeps the robot from chasing a ghost. */
    public double visionMaxAgeMs = 250;
    /**
     * Tags that belong together, as {lowest id, highest id}: this season, the four tags on
     * each hive. An auto aims at the middle of the group the nearest tag is in.
     */
    public int[][] tagGroups = {{30, 33}, {34, 37}, {38, 41}, {42, 45}};
    /**
     * Our hive's tags, lowest and highest id, when we are red. Competition Manual section 9.9:
     * 30-33 and 34-37 are on the red cells. Aim assist and the autos ignore every other tag.
     */
    public int[] redHiveTags = {30, 37};
    /** Our hive's tags when we are blue. Manual section 9.9: 38-41 and 42-45, the blue cells. */
    public int[] blueHiveTags = {38, 45};
    /** Any tag at all: used while the alliance is UNKNOWN, or with visionAnyTag on. */
    public int[] anyTag = {0, 1000};
    /**
     * PRACTICE ONLY. true: every AprilTag counts, not just our hive's. For practice with old
     * tags (last season's 20 to 24) or with no alliance magnet on the robot. NEVER true at an
     * event: aim assist would lock onto the other alliance's hive. The Driver Station warns
     * in capitals while it is on.
     */
    public boolean visionAnyTag = false;

    // Aim assist: hold the right bumper and the robot turns to face the middle of our hive.
    /**
     * Turn power per degree the tag is off center. 0.02 x 20 degrees = 0.4 power.
     * CHECK ON THE ROBOT: if the robot turns away from the tag, make this negative.
     */
    public double aimKP = 0.02;
    /** Aim assist never turns harder than this, either way. */
    public double aimMaxRotate = 0.6;
    /**
     * Within this many degrees of the aim spot, aim assist stops turning. Stops the wobble.
     * 0.5 (was 1.0): the launcher offset below is only about 1 degree, so a 1-degree window
     * could swallow it.
     */
    public double aimDoneDegrees = 0.5;

    // Where the hive's middle should sit in the camera once aimed is TWO parts added together
    // (LaunchChoice.AimAtDeg):
    //
    //   1. Launcher offset: each launcher is launcherSideOffsetIn (2 in) to one side of the
    //      camera, pointing the same way, so a shot lands 2 in to that side of where the
    //      camera points. To fix that, the hive should sit toward the launcher's side by
    //      atan(2 / range): 1.04 deg at 110 in, 0.79 deg at 145 in. Pollen one way, nectar the
    //      other. It never flips with the side the robot stands on. The camera's 45-degree
    //      tilt cancels out of this, and so do its height and how far back it sits.
    //   2. Side offset (aimHiveBearingDeg): depends on which side of the hive the robot
    //      stands, the same for both launchers. Probably the hive's opening sitting deeper than
    //      its tags, so it looks shifted when seen from an angle. Tune on the field.
    //
    //     today, robot LEFT of the hive:  pollen +1.0 + 1.0 = +2.0   nectar -1.0 + 1.0 = 0.0
    //     straight in front:              pollen +1.0               nectar -1.0
    //     robot RIGHT of the hive:        pollen +1.0 - 1.0 =  0.0   nectar -1.0 - 1.0 = -2.0
    //
    // History: one fixed 1-degree turn right for pollen (2026-11-03); then 2 degrees flipping
    // with the side (2026-11-04), which also flipped the launcher offset on the right side,
    // the wrong way; split into the two parts above from the measured launcher spacing.

    /**
     * Side offset, in degrees, the same for both launchers (docs/decisions/0044). Standing
     * LEFT of the hive, the hive should sit this much further LEFT in the camera (the robot
     * turns further right); standing RIGHT, further RIGHT; near straight in front (within
     * aimSideCenterDeg), none. 1.0 is a starting point (was 2.0, when it also had to carry
     * the launcher offset): TUNE from each side at one distance.
     */
    public double aimHiveBearingDeg = 2.5;
    /**
     * Extra side offset that GROWS the farther to the side the robot stands, in degrees of aim
     * per degree around the hive, counted past aimSideCenterDeg. Left of the hive it turns
     * further right, right of the hive further left. 0.075 = 1.5 more degrees for every 20 degrees
     * around. 0 = off. A guess (coach, 2026-12-05): TUNE from far out on each side.
     */
    public double aimSideGrowPerDeg = 0.075;
    /** The most the growing part may add, in degrees, so a bad side reading can't swing the aim. */
    public double aimSideGrowMaxDeg = 3.0;
    /**
     * How far each launcher's center is to the side of the camera's center, in inches (both
     * measured at about 2). The launcher offset is atan(this / range). 0 turns it off.
     */
    public double launcherSideOffsetIn = 2.0;
    /** The launcher offset, in degrees, when the camera has no distance to the tag: about 120 in's worth. */
    public double launcherOffsetNoRangeDeg = 0.9;
    /**
     * true: the POLLEN launcher is LEFT of the camera (as the robot faces forward) and nectar
     * is right. CHECK ON THE ROBOT: if it is the other way round, set this false.
     */
    public boolean pollenLeftOfCamera = true;
    /**
     * Nectar only: once aimed, the robot turns this many degrees further LEFT, on top of the
     * two parts above. The nectar shots went a little right (coach, 2026-11-21: 1 degree).
     * Negative turns it further right instead. Pollen is not changed.
     */
    public double nectarAimLeftDeg = 1.0;
    /**
     * true: each of the operator's launch triggers also turns the robot to face the middle of
     * our hive's tags, offset for its launcher, while it is held, the way an auto aims before
     * LAUNCH_WHEN_TAG_SEEN (coach, 2026-11-02). false: the triggers only open the gates; the
     * bumpers still aim.
     */
    public boolean launchTriggerAims = true;
    /**
     * false (today): on the operator's gamepad the LEFT bumper and trigger run POLLEN and the
     * RIGHT ones run NECTAR. true: swapped, LEFT is nectar and RIGHT is pollen. Bumpers and
     * triggers swap together. "Pollen wins when both are pressed" follows the pollen side.
     * For a robot that has its launchers the other way round, or an operator who prefers it.
     * On the dashboard's Launcher group.
     */
    public boolean operatorSwapsLaunchers = false;
    /**
     * true (today): both launch buttons at once launch BOTH, together: both gates open and
     * the robot aims between the two launchers (bothAimOffsetDeg). false: pollen wins and
     * nectar waits for the pollen button to be let go, as before 2026-11-25. Same for the
     * bumpers' aim.
     */
    public boolean launchBothTogether = true;
    /**
     * Where the hive's middle should sit when BOTH launchers aim, on top of the middle of
     * the two launchers' own aims, in degrees, left positive. 0 to start: the launchers are
     * close together, so the middle of the two is close to right for each. TUNE on the field:
     * shoot both from a few distances, and if both miss the same way, nudge this. Positive
     * turns the robot further right (the hive sits further left in the camera).
     */
    public double bothAimOffsetDeg = 0;
    /**
     * true (today): pollen, nectar and both all aim the same way, between the two launchers
     * (what BOTH did already), so bothAimOffsetDeg nudges every aim. The team mostly launches
     * both together (coach, 2026-12-05). false: each launcher aims its own way. Speeds (RPM)
     * stay separate either way.
     */
    public boolean aimSameForBoth = true;
    /**
     * Within this many degrees of straight in front of the hive the robot counts as neither
     * left nor right, and aims at the hive's middle with no offset. Stops the aim jumping from
     * one side's offset to the other when the robot stands right in front. The Driver Station
     * shows "Robot stands" in degrees, with the Limelight's lines.
     */
    public double aimSideCenterDeg = 2.5;
    /**
     * CHECK ON THE ROBOT: stand LEFT of the hive (as the robot faces it) and the Driver
     * Station should say the robot stands to the LEFT. If it says right, set this true.
     */
    public boolean aimSideReversed = false;
    /**
     * true: a launch trigger only opens its gate while the camera is LOCKED on our hive for
     * that launcher: a tag of ours in view and the hive's middle within aimDoneDegrees of its
     * aim. Pulled with no tag, the gate stays shut and the operator's gamepad buzzes, so a
     * wild launch is caught (coach, 2026-11-03). There is no override button: turn this off
     * if the camera has died. false: the triggers launch whatever the camera sees.
     * OFF since 2026-11-03 at the coach's request; tick it on the dashboard's Launcher group
     * to try it again.
     */
    public boolean launchNeedsLock = false;
    /**
     * true: at INIT the pollen and nectar launch gates are sent to closed once, so a gate left
     * open by the last OpMode or by hand is reset before the match. false: they don't move
     * until START (docs/decisions/0020, as before), so close them by hand.
     */
    public boolean launchGatesCloseAtInit = true;
    /** How long the operator's gamepad buzzes when a trigger is pulled with no lock, in milliseconds. */
    public int launchNoLockRumbleMs = 300;

    // Arc around the hive (docs/decisions/0039): while aiming, D-pad left / right slide the
    // robot sideways. Aim keeps the nose on the hive, and a little drive keeps the distance
    // the arc started at, so the robot circles the hive instead of sliding away from it.
    // Without the aim button the D-pad does nothing.
    /**
     * true: D-pad left / right while aiming arcs around the hive. false: the D-pad does
     * nothing while aiming; aim still turns the nose to the hive. Tick it on the dashboard's
     * Drive group to try it again.
     */
    public boolean aimArc = false;
    /** How hard the robot strafes while arcing. 0.4 is a brisk walk. */
    public double arcStrafePower = 0.4;
    /**
     * Drive power per inch the robot has drifted from the distance the arc started at.
     * 0.02 x 10 inches = 0.2 power. Too far: drives in. Too near: backs off.
     */
    public double arcRangeKP = 0.02;
    /** The distance correction never drives harder than this, either way. */
    public double arcMaxDrive = 0.4;

    // Hold position while launching: while the driver holds the launch trigger, the robot
    // remembers where it is and pushes back to that spot if it gets bumped. Aim (and the
    // wiggle) still own the heading; this only holds x and y. Needs the Pinpoint: with the
    // Control Hub IMU there is no position, and nothing is held. An experiment: CHECK every
    // number with the wheels off the ground first, then on the field with a gentle shove.
    /** true: the launch trigger holds the robot on its spot. Tick it on the dashboard's Drive group. */
    public boolean launchHoldsPosition = true;
    /** Push power per inch off the spot. 0.05 x 4 inches = 0.2 power. */
    public double launchHoldKP = 0.05;
    /** The push never goes harder than this, either way. */
    public double launchHoldMaxPower = 0.4;
    /** This close to the spot counts as on it, so the robot doesn't buzz back and forth. Inches. */
    public double launchHoldDoneIn = 0.5;
    /**
     * Pushed farther than this, the hold gives up until the trigger is let go. A safety net:
     * a pod plugged in backward would make the hold push the wrong way. Inches.
     */
    public double launchHoldGiveUpIn = 18;
    /** A drive or strafe stick past this means the driver is moving on purpose: no hold, and a new spot once let go. */
    public double launchHoldStickDeadband = 0.1;

    // Launch wiggle (docs/decisions/0045): while launchWiggle is on and the driver holds the
    // launch trigger, the robot swings wiggleDeg left, then right, a side per ball, so balls
    // that leave one after another don't run into each other. It starts once aim has settled
    // (or no tag is in view). The heading comes from the IMU (Pinpoint), not the camera. An
    // experiment (coach, 2026-11-04): CHECK every number.
    /**
     * false: launches don't wiggle at START. Square on gamepad 1 turns it on and off during
     * a match (one rumble on, two off). It was on at START from 2026-11-05 until turned off.
     */
    public boolean launchWiggle = false;
    /** How far either side of where the wiggle started, in degrees. */
    public double wiggleDeg = 1.5;
    /**
     * How long each side lasts, in seconds. The coach measured a ball every 10 frames of a
     * 60 fps video: 10 / 60 = 0.167 s, so each ball leaves on the other side from the last.
     */
    public double wiggleSwitchSeconds = 10.0 / 60.0;
    /** Turn power per degree off the wiggle's side. 0.1 x 2 degrees = 0.2 power. */
    public double wiggleKP = 0.1;
    /** The wiggle never turns harder than this, either way. */
    public double wiggleMaxRotate = 0.3;

    // ---- Alliance (docs/decisions/0021) ---------------------------------------------------
    // A REV Magnetic Limit Switch on the robot. A magnet near it means RED. No magnet, or no
    // sensor at all, means BLUE. Read over and over during INIT, so the drive team can move
    // the magnet and watch the LED strip change color. Fixed at START.

    /** The alliance sensor. Configure it as a "REV Touch Sensor" (the magnetic switch is one). */
    public String cfgAllianceSensor = "allianceMagnet";
    /**
     * UNKNOWN: read the alliance sensor (normal). RED or BLUE: skip the sensor and use this.
     * Only the backup autos ("Auto: ... Red", "Auto: ... Blue") set it.
     */
    public Alliance allianceOverride = Alliance.UNKNOWN;

    /** Our hive's tags for this alliance: red or blue, or any tag while UNKNOWN or in practice. */
    public int[] HiveTags(Alliance alliance) {
        if (visionAnyTag) {
            return anyTag;
        }
        if (alliance == Alliance.RED) {
            return redHiveTags;
        }
        if (alliance == Alliance.BLUE) {
            return blueHiveTags;
        }
        return anyTag;
    }

    // ---- Indicator light (docs/decisions/0015) ---------------------------------------------
    // A goBILDA RGB indicator light on a servo port. Each color is a servo position, from
    // goBILDA's table: 0 off, 0.28 red, 0.333 orange, 0.388 yellow, 0.5 green, 0.611 blue,
    // 0.722 violet, 1 white.

    /** The light. Configure it as a "Servo" on the servo port it is plugged into. */
    public String cfgIndicator = "led";
    /** Three or more of our tags in view. */
    public double indicatorGreen = 0.5;
    /** Two of our tags in view. One of our tags in view blinks this color. */
    public double indicatorBlue = 0.611;
    /**
     * No tag of ours in view. Blinks this color when the only tags in view are the other
     * alliance's: the camera works, so check the alliance magnet.
     */
    public double indicatorRed = 0.280;
    /** An auto is at a LAUNCH step. Blinks this color. */
    public double indicatorYellow = 0.388;
    /** An auto is waiting to see a tag before it launches. Blinks this color. */
    public double indicatorOrange = 0.333;
    /** The light off: before START, and the dark half of a blink. */
    public double indicatorOff = 0;
    /** When the light blinks: this long on, this long off, in milliseconds. */
    public double indicatorBlinkMs = 300;

    // ---- Headlight -------------------------------------------------------------------------
    // A light on a servo port that lights up the field so the Limelight sees tags better.
    // It turns on at INIT and stays on.

    /** The headlight. Configure it as a "Servo" on the servo port it is plugged into. */
    public String cfgHeadlight = "headlight";
    /** The servo position that turns the headlight on. 1 is full brightness. */
    public double headlightOn = 1;

    // ---- LED strip: goBILDA Prism RGB LED driver, over I2C (docs/decisions/0017) ---------

    /** The Prism driver: type "goBILDA Prism LED Driver" on an I2C port the Pinpoint is not on. */
    public String cfgStrip = "strip";
    /**
     * How many LEDs are on the strip. One 200 mm Prism strip has 12. Chained strips add up.
     * 36 = LEDs 0 to 35, for the underglow below. CHECK it matches the strip.
     */
    public int stripLedCount = 36;
    // Every LED range below is a FIRST and a LAST LED, counted from 0, and both are lit.
    // "0 to 35" means LED 0, LED 35, and every LED between (36 LEDs).
    /**
     * Underglow: these LEDs show the alliance color from INIT to the end of the match,
     * whenever no pollen is sensed. The WHOLE strip, 0 to 35. History: 12 to 35 (coach,
     * 2026-10-31), then 0 to 23 (indexed with the ROYGBIV strip test), which left 24 to 35
     * dark with no pollen. Pollen yellow still takes over the whole strip.
     */
    public int underglowFirstLed = 0;
    public int underglowLastLed = 35;
    /**
     * How the Prism counts the end of a run. false (since the INIT snake): the stop IS the
     * last LED, both lit, so "0 to 35" is sent as start 0, stop 35. true: one past the last,
     * stop 36 (our first reading of the guide). With true the snake's one pollen LED lit two
     * LEDs on the robot, so the Prism counts the stop LED as lit; the whole-strip runs hid it,
     * since LED 36 isn't there. CHECK with Test: Light Strip: each color should cover 6 LEDs.
     * 5 there = set this back to true.
     */
    public boolean prismStopIsOnePastLast = false;
    /** Strip brightness, 0 to 100. Start low; 100 is very bright and warm. */
    public int stripBrightness = 50;
    // Snake during INIT: just for fun, nobody plays it. The snake is the alliance color, so
    // the drive team can still check the alliance before START. It slides along the
    // underglow LEDs; a yellow pollen LED appears somewhere, and each time the snake eats it
    // the snake grows one LED longer. Once it fills the strip it starts over short. At START
    // every layer is cleared and the strip goes back to the normal underglow and pollen.
    /** true: play snake on the strip during INIT. false: the plain alliance underglow. */
    public boolean stripInitSnake = true;
    /** How long between snake steps, in seconds. Smaller is faster. */
    public double snakeStepSeconds = 0.15;
    /** How many LEDs long the snake is at the start, and after it fills the strip. */
    public int snakeStartLength = 3;

    // ---- Pollen sensor (docs/decisions/0026, changed by 0033, 0034, 0035) ------------------
    // While pollen is detected, every layer of the strip is cleared and the LEDs below turn
    // yellow, and the operator's gamepad rumbles once. The holes in a ball make the switch
    // open and close as the ball turns, so "detected" is held on for a moment after each
    // press, and only goes off once the switch has stayed open that long. Then every layer is
    // cleared again and the alliance underglow comes back.

    /**
     * The pollen switch behind the LED strip and rumble. It is the old "pollenSensor", now
     * renamed pollenSensor4, so the ball switches (BallSensors) read the same switch.
     * Configure it as a "REV Touch Sensor" on a digital port.
     */
    public String cfgPollenSensor = "pollenSensor4";
    /** The ball switches: this name plus 1..ballSensorCount (pollenSensor1, ...). See BallSensors. */
    public String cfgPollenSensors = "pollenSensor";
    public String cfgNectarSensors = "nectorSensor";
    /** How many switches of each kind to look for. */
    public int ballSensorCount = 4;
    /** true: a ball reads OPEN (not pressed) on the ball switches. false: a ball presses it. CHECK with Test: Pollen and Nectar Sensors. */
    public boolean ballSensorsInverted = false;
    /**
     * true: switch number 1 (pollenSensor1 and nectorSensor1) is a laser distance sensor, not a
     * break beam like #2 and #3, so it reads the other way round. It is flipped on top of
     * ballSensorsInverted.
     */
    public boolean ballSensor1Reversed = true;
    /** Same as ballSensor1Reversed, for switch number 4 (also a laser distance sensor). */
    public boolean ballSensor4Reversed = true;
    // FULLNESS: when the pollen and nectar switches together see this many balls, the robot is
    // full. Both gamepads rumble once, and the headlight and the LED strip flash yellow for as
    // long as it stays full.
    /** How many balls (pollen and nectar switches added together) make the robot full. */
    public int fullBallCount = 4;
    /** How long both gamepads rumble when the robot becomes full, in milliseconds. 0 turns it off. */
    public int fullRumbleMs = 500;
    /** How long the indicator light and the strip stay on, and then off, in each flash, in milliseconds. */
    public double fullFlashMs = 250;
    /** How many times the indicator light flashes yellow as the robot becomes full, then it goes back to showing tags. */
    public int fullIndicatorFlashes = 3;
    /**
     * true: the switch reads "pressed" when there is NO pollen, and lets go when a ball
     * arrives, so the reading is flipped here. That is how it is wired today (coach,
     * 2026-11-02). false: pressed means pollen. If the strip is yellow with the intake empty,
     * flip this.
     */
    public boolean pollenSensorInverted = true;
    /**
     * The operator's gamepad rumbles this long, in milliseconds, the moment pollen is first
     * detected, so they know a ball is in without looking at the strip. 0 = no rumble.
     */
    public int pollenRumbleMs = 300;
    /**
     * How long the yellow stays on after the switch last read pressed, in milliseconds. 500
     * = half a second (coach, 2026-11-02). The holes in a ball pass the switch faster than
     * that, so a ball reads as one steady "detected"; an empty intake goes dark half a
     * second after the last ball leaves.
     */
    public double pollenHoldMs = 500;
    /**
     * The yellow LEDs: the WHOLE strip for now (coach, 2026-11-02), LED 0 to the last one,
     * both lit. Before 0033 it was two small groups, 0-3 and 6-9.
     */
    public int pollenLedsFirst = 0;
    public int pollenLedsLast = 35;

    // ---- Safe Mode: LOCKED (docs/decisions/0004 and 0007) --------------------------------
    // Safe Mode protects the people standing next to the robot, so these three are not
    // per-OpMode settings. "static final" means: one value, shared by every OpMode, that
    // can't be changed while the program runs. Writing
    // "properties.safeModeMaxPower = 1;" in an OpMode will not compile.
    //
    // The key is checked once at INIT. "Remove Before Flight": key in = Safe Mode, key
    // removed = full speed.
    // NOW (bench testing): the touch sensor "liftHomeSwitch". Pressed = pretend the key is
    //   removed (full speed). Not pressed = key in (Safe Mode).
    // LATER (the real key): REV Magnetic Limit Switch. Change the name below to the magnetic
    //   switch's name, and change keyPressedMeansKeyIn to true.

    /**
     * TEMPORARY, 2026-10-17: Safe Mode is switched OFF while Pedro's Foresight numbers are
     * tested at the speed they were measured at. The robot runs at full speed, key or no
     * key, and the Driver Station says so in capitals. Set this back to true when the
     * autos are proven (docs/decisions/0014).
     */
    public boolean safeModeEnabled = false;
    /** Fastest any drive motor may go in Safe Mode. 0.25 is one quarter of full power. */
    public static final double safeModeMaxPower = 0.25;
    /** The key sensor. Configure it as a "REV Touch Sensor" (the magnetic switch too). */
    public static final String cfgSafeModeKey = "liftHomeSwitch";
    /**
     * true: the sensor reads "pressed" when the key is IN (magnetic switch, magnet near).
     * false: "pressed" means the key is REMOVED (touch sensor stand-in for testing).
     */
    public static final boolean keyPressedMeansKeyIn = false;

    // ---- Competition: LOCKED (docs/decisions/0022) --------------------------------------
    // Competition Manual rule R704.D: during a match, only the Driver Station app may stream
    // telemetry. "Third party plugins and tools such as FTC Dashboard ... are prohibited."

    /**
     * true at an event. The Bot then sends nothing to FTC Dashboard, offers no live tuning,
     * the webcam does not stream to it, and the Limelight web page relay does not start.
     * The Driver Station warns until the dashboard is also switched off in the Robot
     * Controller app's menu (Disable Dashboard). false at practice.
     *
     * <p>Set by the build (docs/decisions/0053): a match build (matchBuild=true) is always
     * competition mode, the normal build never is. Nothing to edit here.
     */
    public static final boolean competitionMode = BuildConfig.MATCH_BUILD;

    /**
     * A match build (docs/decisions/0053) turns off everything for testing that costs loop
     * time or isn't for matches, whatever an OpMode or this file says: the test log and
     * test telemetry, shot marks, launcher-only telemetry, coasting wheels and "every tag
     * counts". The Bot calls this once, before building anything. quietTelemetry is left as
     * set: a full screen or the fastest loop is the coach's choice.
     *
     * @param matchBuild {@code BuildConfig.MATCH_BUILD}; false does nothing
     */
    public void ApplyMatchBuild(boolean matchBuild) {
        if (!matchBuild) {
            return;
        }
        testLog = false;
        testTelemetry = false;
        tuningMarks = false;
        launcherOnlyTelemetry = false;
        stickTelemetry = false;
        driveCoastWhenIdle = false;
        visionAnyTag = false;
    }
}

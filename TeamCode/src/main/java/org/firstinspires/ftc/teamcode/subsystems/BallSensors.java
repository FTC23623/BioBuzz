package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.bot.BotProperties;
import org.firstinspires.ftc.teamcode.objects.HydraOpMode;
import org.firstinspires.ftc.teamcode.objects.Subsystem;
import org.firstinspires.ftc.teamcode.types.TelemetryGroup;

/**
 * The robot's ball switches: {@code pollenSensor1}..{@code pollenSensor4} and
 * {@code nectorSensor1}..{@code nectorSensor4} (REV Touch Sensors). Together they say whether
 * any ball is left in the robot, so an auto's LAUNCH_UNTIL_EMPTY can keep the launcher
 * running until the last one is gone (docs/decisions/0058).
 *
 * <p>Check the wiring with Test: Pollen and Nectar Sensors. {@code ballSensorsInverted}
 * flips every switch if a ball reads OPEN there. {@code ballSensor1Reversed} flips
 * number 1 and {@code ballSensor4Reversed} flips number 4 of each kind again: those are laser
 * distance sensors, and 2 and 3 are break beams.
 *
 * <p>Fullness: with {@code fullBallCount} (4) or more balls on the switches together, the
 * robot is full. Both gamepads rumble once as it fills, and {@link #FlashOn()} blinks while it
 * stays full, for the indicator light and the LED strip to follow.
 *
 * <p>A switch missing from the robot configuration is ignored. If none are found,
 * {@link #AnyFound()} is false and nothing waits on them.
 */
public class BallSensors implements Subsystem {
    private final HydraOpMode mOp;
    private final BotProperties mProperties;
    private final TouchSensor[] mPollen;
    private final TouchSensor[] mNectar;
    /** Time since a ball was last seen on any switch. */
    private final ElapsedTime mSinceBall = new ElapsedTime();
    /** Time since the robot became full, so the flash can count its blinks from zero. */
    private final ElapsedTime mFullFor = new ElapsedTime();
    /** What IsFull() said last loop, so the rumble happens once, as the robot fills. */
    private boolean mWasFull = false;

    public BallSensors(HydraOpMode op, BotProperties properties) {
        mOp = op;
        mProperties = properties;
        mPollen = Find(op, properties.cfgPollenSensors, properties.ballSensorCount);
        mNectar = Find(op, properties.cfgNectarSensors, properties.ballSensorCount);
    }

    private static TouchSensor[] Find(HydraOpMode op, String prefix, int count) {
        TouchSensor[] found = new TouchSensor[count];
        for (int i = 0; i < count; i++) {
            found[i] = op.mHardwareMap.tryGet(TouchSensor.class, prefix + (i + 1));
        }
        return found;
    }

    /** Is a ball on this switch? Pressed means a ball, unless the switches are inverted. */
    static boolean BallOn(boolean pressed, boolean inverted) {
        return pressed != inverted;
    }

    /**
     * How long the robot has had no ball on any switch, in seconds. 0 while a ball is seen,
     * and 0 when no switch is in the configuration (so nothing can say "empty").
     */
    static double EmptySeconds(boolean anyFound, boolean anyBall, double sinceBallSeconds) {
        if (!anyFound || anyBall) {
            return 0;
        }
        return sinceBallSeconds;
    }

    /** Are there enough balls to call the robot full? */
    static boolean Full(int balls, int needed) {
        return balls >= needed;
    }

    /**
     * Is a flash lit right now? It starts lit, then dark, and so on, each for {@code flashMs}.
     * 0 or less never goes dark.
     */
    static boolean FlashLit(double sinceFullMs, double flashMs) {
        if (flashMs <= 0) {
            return true;
        }
        return ((long) (sinceFullMs / flashMs)) % 2 == 0;
    }

    /** Is the flash still inside its first {@code flashes} blinks (each is lit, then dark)? */
    static boolean InFirstFlashes(double sinceFullMs, double flashMs, int flashes) {
        return flashMs > 0 && sinceFullMs < 2 * flashes * flashMs;
    }

    /** true when at least one ball switch is in the robot configuration. */
    public boolean AnyFound() {
        for (TouchSensor sensor : mPollen) {
            if (sensor != null) {
                return true;
            }
        }
        for (TouchSensor sensor : mNectar) {
            if (sensor != null) {
                return true;
            }
        }
        return false;
    }

    /** Is switch number {@code index + 1} flipped? Numbers 1 and 4 (lasers) flip again when reversed. */
    private boolean Inverted(int index) {
        boolean laserReversed = (index == 0 && mProperties.ballSensor1Reversed)
                || (index == 3 && mProperties.ballSensor4Reversed);
        return mProperties.ballSensorsInverted != laserReversed;
    }

    private int CountBalls(TouchSensor[] sensors) {
        int balls = 0;
        for (int i = 0; i < sensors.length; i++) {
            if (sensors[i] != null && BallOn(sensors[i].isPressed(), Inverted(i))) {
                balls = balls + 1;
            }
        }
        return balls;
    }

    /** How many pollen switches have a ball on them right now. */
    public int PollenSeen() {
        return CountBalls(mPollen);
    }

    /** How many nectar switches have a ball on them right now. */
    public int NectarSeen() {
        return CountBalls(mNectar);
    }

    /** How many switches have a ball on them right now. */
    public int BallsSeen() {
        return PollenSeen() + NectarSeen();
    }

    /** true while the switches together see {@code fullBallCount} or more balls. */
    public boolean IsFull() {
        return AnyFound() && Full(BallsSeen(), mProperties.fullBallCount);
    }

    /**
     * true while the robot is full AND this moment of the flash is lit. The headlight and the
     * strip follow this. false when not full.
     */
    public boolean FlashOn() {
        return IsFull() && FlashLit(mFullFor.milliseconds(), mProperties.fullFlashMs);
    }

    /**
     * true during the first {@code fullIndicatorFlashes} blinks after the robot became full.
     * The indicator light follows {@link #FlashOn()} only for these, then goes back to tags.
     */
    public boolean IndicatorFlashing() {
        return IsFull() && InFirstFlashes(mFullFor.milliseconds(), mProperties.fullFlashMs,
                mProperties.fullIndicatorFlashes);
    }

    /** Seconds with every switch empty, in a row. See {@link #EmptySeconds}. */
    public double EmptyForSeconds() {
        return EmptySeconds(AnyFound(), BallsSeen() > 0, mSinceBall.seconds());
    }

    /** One switch, for the Driver Station: "ball", "-" (empty) or "?" (not in the configuration). */
    private String Mark(TouchSensor sensor, int index) {
        if (sensor == null) {
            return "?";
        }
        return BallOn(sensor.isPressed(), Inverted(index)) ? "BALL" : "-";
    }

    private String Row(TouchSensor[] sensors) {
        StringBuilder row = new StringBuilder();
        for (int i = 0; i < sensors.length; i++) {
            row.append(i + 1).append(':').append(Mark(sensors[i], i)).append("  ");
        }
        return row.toString().trim();
    }

    /** Pollen and nectar switches on the Driver Station. */
    public void ShowStatus() {
        if (!AnyFound()) {
            mOp.mTelemetry.addLine("Ball sensors: none found (" + mProperties.cfgPollenSensors + "1.., "
                    + mProperties.cfgNectarSensors + "1..)");
            return;
        }
        mOp.mTelemetry.addData("Ball sensors, pollen", Row(mPollen));
        mOp.mTelemetry.addData("Ball sensors, nectar", Row(mNectar));
        // One number per line so the dashboard can graph each one.
        mOp.mTelemetry.addData("Pollen balls", "%d", PollenSeen());
        mOp.mTelemetry.addData("Nectar balls", "%d", NectarSeen());
        mOp.mTelemetry.addData("Robot full", "%s (%d of %d balls)", IsFull(), BallsSeen(),
                mProperties.fullBallCount);
    }

    @Override
    public boolean Init() {
        return true;
    }

    @Override
    public void HandleUserInput() {
    }

    @Override
    public void Process() {
        if (BallsSeen() > 0) {
            mSinceBall.reset();
        }
        boolean full = IsFull();
        if (full && !mWasFull) {
            mFullFor.reset();
            if (mProperties.fullRumbleMs > 0) {
                mOp.mDriverGamepad.rumble(mProperties.fullRumbleMs);
                mOp.mOperatorGamepad.rumble(mProperties.fullRumbleMs);
            }
        }
        mWasFull = full;
        if (mOp.Shows(TelemetryGroup.INTAKE)) {
            ShowStatus();
        }
    }
}

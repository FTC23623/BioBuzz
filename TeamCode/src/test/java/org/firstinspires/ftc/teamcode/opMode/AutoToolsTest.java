package org.firstinspires.ftc.teamcode.opMode;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import java.util.List;
import org.firstinspires.ftc.teamcode.bot.BotProperties;
import org.firstinspires.ftc.teamcode.objects.HydraOpMode;
import org.firstinspires.ftc.teamcode.types.TelemetryGroup;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

/** The auto speed-up steps (docs/decisions/0058): FLOWER_OUT / FLOWER_IN, LAUNCH_NECTAR, LAUNCH_UNTIL_EMPTY, step text, telemetry groups. */
@DisplayName("Auto tools")
class AutoToolsTest {
    private final BotProperties p = new BotProperties();

    @Test
    @DisplayName("every new step is a marker, and the launches are launches")
    void markers() {
        assertTrue(PedroAuto.IsMarker(PedroAuto.FLOWER_OUT));
        assertTrue(PedroAuto.IsMarker(PedroAuto.FLOWER_IN));
        assertTrue(PedroAuto.IsMarker(PedroAuto.FLOWER_DWELL));
        assertTrue(p.autoFlowerDwellStepSeconds > 0);   // tuned on the field, so only check it holds
        assertTrue(PedroAuto.IsMarker(PedroAuto.LAUNCH_NECTAR));
        assertTrue(PedroAuto.IsMarker(PedroAuto.LAUNCH_UNTIL_EMPTY));
        assertTrue(PedroAuto.IsLaunch(PedroAuto.LAUNCH_NECTAR));
        assertTrue(PedroAuto.IsLaunch(PedroAuto.LAUNCH_UNTIL_EMPTY));
        assertTrue(PedroAuto.IsPlainLaunch(PedroAuto.LAUNCH_NECTAR));
        assertFalse(PedroAuto.IsPlainLaunch(PedroAuto.LAUNCH_WHEN_TAG_SEEN));
        assertFalse(PedroAuto.IsLaunch(PedroAuto.FLOWER_OUT));
    }

    @Test
    @DisplayName("LAUNCH and LAUNCH_NECTAR end at autoLaunchSeconds, or early once every switch is empty")
    void plainLaunchTimes() {
        // Balls still on a switch: runs the full time.
        assertFalse(PedroAuto.LaunchDone(PedroAuto.LAUNCH_NECTAR, 1.9, 0, true, p));
        assertTrue(PedroAuto.LaunchDone(PedroAuto.LAUNCH_NECTAR, 2.0, 0, true, p));
        assertTrue(PedroAuto.LaunchDone(PedroAuto.LAUNCH, 2.0, 0, true, p));
        // Everything cleared, long enough, gates open: ends early.
        assertTrue(PedroAuto.LaunchDone(PedroAuto.LAUNCH, 1.0, p.autoEmptyClearSeconds, true, p));
        assertTrue(PedroAuto.LaunchDone(PedroAuto.LAUNCH_NECTAR, 1.0, p.autoEmptyClearSeconds, true, p));
        // Empty, but not for long enough, or the gates are not open yet.
        assertFalse(PedroAuto.LaunchDone(PedroAuto.LAUNCH, 1.0, p.autoEmptyClearSeconds - 0.01, true, p));
        assertFalse(PedroAuto.LaunchDone(PedroAuto.LAUNCH, 0.05, 99, true, p));
    }

    @Test
    @DisplayName("autoLaunchEndsWhenEmpty off: LAUNCH always runs autoLaunchSeconds")
    void plainLaunchEarlyEndOff() {
        p.autoLaunchEndsWhenEmpty = false;
        assertFalse(PedroAuto.LaunchDone(PedroAuto.LAUNCH, 1.0, 99, true, p));
        assertTrue(PedroAuto.LaunchDone(PedroAuto.LAUNCH, 2.0, 0, true, p));
        // LAUNCH_UNTIL_EMPTY is not affected.
        assertTrue(PedroAuto.LaunchDone(PedroAuto.LAUNCH_UNTIL_EMPTY, 1.0, 99, true, p));
    }

    @Test
    @DisplayName("LAUNCH with no ball switch found runs the full autoLaunchSeconds")
    void plainLaunchNoSensors() {
        assertFalse(PedroAuto.LaunchDone(PedroAuto.LAUNCH, 1.0, 99, false, p));
    }

    @Test
    @DisplayName("LAUNCH_UNTIL_EMPTY ends once empty long enough, after the gates are open, or at the max")
    void untilEmpty() {
        // Balls still on a switch (empty for 0 s): keeps going, up to the max.
        assertFalse(PedroAuto.LaunchDone(PedroAuto.LAUNCH_UNTIL_EMPTY, 3.0, 0, true, p));
        assertTrue(PedroAuto.LaunchDone(PedroAuto.LAUNCH_UNTIL_EMPTY, p.autoLaunchUntilEmptyMaxSeconds, 0, true, p));
        // Empty, but not for long enough.
        assertFalse(PedroAuto.LaunchDone(PedroAuto.LAUNCH_UNTIL_EMPTY, 1.0, p.autoEmptyClearSeconds - 0.01, true, p));
        assertTrue(PedroAuto.LaunchDone(PedroAuto.LAUNCH_UNTIL_EMPTY, 1.0, p.autoEmptyClearSeconds, true, p));
        // Empty from the start, but the gates have not swung open yet.
        assertFalse(PedroAuto.LaunchDone(PedroAuto.LAUNCH_UNTIL_EMPTY, 0.05, 5, true, p));
    }

    @Test
    @DisplayName("LAUNCH_UNTIL_EMPTY with no ball switch found runs autoLaunchSeconds, like LAUNCH")
    void untilEmptyNoSensors() {
        assertFalse(PedroAuto.LaunchDone(PedroAuto.LAUNCH_UNTIL_EMPTY, 1.9, 99, false, p));
        assertTrue(PedroAuto.LaunchDone(PedroAuto.LAUNCH_UNTIL_EMPTY, 2.0, 0, false, p));
    }

    @Test
    @DisplayName("the nectar launch speed floor sits below the nectar near shot")
    void nectarFloor() {
        assertTrue(p.autoNectarLaunchMinRpm <= p.nectarNearRpm);
    }

    @Test
    @DisplayName("FLOWER after FLOWER_OUT: the arm-out action takes no time; otherwise autoExtractorSeconds")
    void armAlreadyOut() {
        List<PedroAuto.FlowerAction> cold = PedroAuto.FlowerActions(new Pose(0, 0, 0), p, false);
        List<PedroAuto.FlowerAction> warm = PedroAuto.FlowerActions(new Pose(0, 0, 0), p, true);
        assertEquals(cold.size(), warm.size());
        assertEquals(p.autoExtractorSeconds, cold.get(2).seconds, 1e-9);
        assertEquals(PedroAuto.FlowerAction.ARM_OUT, warm.get(2).kind);
        assertEquals(0, warm.get(2).seconds, 1e-9);
        // The intake still runs up to the arm action, so nothing else changes.
        assertTrue(PedroAuto.FlowerIntakeOn(warm, 2));
        assertFalse(PedroAuto.FlowerIntakeOn(warm, 3));
    }

    @Test
    @DisplayName("step text: markers by name, a drive by where it goes and how far is left")
    void stepText() {
        assertEquals("FLOWER_OUT", PedroAuto.StepText(PedroAuto.FLOWER_OUT, null));
        assertEquals("LAUNCH_UNTIL_EMPTY", PedroAuto.StepText(PedroAuto.LAUNCH_UNTIL_EMPTY, null));
        Path drive = line(new Pose(0, 0), new Pose(30, 40)).constant(Math.PI / 2);
        assertEquals("drive to (30.0, 40.0) facing 90 deg", PedroAuto.StepText(drive, null));
        assertEquals("drive to (30.0, 40.0) facing 90 deg, 25.0 in left",
                PedroAuto.StepText(drive, new Pose(30, 15, 0)));
    }

    @Test
    @DisplayName("telemetry groups: each switch hides only its own group; quiet hides all")
    void telemetryGroups() {
        // The default is quiet: only the auto's step and the launchers. The rest are switched on
        // from the dashboard when needed.
        assertTrue(p.TelemetryOn(TelemetryGroup.AUTO_STEP));
        assertTrue(p.TelemetryOn(TelemetryGroup.LAUNCHER));
        assertFalse(p.TelemetryOn(TelemetryGroup.VISION));
        assertFalse(p.TelemetryOn(TelemetryGroup.INTAKE));
        p.tlmVision = true;
        p.tlmDrive = true;
        p.tlmVision = true;
        assertTrue(p.TelemetryOn(TelemetryGroup.VISION));
        p.tlmVision = false;
        assertFalse(p.TelemetryOn(TelemetryGroup.VISION));
        assertTrue(p.TelemetryOn(TelemetryGroup.LAUNCHER));

        HydraOpMode op = new HydraOpMode(null, null, null, null);
        assertTrue(op.Shows(TelemetryGroup.VISION), "no properties: everything shows");
        op.mProperties = p;
        assertFalse(op.Shows(TelemetryGroup.VISION));
        assertTrue(op.Shows(TelemetryGroup.DRIVE));
        op.mQuiet = true;
        assertFalse(op.Shows(TelemetryGroup.DRIVE));
    }

    @Test
    @DisplayName("WAIT_UNTIL_SECONDS_LEFT: over once only 7 s of the 30 s auto are left")
    void waitUntilSecondsLeft() {
        assertTrue(PedroAuto.IsMarker(PedroAuto.WAIT_UNTIL_SECONDS_LEFT));
        assertEquals("WAIT_UNTIL_SECONDS_LEFT", PedroAuto.StepText(PedroAuto.WAIT_UNTIL_SECONDS_LEFT, null));
        assertFalse(PedroAuto.WaitOver(22.9, p));
        assertTrue(PedroAuto.WaitOver(23.0, p));
        assertTrue(PedroAuto.WaitOver(28, p));
    }

    @Test
    @DisplayName("waiting for the garden side gives up with autoTipAgainSecondsLeft to go")
    void waitForGardenSideUp() {
        assertTrue(PedroAuto.IsMarker(PedroAuto.WAIT_FOR_GARDEN_SIDE_UP));
        assertEquals("WAIT_FOR_GARDEN_SIDE_UP", PedroAuto.StepText(PedroAuto.WAIT_FOR_GARDEN_SIDE_UP, null));
        assertFalse(PedroAuto.TipWaitOver(21.4, p));
        assertTrue(PedroAuto.TipWaitOver(21.5, p));
    }

    @Test
    @DisplayName("WAIT_FOR_FLOWER_SIDE_UP is a stop, not a drive")
    void waitForFlowerSideUp() {
        assertTrue(PedroAuto.IsMarker(PedroAuto.WAIT_FOR_FLOWER_SIDE_UP));
        assertEquals("WAIT_FOR_FLOWER_SIDE_UP", PedroAuto.StepText(PedroAuto.WAIT_FOR_FLOWER_SIDE_UP, null));
    }

    @Test
    @DisplayName("aim correction off by default (2026-12-08); on, plain launches correct their aim")
    void launchesCorrectAim() {
        assertFalse(PedroAuto.CorrectsAim(PedroAuto.LAUNCH_UNTIL_EMPTY, new BotProperties()));
        assertFalse(new BotProperties().autoTagLaunchAims);
        p.autoLaunchesCorrectAim = true;
        assertTrue(PedroAuto.CorrectsAim(PedroAuto.LAUNCH, p));
        assertTrue(PedroAuto.CorrectsAim(PedroAuto.LAUNCH_UNTIL_EMPTY, p));
        assertFalse(PedroAuto.CorrectsAim(PedroAuto.LAUNCH_WHEN_TAG_SEEN, p));
        assertFalse(PedroAuto.CorrectsAim(PedroAuto.INTAKE_ON, p));
    }

    @Test
    @DisplayName("FLOWER retries once, only when no ball came in and the switches can tell")
    void flowerRetry() {
        assertTrue(PedroAuto.FlowerNeedsRetry(false, true, 2, 2, p));
        assertFalse(PedroAuto.FlowerNeedsRetry(false, true, 2, 3, p));
        assertFalse(PedroAuto.FlowerNeedsRetry(true, true, 2, 2, p));
        assertFalse(PedroAuto.FlowerNeedsRetry(false, false, 0, 0, p));
    }

    @Test
    @DisplayName("DEAD_HEADING and DWELL(seconds) are marker steps, and the pollen offset is 4 degrees right")
    void deadHeadingAndDwell() {
        assertTrue(PedroAuto.IsMarker(PedroAuto.DEAD_HEADING));
        assertEquals(4, new BotProperties().autoPollenAimDeg, 1e-9);
        Path dwell = PedroAuto.DWELL(1.5);
        assertTrue(PedroAuto.IsMarker(dwell));
        assertEquals(1.5, PedroAuto.DwellSeconds(dwell), 1e-9);
        assertEquals(0, PedroAuto.DwellSeconds(PedroAuto.FLOWER_DWELL), 1e-9);
    }

    @Test
    @DisplayName("a look step skips the launch only when the other side was seen up and ours never")
    void lookBeforeLaunch() {
        BotProperties q = new BotProperties();
        assertTrue(PedroAuto.SkipsLaunch(false, true, q));
        assertFalse(PedroAuto.SkipsLaunch(true, true, q));
        assertFalse(PedroAuto.SkipsLaunch(false, false, q));   // nothing in view: launch anyway
        q.autoLaunchLooks = false;
        assertFalse(PedroAuto.SkipsLaunch(false, true, q));
        assertTrue(PedroAuto.IsMarker(PedroAuto.LOOK_BEFORE_GARDEN_LAUNCH));
        assertTrue(PedroAuto.IsMarker(PedroAuto.LOOK_BEFORE_FLOWER_LAUNCH));
        assertTrue(PedroAuto.IsMarker(PedroAuto.WAIT_FOR_TIP));
        assertFalse(PedroAuto.IsLaunch(PedroAuto.LOOK_BEFORE_FLOWER_LAUNCH));
    }

    @Test
    @DisplayName("fed = balls on the switches for autoFedSettleSeconds, and only with switches")
    void fed() {
        BotProperties q = new BotProperties();
        assertFalse(PedroAuto.Fed(true, 0.5, q));
        assertTrue(PedroAuto.Fed(true, 1.0, q));
        assertFalse(PedroAuto.Fed(false, 5, q));
        q.autoFedLaunchEarly = false;
        assertFalse(PedroAuto.Fed(true, 5, q));
        assertTrue(PedroAuto.IsMarker(PedroAuto.WAIT_FOR_FED_FLOWER_SIDE_UP));
    }
}

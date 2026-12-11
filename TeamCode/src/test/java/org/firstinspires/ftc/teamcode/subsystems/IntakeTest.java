package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.ArgumentMatchers.anyDouble;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.eq;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.function.Consumer;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.bot.BotProperties;
import org.firstinspires.ftc.teamcode.objects.HydraOpMode;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

/** The intake and transfer with pretend motors and a pretend operator gamepad. */
@DisplayName("Intake")
class IntakeTest {
    private static final double EPS = 1e-9;
    private final BotProperties properties = new BotProperties();

    /** One pretend motor: the last power and speed (ticks per second) it was given. */
    private static class FakeMotor {
        final DcMotorEx motor = mock(DcMotorEx.class);
        double power = 0;
        double velocity = 0;

        FakeMotor() {
            doAnswer(inv -> {
                power = inv.getArgument(0);
                velocity = 0;
                return null;
            }).when(motor).setPower(anyDouble());
            doAnswer(inv -> {
                velocity = inv.getArgument(0);
                return null;
            }).when(motor).setVelocity(anyDouble());
        }
    }

    private final FakeMotor intake = new FakeMotor();
    private final FakeMotor transfer = new FakeMotor();
    private Gamepad gamepad;
    private Intake rollers;
    private LaunchGates gates;

    @BeforeEach
    void setUp() {
        // These tests check what speed each roller is asked for, so they run the hub's speed
        // control. The robot runs power mode (rollerUsePower); its own test is below and in
        // RollerTest.
        properties.rollerUsePower = false;
        // The robot has auto-reject off since 2026-11-19; the reject tests below need it on.
        // The test that checks "off" turns it off itself.
        properties.pollenAutoReject = true;
        HardwareMap hardwareMap = mock(HardwareMap.class);
        when(hardwareMap.tryGet(DcMotorEx.class, properties.cfgIntake)).thenReturn(intake.motor);
        when(hardwareMap.tryGet(DcMotorEx.class, properties.cfgTransfer)).thenReturn(transfer.motor);
        gamepad = mock(Gamepad.class);
        HydraOpMode op = new HydraOpMode(mock(Telemetry.class), hardwareMap, mock(Gamepad.class), gamepad);
        gates = mock(LaunchGates.class);
        rollers = new Intake(op, properties, gamepad, gates);
    }

    /** One TeleOp loop. */
    private void loop() {
        rollers.HandleUserInput();
        rollers.Process();
    }

    /** Press a button and hold it long enough for the debouncer, then let go. */
    private void tap(Consumer<Boolean> button) {
        for (int i = 0; i < properties.debounce + 2; i++) {
            button.accept(true);
            loop();
        }
        button.accept(false);
        loop();
    }

    /** Hold cross down for one loop. It stays held until a test lets go. */
    private void holdCross() {
        gamepad.cross = true;
        loop();
    }

    private double TicksPerSecond(double rpm) {
        return rpm / 60 * properties.intakeTicksPerRev;
    }

    @Test
    @DisplayName("Pose Recorder blip: the intake runs at the blip speed for one loop, the transfer not; then back")
    void blipOneLoop() {
        rollers.HandleUserInput();
        rollers.BlipIntakeRpm(-400);
        rollers.Process();
        assertEquals(-TicksPerSecond(400), intake.velocity, EPS);
        assertEquals(0, transfer.velocity, EPS);
        loop();   // nobody asked again: off, as the buttons say
        assertEquals(0, intake.velocity, EPS);
    }

    @Test
    @DisplayName("starts off")
    void startsOff() {
        loop();
        assertEquals(0, intake.velocity, EPS);
        assertEquals(0, transfer.velocity, EPS);
    }

    @Test
    @DisplayName("cross held: both run forward at once, each at its own speed; let go: off at once")
    void crossRunsWhileHeld() {
        properties.intakeRpm = 200;
        properties.transferRpm = 300;
        holdCross();
        assertTrue(rollers.IsOn());
        assertEquals(TicksPerSecond(200), intake.velocity, EPS);
        assertEquals(TicksPerSecond(300), transfer.velocity, EPS);
        loop();   // still held: still on
        assertEquals(TicksPerSecond(200), intake.velocity, EPS);

        gamepad.cross = false;
        loop();
        assertFalse(rollers.IsOn());
        assertEquals(0, intake.velocity, EPS);
        assertEquals(0, transfer.velocity, EPS);
    }

    @Test
    @DisplayName("cross is not a toggle: a quick press and let go leaves them off")
    void crossIsNotAToggle() {
        tap(down -> gamepad.cross = down);
        assertFalse(rollers.IsOn());
        assertEquals(0, intake.velocity, EPS);
        assertEquals(0, transfer.velocity, EPS);
    }

    @Test
    @DisplayName("square held: only the intake runs backward, even when off; the transfer is left alone")
    void squareReverses() {
        properties.intakeReverseRpm = 120;
        properties.transferReverseRpm = 180;
        gamepad.square = true;
        loop();
        assertTrue(rollers.IsReversing());
        assertEquals(-TicksPerSecond(120), intake.velocity, EPS);
        assertEquals(0, transfer.velocity, EPS);
    }

    @Test
    @DisplayName("square held while intaking: the intake runs backward, the transfer keeps going forward")
    void squareLeavesARunningTransferOn() {
        holdCross();
        gamepad.square = true;
        loop();
        assertEquals(-TicksPerSecond(properties.intakeReverseRpm), intake.velocity, EPS);
        assertEquals(TicksPerSecond(properties.transferRpm), transfer.velocity, EPS);
    }

    @Test
    @DisplayName("let go of square: back to forward if it was on")
    void releaseSquareGoesBack() {
        holdCross();
        gamepad.square = true;
        loop();
        gamepad.square = false;
        loop();
        assertFalse(rollers.IsReversing());
        assertEquals(TicksPerSecond(properties.intakeRpm), intake.velocity, EPS);
    }

    @Test
    @DisplayName("a speed changed in BotProperties (the dashboard) counts on the next loop")
    void liveSpeed() {
        holdCross();
        properties.intakeRpm = 400;
        loop();
        assertEquals(TicksPerSecond(400), intake.velocity, EPS);
    }

    @Test
    @DisplayName("a robot with no intake motors still runs")
    void missingMotors() {
        HydraOpMode empty = new HydraOpMode(mock(Telemetry.class), mock(HardwareMap.class),
                mock(Gamepad.class), gamepad);
        Intake nothing = new Intake(empty, properties, gamepad, null);
        nothing.Init();
        nothing.SetOn(true);
        nothing.Process();
    }

    @Test
    @DisplayName("sends the roller gains once, then again only when one changes")
    void gainsFromSettings() {
        loop();
        loop();
        verify(intake.motor, times(1)).setPIDFCoefficients(eq(DcMotor.RunMode.RUN_USING_ENCODER),
                any(PIDFCoefficients.class));

        // A change on the dashboard: sent on the next loop, once.
        properties.rollerKP = 15;
        loop();
        loop();
        verify(intake.motor, times(2)).setPIDFCoefficients(eq(DcMotor.RunMode.RUN_USING_ENCODER),
                any(PIDFCoefficients.class));
        verify(transfer.motor, times(2)).setPIDFCoefficients(eq(DcMotor.RunMode.RUN_USING_ENCODER),
                any(PIDFCoefficients.class));
    }

    @Test
    @DisplayName("left trigger held: the intake does NOT run (it launches pollen now)")
    void leftTriggerDoesNotRun() {
        for (int i = 0; i < properties.debounce + 2; i++) {
            gamepad.left_trigger = 1;
            loop();
        }
        assertFalse(rollers.IsRunning());
        assertFalse(rollers.IsOn());
        assertEquals(0, intake.velocity, EPS);
        assertEquals(0, transfer.velocity, EPS);
    }

    @Test
    @DisplayName("left bumper: no longer toggles the intake (it aims pollen now)")
    void leftBumperDoesNotToggle() {
        tap(down -> gamepad.left_bumper = down);
        assertFalse(rollers.IsOn());
        assertEquals(0, intake.velocity, EPS);
    }

    @Test
    @DisplayName("left trigger pulled and let go while cross is held: they stay on")
    void triggerDoesNotTurnOffCross() {
        holdCross();
        gamepad.left_trigger = 1;
        loop();
        gamepad.left_trigger = 0;
        loop();
        assertTrue(rollers.IsOn());
        assertEquals(TicksPerSecond(properties.intakeRpm), intake.velocity, EPS);
    }

    @Test
    @DisplayName("launching with the rollers off: intake and transfer both run forward, at their feed shares")
    void launchFeedsBoth() {
        when(gates.IsFullyOpen()).thenReturn(true);
        loop();
        assertEquals(TicksPerSecond(properties.transferRpm * properties.launchFeedTransferScale), transfer.velocity, EPS);
        assertEquals(TicksPerSecond(properties.intakeRpm * properties.launchFeedIntakeScale), intake.velocity, EPS);

        when(gates.IsFullyOpen()).thenReturn(false);
        loop();
        assertEquals(0, transfer.power, EPS);
    }

    @Test
    @DisplayName("launching with the rollers already on: launching wins, both drop to their feed shares")
    void launchWhileOn() {
        holdCross();
        assertEquals(TicksPerSecond(properties.intakeRpm), intake.velocity, EPS);   // 100% while intaking
        when(gates.IsFullyOpen()).thenReturn(true);
        loop();
        assertEquals(TicksPerSecond(properties.intakeRpm * properties.launchFeedIntakeScale), intake.velocity, EPS);
        assertEquals(TicksPerSecond(properties.transferRpm * properties.launchFeedTransferScale), transfer.velocity, EPS);
        // Gates closed again: back to full speed, since cross is still held.
        when(gates.IsFullyOpen()).thenReturn(false);
        loop();
        assertEquals(TicksPerSecond(properties.intakeRpm), intake.velocity, EPS);
    }

    @Test
    @DisplayName("the speeds fit the motor: full speed is the 1150 RPM top; the launch feed is 65% for the intake and 80% for the transfer")
    void speedsFitTheMotor() {
        assertEquals(1150, properties.intakeMaxRpm, EPS);
        assertTrue(properties.intakeRpm <= properties.intakeMaxRpm);
        assertTrue(properties.transferRpm <= properties.intakeMaxRpm);
        assertTrue(properties.intakeReverseRpm <= properties.intakeMaxRpm);
        assertTrue(properties.transferReverseRpm <= properties.intakeMaxRpm);
        assertEquals(0.65, new BotProperties().launchFeedIntakeScale, EPS);
        assertEquals(0.8, new BotProperties().launchFeedTransferScale, EPS);
    }

    @Test
    @DisplayName("power mode is on in BotProperties: the rollers get a share of full power, not a speed")
    void powerModeByDefault() {
        assertTrue(new BotProperties().rollerUsePower);
        properties.rollerUsePower = true;
        properties.intakeRpm = 1150;
        properties.transferRpm = 575;
        holdCross();
        assertEquals(1.0, intake.power, EPS);
        assertEquals(0.5, transfer.power, EPS);
        assertEquals(0, transfer.velocity, EPS);
    }

    @Test
    @DisplayName("square while launching: the intake runs backward, the transfer keeps feeding")
    void reverseWinsOverLaunch() {
        when(gates.IsFullyOpen()).thenReturn(true);
        loop();
        double feedSpeed = TicksPerSecond(properties.transferRpm * properties.launchFeedTransferScale);
        assertEquals(feedSpeed, transfer.velocity, EPS);

        gamepad.square = true;
        loop();
        assertEquals(-TicksPerSecond(properties.intakeReverseRpm), intake.velocity, EPS);
        assertEquals(feedSpeed, transfer.velocity, EPS);
    }

    @Test
    @DisplayName("gates still swinging open: the transfer waits, so no ball hits a closed gate")
    void waitsForTheGate() {
        when(gates.IsOpen()).thenReturn(true);
        when(gates.IsFullyOpen()).thenReturn(false);
        loop();
        assertEquals(0, transfer.velocity, EPS);
        assertEquals(0, intake.velocity, EPS);
    }

    @Test
    @DisplayName("rollers running when the trigger is pulled: the transfer STOPS while the gate opens, the intake slows to its feed speed at once")
    void runningTransferPausesForTheGate() {
        holdCross();
        assertEquals(TicksPerSecond(properties.transferRpm), transfer.velocity, EPS);

        when(gates.IsOpen()).thenReturn(true);
        when(gates.IsFullyOpen()).thenReturn(false);
        loop();
        assertEquals(0, transfer.velocity, EPS);
        assertEquals(TicksPerSecond(properties.intakeRpm * properties.launchFeedIntakeScale), intake.velocity, EPS);

        // Gate open: the transfer runs again to feed the launch, at the feed speed.
        when(gates.IsFullyOpen()).thenReturn(true);
        loop();
        assertEquals(TicksPerSecond(properties.transferRpm * properties.launchFeedTransferScale), transfer.velocity, EPS);

        // Trigger let go: back to full speed, since cross is still held.
        when(gates.IsOpen()).thenReturn(false);
        when(gates.IsFullyOpen()).thenReturn(false);
        loop();
        assertEquals(TicksPerSecond(properties.transferRpm), transfer.velocity, EPS);
    }

    @Test
    @DisplayName("square while the gate opens: the intake runs backward, and a running transfer does not pause")
    void reverseWinsOverGateOpening() {
        holdCross();
        when(gates.IsOpen()).thenReturn(true);
        when(gates.IsFullyOpen()).thenReturn(false);
        gamepad.square = true;
        loop();
        assertEquals(-TicksPerSecond(properties.intakeReverseRpm), intake.velocity, EPS);
        assertEquals(TicksPerSecond(properties.transferRpm), transfer.velocity, EPS);
    }

    // ---- Auto-reject an extra ball (0040) ----

    /** Rollers built with a pretend pollen sensor. */
    private Intake withPollen(PollenSensor pollen) {
        HardwareMap hardwareMap = mock(HardwareMap.class);
        when(hardwareMap.tryGet(DcMotorEx.class, properties.cfgIntake)).thenReturn(intake.motor);
        when(hardwareMap.tryGet(DcMotorEx.class, properties.cfgTransfer)).thenReturn(transfer.motor);
        HydraOpMode op = new HydraOpMode(mock(Telemetry.class), hardwareMap, mock(Gamepad.class), gamepad);
        return new Intake(op, properties, gamepad, gates, pollen);
    }

    private void loop(Intake r) {
        r.HandleUserInput();
        r.Process();
    }

    /** Hold cross on these rollers for one loop: they turn on (and cross stays held). */
    private void pressCross(Intake r) {
        gamepad.cross = true;
        loop(r);
    }

    /** Rollers with pretend ball switches that see this many balls. */
    private Intake withBalls(int count) {
        BallSensors balls = mock(BallSensors.class);
        when(balls.AnyFound()).thenReturn(true);
        when(balls.BallsSeen()).thenReturn(count);
        HardwareMap hardwareMap = mock(HardwareMap.class);
        when(hardwareMap.tryGet(DcMotorEx.class, properties.cfgIntake)).thenReturn(intake.motor);
        when(hardwareMap.tryGet(DcMotorEx.class, properties.cfgTransfer)).thenReturn(transfer.motor);
        HydraOpMode op = new HydraOpMode(mock(Telemetry.class), hardwareMap, mock(Gamepad.class), gamepad);
        return new Intake(op, properties, gamepad, gates, null, balls);
    }

    @Test
    @DisplayName("4 balls: only the intake runs backward, the transfer forward; 5 or more: the transfer blips back too")
    void fullReversesTheIntake() {
        properties.rejectFullTransferBlipSeconds = 60;   // still inside the blip
        Intake four = withBalls(4);
        pressCross(four);
        assertEquals(-TicksPerSecond(properties.intakeReverseRpm), intake.velocity, EPS);
        assertEquals(TicksPerSecond(properties.transferRpm), transfer.velocity, EPS);
        assertFalse(four.IsRejecting());
        for (int count : new int[] {5, 8}) {
            Intake r = withBalls(count);
            pressCross(r);
            assertEquals(-TicksPerSecond(properties.intakeReverseRpm), intake.velocity, EPS);
            assertEquals(-TicksPerSecond(properties.transferReverseRpm), transfer.velocity, EPS);
        }
    }

    @Test
    @DisplayName("5 balls: once the blip is over the transfer pushes forward again")
    void blipEnds() {
        properties.rejectFullTransferBlipSeconds = 0;
        pressCross(withBalls(5));
        assertEquals(-TicksPerSecond(properties.intakeReverseRpm), intake.velocity, EPS);
        assertEquals(TicksPerSecond(properties.transferRpm), transfer.velocity, EPS);
    }

    @Test
    @DisplayName("the intake reverse carries on after the count drops, even with cross let go")
    void reverseCarriesOn() {
        properties.rejectReverseHoldSeconds = 60;
        BallSensors balls = mock(BallSensors.class);
        when(balls.AnyFound()).thenReturn(true);
        when(balls.BallsSeen()).thenReturn(4);
        HardwareMap hardwareMap = mock(HardwareMap.class);
        when(hardwareMap.tryGet(DcMotorEx.class, properties.cfgIntake)).thenReturn(intake.motor);
        when(hardwareMap.tryGet(DcMotorEx.class, properties.cfgTransfer)).thenReturn(transfer.motor);
        HydraOpMode op = new HydraOpMode(mock(Telemetry.class), hardwareMap, mock(Gamepad.class), gamepad);
        Intake r = new Intake(op, properties, gamepad, gates, null, balls);
        pressCross(r);
        when(balls.BallsSeen()).thenReturn(3);
        gamepad.cross = false;
        r.HandleUserInput();
        r.Process();
        assertEquals(-TicksPerSecond(properties.intakeReverseRpm), intake.velocity, EPS);
    }

    @Test
    @DisplayName("3 balls: the intake runs forward as normal")
    void notFullIntakesForward() {
        Intake r = withBalls(3);
        pressCross(r);
        assertEquals(TicksPerSecond(properties.intakeRpm), intake.velocity, EPS);
    }

    @Test
    @DisplayName("full with auto-reject off: the intake runs forward as normal")
    void fullButRejectOff() {
        properties.pollenAutoReject = false;
        Intake r = withBalls(4);
        pressCross(r);
        assertEquals(TicksPerSecond(properties.intakeRpm), intake.velocity, EPS);
    }

    @Test
    @DisplayName("launching still wins when full: the gates open, the launch feed runs forward")
    void launchingBeatsFull() {
        when(gates.IsFullyOpen()).thenReturn(true);
        Intake r = withBalls(4);
        pressCross(r);
        assertEquals(TicksPerSecond(properties.intakeRpm * properties.launchFeedIntakeScale), intake.velocity, EPS);
    }

    @Test
    @DisplayName("no ball switches, pollen stays detected: the intake runs backward, the transfer keeps going up")
    void rejectsAnExtraBall() {
        properties.pollenRejectAfterSeconds = 0;
        properties.pollenRejectSeconds = 60;
        PollenSensor pollen = mock(PollenSensor.class);
        when(pollen.IsDetected()).thenReturn(true);
        Intake r = withPollen(pollen);
        pressCross(r);
        assertTrue(r.IsRejecting());
        assertEquals(-TicksPerSecond(properties.intakeReverseRpm), intake.velocity, EPS);
        assertEquals(TicksPerSecond(properties.transferRpm), transfer.velocity, EPS);
    }

    @Test
    @DisplayName("after the reject: both stop while cross is still held, then work again after cross is let go")
    void blockedUntilReleased() {
        properties.pollenRejectAfterSeconds = 0;
        properties.pollenRejectSeconds = 0;
        PollenSensor pollen = mock(PollenSensor.class);
        when(pollen.IsDetected()).thenReturn(true);
        Intake r = withPollen(pollen);
        pressCross(r);   // on, and the reject starts
        assertTrue(r.IsRejecting());
        loop(r);         // reject over: stopped, cross still held
        loop(r);
        assertFalse(r.IsRunning());
        assertEquals(0, intake.power, EPS);
        assertEquals(0, transfer.power, EPS);

        when(pollen.IsDetected()).thenReturn(false);
        gamepad.cross = false;
        loop(r);   // let go: the block lifts, and they are off (cross is not held)
        assertFalse(r.IsRunning());
        pressCross(r);   // held again: they run
        assertTrue(r.IsRunning());
        assertEquals(TicksPerSecond(properties.intakeRpm), intake.velocity, EPS);
    }

    @Test
    @DisplayName("after the reject, holding cross keeps it blocked; letting go of cross lifts the block")
    void crossReleaseLiftsTheBlock() {
        properties.pollenRejectAfterSeconds = 0;
        properties.pollenRejectSeconds = 0;
        PollenSensor pollen = mock(PollenSensor.class);
        when(pollen.IsDetected()).thenReturn(true);
        Intake r = withPollen(pollen);
        pressCross(r);
        when(pollen.IsDetected()).thenReturn(false);
        loop(r);   // reject over: blocked
        // Still held, and SetOn from somewhere else can't run it while blocked.
        r.SetOn(true);
        loop(r);
        assertFalse(r.IsRunning(), "blocked while cross is held");
        gamepad.cross = false;
        loop(r);   // cross let go: the block lifts
        pressCross(r);
        assertTrue(r.IsRunning(), "held again after letting go: they run");
        assertEquals(TicksPerSecond(properties.intakeRpm), intake.velocity, EPS);
    }

    @Test
    @DisplayName("an auto's SetOn(true) is turned off by a reject")
    void rejectTurnsAnAutoOff() {
        properties.pollenRejectAfterSeconds = 0;
        properties.pollenRejectSeconds = 0;
        PollenSensor pollen = mock(PollenSensor.class);
        Intake r = withPollen(pollen);
        r.SetOn(true);
        when(pollen.IsDetected()).thenReturn(true);
        // An auto: no gamepad, Process only.
        r.Process();
        r.Process();
        assertFalse(r.IsOn());
        assertFalse(r.IsRunning());
    }

    @Test
    @DisplayName("pollen for less than the wait: no reject")
    void briefPollenIsNotAReject() {
        properties.pollenRejectAfterSeconds = 60;
        PollenSensor pollen = mock(PollenSensor.class);
        when(pollen.IsDetected()).thenReturn(true);
        Intake r = withPollen(pollen);
        pressCross(r);
        loop(r);
        assertFalse(r.IsRejecting());
        assertEquals(TicksPerSecond(properties.intakeRpm), intake.velocity, EPS);
    }

    @Test
    @DisplayName("not intaking, or launching, or switched off: pollen never starts a reject")
    void rejectOnlyWhileIntaking() {
        properties.pollenRejectAfterSeconds = 0;
        PollenSensor pollen = mock(PollenSensor.class);
        when(pollen.IsDetected()).thenReturn(true);
        Intake r = withPollen(pollen);
        loop(r);   // rollers off
        assertFalse(r.IsRejecting());

        when(gates.IsFullyOpen()).thenReturn(true);   // launching: balls pass the switch on purpose
        gamepad.cross = true;
        loop(r);
        assertFalse(r.IsRejecting());

        when(gates.IsFullyOpen()).thenReturn(false);
        properties.pollenAutoReject = false;
        loop(r);
        assertFalse(r.IsRejecting());
    }

    // ---- Autos: the transfer alone, the intake roller only for FLOWER (0043) ----

    @Test
    @DisplayName("auto, intake roller off: the transfer runs at full speed, the intake roller stays off")
    void transferOnly() {
        rollers.SetOn(true);
        rollers.SetIntakeRollerOn(false);
        rollers.Process();
        assertEquals(0, intake.power, EPS);
        assertEquals(TicksPerSecond(properties.transferRpm), transfer.velocity, EPS);
    }

    @Test
    @DisplayName("auto launch: the transfer feeds at its launch share, the intake roller stays off")
    void autoLaunchFeedsAtTheLaunchShare() {
        rollers.SetOn(true);
        rollers.SetIntakeRollerOn(false);
        when(gates.IsFullyOpen()).thenReturn(true);
        rollers.Process();
        assertEquals(TicksPerSecond(properties.transferRpm * properties.launchFeedTransferScale),
                transfer.velocity, EPS);
        assertEquals(0, intake.power, EPS);
    }

    @Test
    @DisplayName("FLOWER turns the intake roller back on: both run")
    void flowerTurnsTheRollerOn() {
        rollers.SetOn(true);
        rollers.SetIntakeRollerOn(false);
        rollers.Process();
        rollers.SetIntakeRollerOn(true);
        rollers.Process();
        assertEquals(TicksPerSecond(properties.intakeRpm), intake.velocity, EPS);
        assertEquals(TicksPerSecond(properties.transferRpm), transfer.velocity, EPS);
    }

    @Test
    @DisplayName("intake roller off: pollen at the switch never starts a reject, so the transfer keeps running")
    void noRejectWithTheRollerOff() {
        properties.pollenRejectAfterSeconds = 0;
        PollenSensor pollen = mock(PollenSensor.class);
        when(pollen.IsDetected()).thenReturn(true);
        Intake r = withPollen(pollen);
        r.SetOn(true);
        r.SetIntakeRollerOn(false);
        r.Process();
        r.Process();
        assertFalse(r.IsRejecting());
        assertTrue(r.IsRunning());
        assertEquals(TicksPerSecond(properties.transferRpm), transfer.velocity, EPS);
    }

    @Test
    @DisplayName("autos run the intake roller the whole time by default (2026-12-08)")
    void autoDefault() {
        assertTrue(new BotProperties().autoIntakeRoller);
    }

    // ---- Autos: the transfer pauses while the robot is full (autoTransferPauses) ----

    @Test
    @DisplayName("transfer pause: only in an auto, switched on, with ball switches, and more than 3 balls")
    void transferPauseDecision() {
        assertFalse(Intake.TransferPauses(true, true, true, 3, 3));
        assertTrue(Intake.TransferPauses(true, true, true, 4, 3));
        assertTrue(Intake.TransferPauses(true, true, true, 5, 3));
        assertFalse(Intake.TransferPauses(false, true, true, 4, 3));   // TeleOp
        assertFalse(Intake.TransferPauses(true, false, true, 4, 3));   // setting off
        assertFalse(Intake.TransferPauses(true, true, false, 4, 3));   // no ball switches
        assertTrue(Intake.TransferPauses(true, true, true, 3, 2));     // the threshold is a setting
        assertTrue(properties.autoTransferPauses);
        assertEquals(3, properties.autoTransferPauseAboveBalls);
    }

    @Test
    @DisplayName("auto with 4 balls: the transfer stops, the intake still backs out; 3 balls: both run")
    void autoFullPausesTheTransfer() {
        Intake four = withBalls(4);
        four.SetAutoTransferPause(true);
        four.SetOn(true);
        four.Process();
        assertEquals(0, transfer.velocity, EPS);
        assertEquals(0, transfer.power, EPS);
        assertEquals(-TicksPerSecond(properties.intakeReverseRpm), intake.velocity, EPS);
        Intake three = withBalls(3);
        three.SetAutoTransferPause(true);
        three.SetOn(true);
        three.Process();
        assertEquals(TicksPerSecond(properties.transferRpm), transfer.velocity, EPS);
        assertEquals(TicksPerSecond(properties.intakeRpm), intake.velocity, EPS);
    }

    @Test
    @DisplayName("auto with 4 balls and auto-reject off: the transfer still stops, the intake runs forward")
    void autoFullPausesWithRejectOff() {
        properties.pollenAutoReject = false;
        Intake r = withBalls(4);
        r.SetAutoTransferPause(true);
        r.SetOn(true);
        r.Process();
        assertEquals(0, transfer.velocity, EPS);
        assertEquals(TicksPerSecond(properties.intakeRpm), intake.velocity, EPS);
    }

    @Test
    @DisplayName("auto with 4 balls: a launch still feeds, and the pause comes back when the gates close")
    void autoPauseEndsForALaunch() {
        Intake r = withBalls(4);
        r.SetAutoTransferPause(true);
        r.SetOn(true);
        r.Process();
        assertEquals(0, transfer.velocity, EPS);
        when(gates.IsOpen()).thenReturn(true);
        when(gates.IsFullyOpen()).thenReturn(true);
        r.Process();
        assertEquals(TicksPerSecond(properties.transferRpm * properties.launchFeedTransferScale),
                transfer.velocity, EPS);
        when(gates.IsOpen()).thenReturn(false);
        when(gates.IsFullyOpen()).thenReturn(false);
        r.Process();
        assertEquals(0, transfer.velocity, EPS);
    }

    @Test
    @DisplayName("auto with 5 balls: the transfer still blips backward, then stops instead of pushing")
    void autoPauseKeepsTheBlip() {
        properties.rejectFullTransferBlipSeconds = 60;   // still inside the blip
        Intake blipping = withBalls(5);
        blipping.SetAutoTransferPause(true);
        blipping.SetOn(true);
        blipping.Process();
        assertEquals(-TicksPerSecond(properties.transferReverseRpm), transfer.velocity, EPS);
        properties.rejectFullTransferBlipSeconds = 0;    // the blip is over
        Intake after = withBalls(5);
        after.SetAutoTransferPause(true);
        after.SetOn(true);
        after.Process();
        assertEquals(0, transfer.velocity, EPS);
    }

    @Test
    @DisplayName("the pause is off: in TeleOp, with the setting off, and with no ball switches")
    void noPauseOutsideAutos() {
        // TeleOp: nobody calls SetAutoTransferPause.
        Intake teleop = withBalls(4);
        pressCross(teleop);
        assertEquals(TicksPerSecond(properties.transferRpm), transfer.velocity, EPS);
        // An auto with the setting off.
        properties.autoTransferPauses = false;
        Intake off = withBalls(4);
        off.SetAutoTransferPause(true);
        off.SetOn(true);
        off.Process();
        assertEquals(TicksPerSecond(properties.transferRpm), transfer.velocity, EPS);
        // An auto with no ball switches (the plain rollers from setUp).
        properties.autoTransferPauses = true;
        rollers.SetAutoTransferPause(true);
        rollers.SetOn(true);
        rollers.Process();
        assertEquals(TicksPerSecond(properties.transferRpm), transfer.velocity, EPS);
    }
}

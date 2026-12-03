package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

/** The ball switches' pure rules: what counts as a ball, and how long the robot has been empty. */
@DisplayName("Ball sensors")
class BallSensorsTest {
    @Test
    @DisplayName("pressed is a ball; inverted flips it")
    void ballOn() {
        assertTrue(BallSensors.BallOn(true, false));
        assertFalse(BallSensors.BallOn(false, false));
        assertFalse(BallSensors.BallOn(true, true));
        assertTrue(BallSensors.BallOn(false, true));
    }

    @Test
    @DisplayName("empty time: 0 with a ball or with no switch; else the time since the last ball")
    void emptySeconds() {
        assertEquals(0, BallSensors.EmptySeconds(true, true, 5), 1e-9);
        assertEquals(0, BallSensors.EmptySeconds(false, false, 5), 1e-9);
        assertEquals(5, BallSensors.EmptySeconds(true, false, 5), 1e-9);
    }

    @Test
    @DisplayName("full at 4 balls or more, pollen and nectar together")
    void fullAtFour() {
        assertFalse(BallSensors.Full(3, 4));
        assertTrue(BallSensors.Full(4, 4));
        assertTrue(BallSensors.Full(6, 4));
    }

    @Test
    @DisplayName("the flash starts lit, then dark, then lit, each for flashMs")
    void flashBlinks() {
        assertTrue(BallSensors.FlashLit(0, 250));
        assertTrue(BallSensors.FlashLit(249, 250));
        assertFalse(BallSensors.FlashLit(250, 250));
        assertFalse(BallSensors.FlashLit(499, 250));
        assertTrue(BallSensors.FlashLit(500, 250));
        assertTrue(BallSensors.FlashLit(10_000, 0));
    }

    @Test
    @DisplayName("the indicator flashes 3 times (lit and dark each 250 ms): 1500 ms, then stops")
    void indicatorFlashesThreeTimes() {
        assertTrue(BallSensors.InFirstFlashes(0, 250, 3));
        assertTrue(BallSensors.InFirstFlashes(1499, 250, 3));
        assertFalse(BallSensors.InFirstFlashes(1500, 250, 3));
        assertFalse(BallSensors.InFirstFlashes(0, 0, 3));
    }
}

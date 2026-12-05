package org.firstinspires.ftc.teamcode.objects;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

/** The stick softening: deadzone, curve and axis snap. */
@DisplayName("Stick shaping")
class StickShapingTest {
    private static final double EPS = 1e-9;

    @Test
    @DisplayName("deadzone: a small push is 0, the end of the stick is still 1, either way")
    void deadzone() {
        assertEquals(0, StickShaping.Shape(0.07, 0.08, 0), EPS);
        assertEquals(0, StickShaping.Shape(-0.08, 0.08, 0), EPS);
        assertEquals(1, StickShaping.Shape(1, 0.08, 0), EPS);
        assertEquals(-1, StickShaping.Shape(-1, 0.08, 0), EPS);
        assertTrue(StickShaping.Shape(0.09, 0.08, 0) > 0);
    }

    @Test
    @DisplayName("curve: gentler in the middle, the ends are the same, never backward")
    void curve() {
        assertEquals(0.5, StickShaping.Shape(0.5, 0, 0), EPS);          // off: a straight line
        assertTrue(StickShaping.Shape(0.5, 0, 0.4) < 0.5);              // softer
        assertEquals(1, StickShaping.Shape(1, 0, 0.4), EPS);
        assertEquals(-1, StickShaping.Shape(-1, 0, 0.4), EPS);
        double last = 0;
        for (double v = 0; v <= 1.0001; v += 0.05) {
            double out = StickShaping.Shape(v, 0.08, 0.4);
            assertTrue(out >= last - EPS, "never goes down as the stick goes up");
            last = out;
        }
    }

    @Test
    @DisplayName("axis snap: nearly straight ahead drives dead straight; a real diagonal is untouched")
    void axisSnap() {
        double[] slip = StickShaping.AxisSnap(0.02, 1.0, 10);
        assertEquals(1.0, slip[1], EPS);
        assertTrue(Math.abs(slip[0]) < 0.001);
        double[] diagonal = StickShaping.AxisSnap(0.5, 1.0, 10);
        assertEquals(0.5, diagonal[0], EPS);
        assertEquals(1.0, diagonal[1], EPS);
        double[] sideways = StickShaping.AxisSnap(1.0, -0.03, 10);       // strafe with a slip in drive
        assertEquals(1.0, sideways[0], EPS);
        assertTrue(Math.abs(sideways[1]) < 0.003);
    }

    @Test
    @DisplayName("axis snap fades in: no jump at the edge, off at 0 degrees or a still stick")
    void axisSnapIsSmooth() {
        double edge = Math.tan(Math.toRadians(10));
        assertEquals(edge, StickShaping.AxisSnap(edge - 1e-9, 1, 10)[0], 1e-6);
        assertEquals(0.3, StickShaping.AxisSnap(0.3, 1, 0)[0], EPS);
        double[] still = StickShaping.AxisSnap(0, 0, 10);
        assertEquals(0, still[0], EPS);
        assertEquals(0, still[1], EPS);
    }

    @Test
    @DisplayName("squaring: half a push is a quarter, the ends stay, the sign stays, the curve is ignored")
    void squaring() {
        assertEquals(0.25, StickShaping.Shape(0.5, 0, 0.9, true), EPS);
        assertEquals(-0.25, StickShaping.Shape(-0.5, 0, 0.9, true), EPS);
        assertEquals(1, StickShaping.Shape(1, 0, 0, true), EPS);
        assertEquals(-1, StickShaping.Shape(-1, 0, 0, true), EPS);
        assertEquals(0, StickShaping.Shape(0.05, 0.08, 0, true), EPS);
        // With the deadzone stretched first: just past it is nearly nothing, not a jump.
        assertTrue(StickShaping.Shape(0.09, 0.08, 0, true) < 0.001);
    }
}

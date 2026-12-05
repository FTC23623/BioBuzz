package org.firstinspires.ftc.teamcode.objects;

/**
 * Softens the driver's sticks so a small slip of the thumb doesn't steer the robot. Three
 * separate fixes, each switched on or off in BotProperties:
 *
 * <ul>
 *   <li><b>Deadzone</b>: a stick pushed less than this does nothing. Past it, the push is
 *       stretched so it still reaches full at the end of the stick.
 *   <li><b>Curve</b>: small pushes do less than big ones, so careful driving is easy and
 *       full speed is still full.
 *   <li><b>Squaring</b>: the classic version of the curve. The stick is multiplied by its
 *       own size, keeping the sign: half a push is a quarter of the power. Stronger than the
 *       default curve, and it replaces it while on.
 *   <li><b>Axis snap</b>: pushing the left stick nearly straight up, down, left or right
 *       drives dead straight. The sideways part is faded out the closer to the axis, so
 *       there is no jump as the stick leaves it.
 * </ul>
 *
 * <p>No hardware here, so it can be tested on a laptop.
 */
public final class StickShaping {
    private StickShaping() {
    }

    /**
     * Deadzone, then curve, for one stick direction.
     *
     * @param value    the stick, -1 to 1
     * @param deadzone pushes under this count as 0. 0 = no deadzone.
     * @param curve    0 = straight line, 1 = a pure cube (very gentle at the start). In between blends.
     */
    public static double Shape(double value, double deadzone, double curve) {
        return Shape(value, deadzone, curve, false);
    }

    /**
     * The same, with {@code squared} true: the push is squared instead of curved (so
     * {@code curve} is ignored). 0.5 becomes 0.25, 1 stays 1, and the sign is kept.
     */
    public static double Shape(double value, double deadzone, double curve, boolean squared) {
        double size = Math.abs(value);
        if (size <= deadzone) {
            return 0;
        }
        // Stretch what is left so the end of the stick is still 1.
        double stretched = size;
        if (deadzone > 0 && deadzone < 1) {
            stretched = (size - deadzone) / (1 - deadzone);
        }
        if (squared) {
            return Math.signum(value) * stretched * stretched;
        }
        double blend = Math.max(0, Math.min(1, curve));
        double curved = (1 - blend) * stretched + blend * stretched * stretched * stretched;
        return Math.signum(value) * curved;
    }

    /**
     * Axis snap for the two directions of one stick. Returns the two values with the smaller
     * one faded toward 0 when the stick is within {@code snapDeg} degrees of an axis.
     *
     * <pre>
     *     snap 10 deg: (0.02, 1.0) -> about (0.00, 1.0)   a slip off straight ahead
     *                  (0.50, 1.0) -> (0.50, 1.0)          26 deg off: a real diagonal, untouched
     * </pre>
     *
     * @param snapDeg how close to an axis counts. 0 = off.
     * @return {x, y}
     */
    public static double[] AxisSnap(double x, double y, double snapDeg) {
        double ax = Math.abs(x);
        double ay = Math.abs(y);
        double big = Math.max(ax, ay);
        if (snapDeg <= 0 || big == 0) {
            return new double[] {x, y};
        }
        double offDeg = Math.toDegrees(Math.atan2(Math.min(ax, ay), big));
        if (offDeg >= snapDeg) {
            return new double[] {x, y};
        }
        // 0 right on the axis, 1 at the edge of the snap: continuous, so nothing jumps.
        double fade = (offDeg / snapDeg) * (offDeg / snapDeg);
        if (ax < ay) {
            return new double[] {x * fade, y};
        }
        return new double[] {x, y * fade};
    }
}

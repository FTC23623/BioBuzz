package org.firstinspires.ftc.teamcode.opMode;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Fixed launcher speeds for each launch spot, measured standing still with the RPM Survey
 * auto ({@link AutoRpmSurvey}). Every auto uses them, with nothing to add to its paths: a
 * drive that ends on one of these spots sets that spot's speeds as it starts, so the wheels
 * spin up on the way, and a launch on the spot keeps them. Anywhere else, the camera's
 * distance sets the speed as before.
 *
 * <p>Spots are BLUE field spots, like every FieldAuto path. Red uses the same numbers: its
 * field is the same turned half a turn. A spot counts when the robot is within
 * {@code autoFixedRpmRadiusIn} (3) inches of it. 0 for a launcher = the camera sets that one.
 *
 * <p>A new spot on comp day: add a line, with the same x and y as in the auto.
 * {@code autoFixedRpm = false} in BotProperties turns all of this off.
 */
public final class LaunchSpots {
    private LaunchSpots() {
    }

    /** One launch spot and its fixed speeds. */
    public static final class Spot {
        public final String name;
        public final double x;
        public final double y;
        public final double pollenRpm;
        public final double nectarRpm;

        public Spot(String name, double x, double y, double pollenRpm, double nectarRpm) {
            this.name = name;
            this.x = x;
            this.y = y;
            this.pollenRpm = pollenRpm;
            this.nectarRpm = nectarRpm;
        }
    }

    //                                 name                 x        y         pollen RPM  nectar RPM
    public static final List<Spot> SPOTS = Collections.unmodifiableList(Arrays.asList(
            new Spot("Garden launch 1",  41,      12,       0,          0),
            new Spot("Garden launch 2",  35.8914, 18.0748,  0,          0),
            new Spot("Launch 3",         31.3301, 120.7353, 0,          0),
            new Spot("Flower launch 2",  43.7238, 127,      0,          0),
            new Spot("Flower launch 1",  55,      129,      0,          0)));

    /** The nearest spot within radiusIn of (x, y) with a speed filled in, or null. */
    public static Spot Near(double x, double y, double radiusIn) {
        return Near(SPOTS, x, y, radiusIn);
    }

    /** The nearest spot within radiusIn of (x, y), speeds filled in or not, or null. For naming a spot. */
    public static Spot Nearest(double x, double y, double radiusIn) {
        return Near(SPOTS, x, y, radiusIn, false);
    }

    static Spot Near(List<Spot> spots, double x, double y, double radiusIn) {
        return Near(spots, x, y, radiusIn, true);
    }

    private static Spot Near(List<Spot> spots, double x, double y, double radiusIn, boolean needsSpeed) {
        Spot best = null;
        double bestIn = radiusIn;
        for (Spot spot : spots) {
            double away = Math.hypot(spot.x - x, spot.y - y);
            boolean hasSpeed = spot.pollenRpm > 0 || spot.nectarRpm > 0;
            if ((hasSpeed || !needsSpeed) && away <= bestIn) {
                best = spot;
                bestIn = away;
            }
        }
        return best;
    }
}

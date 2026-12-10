package org.firstinspires.ftc.teamcode.opMode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import java.util.ArrayList;
import java.util.List;

/**
 * A flower side auto drawn in the Pedro Pathing Visualizer (visualizer.pedropathing.com). Its
 * spots are FIELD spots, copied straight from the visualizer, not measured from the start.
 * See {@link FieldAuto}.
 *
 * <p>To build the route:
 * <ol>
 *   <li>Draw it in the visualizer on the BIOBUZZ field, for BLUE.
 *   <li>Copy the visualizer's start point into {@link #START}. This is the one number the
 *       auto can't work out by itself.
 *   <li>Copy its poses and paths into {@link #BuildPaths()}, and add the stops between
 *       them: LAUNCH, FLOWER, INTAKE_ON, INTAKE_OFF, CHECK_TIPPED and the IF steps.
 * </ol>
 *
 * <p>The route (coach, 2026-12-08):
 * <ol>
 *   <li>start, then go to launch 3,
 *   <li>wait for the flower side to tip up (or {@code autoFlowerSideWaitSeconds}), then launch,
 *   <li>work the home flower with the intake on,
 *   <li>back to launch 3 and launch,
 *   <li>home left, intake on, for the human player's nectar,
 *   <li>once fed and the flower side is up (at the latest with 7 seconds left): launch 3,
 *       launch the nectar and back to home left. Flower side down: stay at home left.
 * </ol>
 */
// Group "Auto" (it reads the alliance magnet), like the others. At the end it picks HyDrive.
@Autonomous(name = "Auto: " + AutoStrategyF.NAME, group = "Auto", preselectTeleOp = HyDrive.NAME)
public class AutoStrategyF extends FieldAuto {
    /** The auto's name. On the Driver Station: "Auto: ", "Blue: " or "Red: " in front. */
    public static final String NAME = "Flower Side F";

    /**
     * PROVIDE THIS: where the robot starts, from the visualizer (blue): x, y in inches,
     * heading in degrees. This one is the flower side start the other autos use: front against
     * the top wall, center 9 in off it.
     */
    static final Pose START = PoseFactory.degrees().of(62, 132.5, 90);

    @Override
    protected Pose FieldStart() {
        return START;
    }

    /**
     * The robot's front (the intake) points to the driver's LEFT (90), at the flower side, like
     * every flower side auto. Seen from the driver, NOT the field heading in START. Change it
     * only if START faces a different way.
     */
    @Override
    protected double StartFacingDeg() {
        return 90;
    }

    @Override
    protected List<Path> BuildPaths() {
        PoseFactory poseFactory = PoseFactory.degrees();

        // Field spots: x, y in inches, heading in degrees.
        Pose launchSpot3 = poseFactory.of(31.3301, 118.7353, 127);
        Pose homeFlowerPickup = poseFactory.of(46.4065, 127, 90);
        // Home left: the loading zone, the intake facing the drivers (180). The same pose as Auto G's.
        Pose homeLeft = poseFactory.of(15.1484, 114.7445, 180);

        // Off the wall facing 90 for the first 30%, then turn: turning against the top wall
        // would catch a corner on it.
        Path toLaunchSpot3Path = line(START, launchSpot3).heading(Interpolator.piecewise().until(0.3, Interpolator.constant(START)).until(1, Interpolator.linear(START, launchSpot3)));
        Path toHomeFlowerPath = line(launchSpot3, homeFlowerPickup).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot3, homeFlowerPickup)));
        Path backToLaunchSpot3Path = line(homeFlowerPickup, launchSpot3).heading(Interpolator.piecewise().until(1, Interpolator.linear(homeFlowerPickup, launchSpot3)));
        Path toHomeLeftPath = line(launchSpot3, homeLeft).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot3, homeLeft)));
        Path homeToLaunchSpot3Path = line(homeLeft, launchSpot3).heading(Interpolator.piecewise().until(1, Interpolator.linear(homeLeft, launchSpot3)));
        Path backHomeLeftPath = line(launchSpot3, homeLeft).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot3, homeLeft)));

        List<Path> paths = new ArrayList<>();
        paths.add(toLaunchSpot3Path);
        paths.add(WAIT_FOR_FLOWER_SIDE_UP);   // gives up after autoFlowerSideWaitSeconds
        paths.add(LAUNCH_WHEN_TAG_SEEN);
        paths.add(INTAKE_ON);
        paths.add(toHomeFlowerPath);
        paths.add(FLOWER);
        paths.add(backToLaunchSpot3Path);
        paths.add(INTAKE_OFF);
        paths.add(LAUNCH_UNTIL_EMPTY);
        paths.add(INTAKE_ON);   // always on the way home: start TeleOp loaded
        paths.add(toHomeLeftPath);   // the human player feeds nectar here
        // Go as soon as we are fed and the flower side is up; at the latest with 7 s left.
        paths.add(WAIT_FOR_FED_FLOWER_SIDE_UP);
        paths.add(IF_FLOWER_SIDE_UP);
        paths.add(homeToLaunchSpot3Path);
        paths.add(DEAD_HEADING);   // nectar now: no pollen offset
        paths.add(LAUNCH_UNTIL_EMPTY);
        paths.add(backHomeLeftPath);
        paths.add(END_IF);
        // Flower side down (or nothing seen): the robot just stays at home left.
        return paths;
    }
}

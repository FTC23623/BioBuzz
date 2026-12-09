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
 * <p>Right now it only backs 12 inches off the wall, so there is something to run.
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

        // Field spots from the visualizer: x, y in inches, heading in degrees.
        Pose offTheWall = poseFactory.of(55, 129, 95);
        Pose homeFlowerPickup = poseFactory.of(46.4065, 126, 90);
        // Home left: the loading zone, the intake facing the drivers (180). The same pose as Auto G's.
        Pose homeLeft = poseFactory.of(15.1484, 117.7445, 180);


        Path offTheWallPath = line(START, offTheWall).heading(Interpolator.piecewise().until(1, Interpolator.linear(START, offTheWall)));
        Path homeFlowerPickupPath = line(offTheWall, homeFlowerPickup).heading(Interpolator.piecewise().until(1, Interpolator.linear(offTheWall, homeFlowerPickup)));
        Path secondLaunchPath = line(homeFlowerPickup, offTheWall).heading(Interpolator.piecewise().until(1, Interpolator.linear(homeFlowerPickup, offTheWall)));
        Path secondLaunchToHome = line(offTheWall, homeLeft).heading(Interpolator.piecewise().until(1, Interpolator.linear(offTheWall, homeLeft)));

        // ---- Flower side never came up: through the hive to the garden side and back --------
        // The same spots as Auto G's. The robot faces 270 the whole way through the hive.
        Pose launchSpot2 = poseFactory.of(35.8914, 18.0748, 245);
        Pose hiveGardenEnd = poseFactory.of(58.8007, 42.318, 270);
        Pose hiveFlowerEnd = poseFactory.of(58.5284, 99.9062, 270);
        Pose launchSpot3 = poseFactory.of(31.3301, 120.7353, 120);

        Path toHivePath = line(offTheWall, hiveFlowerEnd).heading(Interpolator.piecewise().until(1, Interpolator.linear(offTheWall, hiveFlowerEnd)));
        Path hiveToGardenPath = line(hiveFlowerEnd, hiveGardenEnd).constant(hiveGardenEnd);
        Path toLaunchSpot2Path = line(hiveGardenEnd, launchSpot2).heading(Interpolator.piecewise().until(1, Interpolator.linear(hiveGardenEnd, launchSpot2)));
        Path backToHivePath = line(launchSpot2, hiveGardenEnd).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot2, hiveGardenEnd)));
        Path hiveToFlowerSidePath = line(hiveGardenEnd, hiveFlowerEnd).constant(hiveFlowerEnd);
        Path hiveToFlowerPath = line(hiveFlowerEnd, homeFlowerPickup).heading(Interpolator.piecewise().until(1, Interpolator.linear(hiveFlowerEnd, homeFlowerPickup)));
        Path toLaunchSpot3Path = line(homeFlowerPickup, launchSpot3).heading(Interpolator.piecewise().until(1, Interpolator.linear(homeFlowerPickup, launchSpot3)));
        Path launchSpot3ToHomePath = line(launchSpot3, homeLeft).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot3, homeLeft)));

        List<Path> paths = new ArrayList<>();
        paths.add(offTheWallPath);
        paths.add(WAIT_FOR_FLOWER_SIDE_UP);
        paths.add(IF_FLOWER_SIDE_UP);
        paths.add(LAUNCH_WHEN_TAG_SEEN);
        paths.add(INTAKE_ON);
        paths.add(homeFlowerPickupPath);
        paths.add(FLOWER);
        paths.add(secondLaunchPath);
        paths.add(INTAKE_OFF);
        paths.add(LAUNCH_UNTIL_EMPTY);
        paths.add(INTAKE_ON);   // always on the way home: start TeleOp loaded
        paths.add(secondLaunchToHome);
        paths.add(IF_NOT_TIPPED);
        paths.add(toHivePath);
        paths.add(hiveToGardenPath);
        paths.add(toLaunchSpot2Path);
        paths.add(LAUNCH_UNTIL_EMPTY);
        paths.add(backToHivePath);
        paths.add(hiveToFlowerSidePath);
        paths.add(INTAKE_ON);
        paths.add(hiveToFlowerPath);
        paths.add(FLOWER);
        paths.add(toLaunchSpot3Path);
        paths.add(INTAKE_OFF);
        paths.add(LAUNCH_UNTIL_EMPTY);
        paths.add(INTAKE_ON);   // always on the way home: start TeleOp loaded
        paths.add(launchSpot3ToHomePath);
        paths.add(END_IF);
        return paths;
    }
}

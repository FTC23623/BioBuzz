package org.firstinspires.ftc.teamcode.opMode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import java.util.ArrayList;
import java.util.List;

/**
 * {@link AutoStrategyG} without crossing the field, for a strong alliance partner who works
 * the flower side. The garden corner first, the garden flower after the hive tips back.
 *
 * <ol>
 *   <li>launch, then sweep the garden row into the corner,
 *   <li>go to launch spot 1 and wait for the partner to tip the garden side back up,
 *   <li>launch what we hold, then work the garden flower,
 *   <li>come back to launch spot 1 and launch,
 *   <li>park at home right.
 * </ol>
 *
 * <p>If the garden side never comes up, it gives up with {@code autoTipAgainSecondsLeft}
 * left, drives through the hive, launches on the flower side and parks at home right.
 */
@Autonomous(name = "Auto: " + AutoStrategyH.NAME, group = "Auto", preselectTeleOp = HyDrive.NAME)
public class AutoStrategyH extends FieldAuto {
    /** The auto's name. On the Driver Station: "Auto: ", "Blue: " or "Red: " in front. */
    public static final String NAME = "Garden Side H";

    /** Where the robot starts (blue): the same spot as Auto G. */
    static final Pose START = AutoStrategyG.START;

    @Override
    protected Pose FieldStart() {
        return START;
    }

    /** The intake points to the driver's RIGHT, like every garden side auto. */
    @Override
    protected double StartFacingDeg() {
        return -90;
    }

    @Override
    protected List<Path> BuildPaths() {
        PoseFactory poseFactory = PoseFactory.degrees();

        // Field spots, the same as Auto G's: x, y in inches, heading in degrees.
        Pose launchSpot1 = poseFactory.of(41, 12, 251);
        Pose launchSpot1Segment1Start = poseFactory.of(41, 12, 270);
        Pose gardenFlowerPickup = poseFactory.of(12.5, 46.8224, 180);
        Pose gardenFlowerPickupIntake = poseFactory.of(11.5, 46.8224, 180);
        Pose tipDetectSpot = poseFactory.of(22.0341, 46.9085, 180);
        // Home right: in the loading zone, 19 in closer to the garden than G's home left.
        Pose homeRight = poseFactory.of(15.1484, 95.7445, 180);

        // The garden sweep. The robot faces 180 with its left side on the bottom wall.
        double gardenCenterY = botProperties.frameWidthIn / 2;
        double gardenCenterX = botProperties.frameLengthIn / 2;
        Pose gardenRunUp = poseFactory.of(
                gardenCenterX + AutoStrategyG.GARDEN_ROW_IN + AutoStrategyG.GARDEN_RUN_UP_IN, gardenCenterY, 180);
        Pose gardenCorner = poseFactory.of(gardenCenterX - AutoStrategyG.GARDEN_PUSH_IN, gardenCenterY, 180);
        // Turn to 180 here, far enough off the wall, on the way to the run-up.
        Pose sweepTurnSpot = poseFactory.of(40, 14, 180);

        Path launchSpot1Path = line(START, launchSpot1).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot1Segment1Start, launchSpot1)));
        Path gardenFlowerPickupPath = line(launchSpot1, gardenFlowerPickup).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(launchSpot1, gardenFlowerPickup)).until(1, Interpolator.linear(gardenFlowerPickup, gardenFlowerPickup)));
        Path gardenFlowerPickupIntakePath = line(gardenFlowerPickup, gardenFlowerPickupIntake).constant(gardenFlowerPickupIntake);
        Path tipDetectSpotPath = line(gardenFlowerPickup, tipDetectSpot).constant(tipDetectSpot);
        Path flowerToLaunchPath = line(tipDetectSpot, launchSpot1).heading(Interpolator.piecewise().until(1, Interpolator.linear(tipDetectSpot, launchSpot1)));
        Path sweepTurnPath = line(launchSpot1, sweepTurnSpot).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot1, sweepTurnSpot)));
        Path gardenRunUpPath = line(sweepTurnSpot, gardenRunUp).constant(gardenRunUp);
        Path gardenSweepPath = line(gardenRunUp, gardenCorner).constant(gardenCorner);
        // All garden side launches are at launch 1: the camera reads the tip better from there
        // than from launch 2 (2026-12-08). Out of the corner on a curve that rises off the
        // wall (about 15 in) before it turns, facing 180 for the first 40%.
        Pose cornerCurve = poseFactory.of(36, 22, 180);
        Path cornerToLaunchPath = curve(gardenCorner, cornerCurve, launchSpot1).heading(Interpolator.piecewise().until(0.4, Interpolator.constant(gardenCorner)).until(1, Interpolator.linear(gardenCorner, launchSpot1)));
        Path homePath = line(launchSpot1, homeRight).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot1, homeRight)));

        List<Path> pathsList = new ArrayList<>();
        pathsList.add(launchSpot1Path);
        pathsList.add(LAUNCH_UNTIL_EMPTY);
        pathsList.add(sweepTurnPath);
        pathsList.add(gardenRunUpPath);
        pathsList.add(INTAKE_ON);
        pathsList.add(gardenSweepPath);
        pathsList.add(FLOWER_DWELL);
        pathsList.add(cornerToLaunchPath);
        pathsList.add(INTAKE_OFF);
        // TODOO: Need to redo tip detection before WAIT_FOR_GARDEN_SIDE_UP
        pathsList.add(WAIT_FOR_GARDEN_SIDE_UP);   // the partner tips it back
        pathsList.add(IF_GARDEN_SIDE_UP);
        pathsList.add(LAUNCH_UNTIL_EMPTY);   // empty first, so there is room for the flower
        pathsList.add(INTAKE_ON);
        pathsList.add(FLOWER_OUT);
        pathsList.add(gardenFlowerPickupPath);
        pathsList.add(gardenFlowerPickupIntakePath);
        pathsList.add(DWELL(botProperties.autoGardenFlowerDwellSeconds));   // intake on the flower
        pathsList.add(tipDetectSpotPath);
        pathsList.add(FLOWER_IN);
        pathsList.add(INTAKE_OFF);
        pathsList.add(flowerToLaunchPath);
        pathsList.add(LOOK_BEFORE_GARDEN_LAUNCH);   // tipped away again: keep the balls
        pathsList.add(LAUNCH_UNTIL_EMPTY);
        pathsList.add(INTAKE_ON);   // always on the way home: start TeleOp loaded
        pathsList.add(homePath);
        pathsList.add(IF_NOT_TIPPED);
        AddTimeoutSteps(pathsList, poseFactory, launchSpot1, homeRight);
        pathsList.add(END_IF);

        return pathsList;
    }

    /**
     * What runs when the garden side never came up (the steps under IF_NOT_TIPPED), from launch
     * spot 1: through the hive to launch on the flower side, then park at home right. Like G it
     * drives the hive backward, facing 270. {@link AutoStrategyHOuterHive} changes this to go
     * around the outside of the hive instead.
     */
    protected void AddTimeoutSteps(List<Path> pathsList, PoseFactory poseFactory, Pose launchSpot1, Pose homeRight) {
        // The spots are Auto G's.
        Pose hiveGardenEnd = poseFactory.of(58.8007, 42.318, 270);
        Pose hiveFlowerEnd = poseFactory.of(58.5284, 99.9062, 270);
        Pose flowerSideLaunch = poseFactory.of(43.7238, 125, 111);
        Path toHivePath = line(launchSpot1, hiveGardenEnd).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot1, hiveGardenEnd)));
        Path throughHivePath = line(hiveGardenEnd, hiveFlowerEnd).constant(hiveFlowerEnd);
        Path toFlowerSideLaunchPath = line(hiveFlowerEnd, flowerSideLaunch).heading(Interpolator.piecewise().until(1, Interpolator.linear(hiveFlowerEnd, flowerSideLaunch)));
        Path flowerSideHomePath = line(flowerSideLaunch, homeRight).heading(Interpolator.piecewise().until(1, Interpolator.linear(flowerSideLaunch, homeRight)));

        pathsList.add(toHivePath);
        pathsList.add(throughHivePath);
        pathsList.add(toFlowerSideLaunchPath);
        pathsList.add(LOOK_BEFORE_FLOWER_LAUNCH);
        pathsList.add(LAUNCH_UNTIL_EMPTY);
        pathsList.add(INTAKE_ON);
        pathsList.add(flowerSideHomePath);
    }
}

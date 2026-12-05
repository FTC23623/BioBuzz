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
 * {@link AutoStrategyH} with the two pickups swapped: the garden corner first, the garden
 * flower after the hive tips back.
 *
 * <ol>
 *   <li>launch, then sweep the garden row into the corner,
 *   <li>go to launch spot 2 and wait for the partner to tip the garden side back up,
 *   <li>launch what we hold, then work the garden flower,
 *   <li>come back to launch spot 2 and launch,
 *   <li>park at home right.
 * </ol>
 *
 * <p>If the garden side never comes up, it gives up with
 * {@code autoTipAgainSecondsLeft} left and just parks.
 */
@Autonomous(name = "Auto: " + AutoStrategyI.NAME, group = "Auto", preselectTeleOp = HyDrive.NAME)
public class AutoStrategyI extends FieldAuto {
    /** The auto's name. On the Driver Station: "Auto: ", "Blue: " or "Red: " in front. */
    public static final String NAME = "Garden Side I";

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
        Pose launchSpot1 = poseFactory.of(41, 12, 250);
        Pose launchSpot1Segment1Start = poseFactory.of(41, 12, 270);
        Pose gardenFlowerPickup = poseFactory.of(13, 46.8224, 180);
        Pose gardenFlowerPickupIntake = poseFactory.of(11, 46.8224, 180);
        Pose tipDetectSpot = poseFactory.of(22.0341, 46.9085, 180);
        // Launch spot 2: the garden side one (G's bLaunchSpot2).
        Pose launchSpot2 = poseFactory.of(35.8914, 18.0748, 245);
        Pose launchSpot2TurnStart = poseFactory.of(35.8914, 18.0748, 180);
        // Home right: in the loading zone, 24 in closer to the garden than G's home left.
        Pose homeRight = poseFactory.of(15.1484, 93.7445, 180);

        // The garden sweep. The robot faces 180 with its left side on the bottom wall.
        double gardenCenterY = botProperties.frameWidthIn / 2;
        double gardenCenterX = botProperties.frameLengthIn / 2;
        Pose gardenRunUp = poseFactory.of(
                gardenCenterX + AutoStrategyG.GARDEN_ROW_IN + AutoStrategyG.GARDEN_RUN_UP_IN, gardenCenterY, 180);
        Pose gardenCorner = poseFactory.of(gardenCenterX, gardenCenterY, 180);
        // Turn to 180 here, far enough off the wall, on the way to the run-up.
        Pose sweepTurnSpot = poseFactory.of(40, 14, 180);

        Path launchSpot1Path = line(START, launchSpot1).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot1Segment1Start, launchSpot1)));
        Path gardenFlowerPickupPath = line(launchSpot2, gardenFlowerPickup).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(launchSpot2, gardenFlowerPickup)).until(1, Interpolator.linear(gardenFlowerPickup, gardenFlowerPickup)));
        Path gardenFlowerPickupIntakePath = line(gardenFlowerPickup, gardenFlowerPickupIntake).constant(gardenFlowerPickupIntake);
        Path tipDetectSpotPath = line(gardenFlowerPickup, tipDetectSpot).constant(tipDetectSpot);
        Path flowerToLaunchPath = line(tipDetectSpot, launchSpot2).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot2TurnStart, launchSpot2)));
        Path sweepTurnPath = line(launchSpot1, sweepTurnSpot).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot1, sweepTurnSpot)));
        Path gardenRunUpPath = line(sweepTurnSpot, gardenRunUp).constant(gardenRunUp);
        Path gardenSweepPath = line(gardenRunUp, gardenCorner).constant(gardenCorner);
        // Back out of the corner facing 180 for 40%, then turn.
        Path cornerToLaunchPath = line(gardenCorner, launchSpot2).heading(Interpolator.piecewise().until(0.4, Interpolator.constant(gardenCorner)).until(1, Interpolator.linear(gardenCorner, launchSpot2)));
        Path homePath = line(launchSpot2, homeRight).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot2, homeRight)));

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
        pathsList.add(WAIT_FOR_GARDEN_SIDE_UP);   // the partner tips it back
        pathsList.add(IF_GARDEN_SIDE_UP);
        pathsList.add(LAUNCH_UNTIL_EMPTY);   // empty first, so there is room for the flower
        pathsList.add(INTAKE_ON);
        pathsList.add(FLOWER_OUT);
        pathsList.add(gardenFlowerPickupPath);
        pathsList.add(gardenFlowerPickupIntakePath);
        pathsList.add(FLOWER_DWELL);
        pathsList.add(tipDetectSpotPath);
        pathsList.add(FLOWER_IN);
        pathsList.add(INTAKE_OFF);
        pathsList.add(flowerToLaunchPath);
        pathsList.add(LAUNCH_UNTIL_EMPTY);
        pathsList.add(END_IF);
        // Both ways are at launch spot 2 here.
        pathsList.add(homePath);

        return pathsList;
    }
}

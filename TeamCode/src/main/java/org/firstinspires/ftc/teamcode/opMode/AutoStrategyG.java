package org.firstinspires.ftc.teamcode.opMode;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import java.util.ArrayList;
import java.util.List;

/**
 * A garden side auto drawn in the Pedro Pathing Visualizer (visualizer.pedropathing.com). Its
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
@Autonomous(name = "Auto: " + AutoStrategyG.NAME, group = "Auto", preselectTeleOp = HyDrive.NAME)
public class AutoStrategyG extends FieldAuto {
    /** The auto's name. On the Driver Station: "Auto: ", "Blue: " or "Red: " in front. */
    public static final String NAME = "Garden Side G";

    /**
     * PROVIDE THIS: where the robot starts, from the visualizer (blue): x, y in inches,
     * heading in degrees. This one is the garden side start the other autos use: front against
     * the bottom wall, center 9 in off it.
     */
    static final Pose START = PoseFactory.degrees().of(53, 9, 270);

    /**
     * Garden pickup (not in the route yet): how long the row of four pollen is along the bottom
     * wall, in inches. A PLACEHOLDER: measure the real row, with the real pollen (the manual
     * gives the pollen size and the garden layout).
     */
    static final double GARDEN_ROW_IN = 20;
    /** Garden pickup: how far before the first pollen the sweep starts, in inches, to be at speed. */
    static final double GARDEN_RUN_UP_IN = 6;
    /**
     * Garden pickup: how far PAST the worked-out corner the sweep aims, in inches, toward the
     * x = 0 wall (coach, 2026-12-05). The wall may stop the robot first.
     */
    static final double GARDEN_PUSH_IN = 3;

    @Override
    protected Pose FieldStart() {
        return START;
    }

    /**
     * The robot's front (the intake) points to the driver's RIGHT (-90), at the garden side, like
     * every garden side auto. Seen from the driver, NOT the field heading in START. Change it
     * only if START faces a different way.
     */
    @Override
    protected double StartFacingDeg() {
        return -90;
    }

    @Override
    protected List<Path> BuildPaths() {
        PoseFactory poseFactory = PoseFactory.degrees();

        // Field spots from the visualizer: x, y in inches, heading in degrees.
        Pose launchSpot1 = poseFactory.of(41, 12, 251);
        Pose launchSpot1Segment1Start = poseFactory.of(41, 12, 270);
        Pose launchSpot1Segment1End = poseFactory.of(41, 12, 251);
        Pose gardenFlowerPickup = poseFactory.of(12.5, 46.8224, 180);
        Pose gardenFlowerPickupIntake = poseFactory.of(11.5, 46.8224, 180);
        Pose gardenFlowerPickupSegment1Start = poseFactory.of(12.5, 46.8224, 270);
        Pose gardenFlowerPickupSegment1End = poseFactory.of(12.5, 46.8224, 180);
        Pose gardenFlowerPickupSegment2Start = poseFactory.of(12.5, 46.8224, 180);
        Pose gardenFlowerPickupSegment2End = poseFactory.of(12.5, 46.8224, 180);
        Pose tipDetectSpot = poseFactory.of(22.0341, 46.9085, 180);
        Pose launchSpot2 = poseFactory.of(43.7238, 125, 111);
        Pose launchSpot2Segment1Start = poseFactory.of(43.7238, 125, 180);
        Pose launchSpot2Segment1End = poseFactory.of(43.7238, 125, 65);
        Pose launchSpot2Segment2Start = poseFactory.of(43.7238, 125, 65);
        Pose launchSpot2Segment2End = poseFactory.of(43.7238, 125, 111);
        Pose homeFlowerPickup = poseFactory.of(46.4065, 127, 90);
        Pose homeFlowerPickupSegment1Start = poseFactory.of(46.4065, 127, 95);
        Pose homeFlowerPickupSegment1End = poseFactory.of(46.4065, 127, 90);
        Pose launchSpot3 = poseFactory.of(31.3301, 118.7353, 127);
        Pose launchSpot3Segment1Start = poseFactory.of(31.3301, 118.7353, 90);
        Pose launchSpot3Segment1End = poseFactory.of(31.3301, 118.7353, 127);
        // Home left: in the loading zone, the intake faces 180, toward the drivers (the x = 0 wall),
        // where the human player is. Both branches park here, and Auto F uses the same pose. Left
        // is the drivers' left looking at the field (up the wall). If the human player is on the
        // other side, change the 180.
        Pose homeLeft = poseFactory.of(15.1484, 114.7445, 180);
        // Home right: the drivers' right end of the loading zone, 19 in closer to the garden (down
        // the x = 0 wall). NOT USED YET.
        Pose homeRight = poseFactory.of(homeLeft.x(), homeLeft.y() - 19, 180);

        Pose bLaunchSpot2 = poseFactory.of(35.8914, 18.0748, 245);
        Pose bLaunchSpot2Segment1Start = poseFactory.of(35.8914, 18.0748, 180);
        Pose bLaunchSpot2Segment1End = poseFactory.of(35.8914, 18.0748, 245);
        Pose bHiveTunnelStart = poseFactory.of(58.8007, 42.318, 270);
        Pose bHiveTunnelStartSegment1Start = poseFactory.of(58.8007, 42.318, 245);
        Pose bHiveTunnelStartSegment1End = poseFactory.of(58.8007, 42.318, 270);
        Pose bHiveTunnelEnd = poseFactory.of(58.5284, 99.9062, -90);
        Pose bHiveTunnelEndSegment1Heading = poseFactory.of(58.5284, 99.9062, 270);
        Pose bFlowerPickup = poseFactory.of(46.8224, 128, 270);
        Pose bLauchSpot3 = poseFactory.of(33.3954, 117.2938, 300);
        Pose bLauchSpot3Segment1Start = poseFactory.of(33.3954, 117.2938, 270);
        Pose bLauchSpot3Segment1End = poseFactory.of(33.3954, 117.2938, 300);

        // ---- Garden pickup: poses only, NOT in pathsList yet ----------------------------------
        // The garden is the corner (0, 0): four pollen in a row along the bottom wall. Pinpoint
        // is the robot's CENTER, so the robot has to stop short of the corner by half its own
        // size. Facing the drivers (180, toward the x = 0 wall), the robot's LEFT side is toward
        // the bottom wall, so:
        //   y = half the frame width   -> left side touching the bottom wall
        //   x = half the frame length  -> the intake touching the x = 0 wall (the corner)
        double gardenCenterY = botProperties.frameWidthIn / 2;
        double gardenCenterX = botProperties.frameLengthIn / 2;
        // Where the sweep starts: a run-up before the first pollen, then the row's length.
        Pose gardenRunUp = poseFactory.of(gardenCenterX + GARDEN_ROW_IN + GARDEN_RUN_UP_IN, gardenCenterY, 180);
        // Where it ends: the corner, as far in as the robot's center can go.
        Pose gardenCorner = poseFactory.of(gardenCenterX, gardenCenterY, 180);
        //
        // The steps it would add (from whatever spot comes before it, called "from" here):
        //   Path toGardenRunUp = line(from, gardenRunUp)
        //           .heading(Interpolator.piecewise().until(1, Interpolator.linear(from, gardenRunUp)));
        //       turns to face 180 on the way, and arrives with its left side on the wall
        //   Path gardenSweepPath = line(gardenRunUp, gardenCorner).constant(gardenCorner);
        //       straight forward along the wall, no turning
        //
        //   pathsList.add(toGardenRunUp);
        //   pathsList.add(INTAKE_ON);          // roller and transfer on BEFORE the first pollen
        //   pathsList.add(gardenSweepPath);    // drive forward to the corner, taking the row in
        //   pathsList.add(FLOWER_DWELL);       // a moment in the corner for the last pollen
        //   pathsList.add(INTAKE_OFF);         // or leave it on if a launch comes next

        Path launchSpot1Path = line(START, launchSpot1).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot1Segment1Start, launchSpot1Segment1End)));
        Path gardenFlowerPickupPath = line(launchSpot1, gardenFlowerPickup).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(gardenFlowerPickupSegment1Start, gardenFlowerPickupSegment1End)).until(1, Interpolator.linear(gardenFlowerPickupSegment2Start, gardenFlowerPickupSegment2End)));
        Path gardenFlowerPickupIntakePath = line(gardenFlowerPickup, gardenFlowerPickupIntake).constant(gardenFlowerPickupIntake);
        Path tipDetectSpotPath = line(gardenFlowerPickup, tipDetectSpot).constant(tipDetectSpot);
        Path launchSpot2Path = line(tipDetectSpot, launchSpot2).heading(Interpolator.piecewise().until(0.25, Interpolator.linear(launchSpot2Segment1Start, launchSpot2Segment1End)).until(1, Interpolator.linear(launchSpot2Segment2Start, launchSpot2Segment2End)));
        Path homeFlowerPickupPath = line(launchSpot2, homeFlowerPickup).heading(Interpolator.piecewise().until(1, Interpolator.linear(homeFlowerPickupSegment1Start, homeFlowerPickupSegment1End)));
        Path launchSpot3Path = line(homeFlowerPickup, launchSpot3).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot3Segment1Start, launchSpot3Segment1End)));
        // Each branch parks from where IT ended: launchSpot3 for flower side up, bLauchSpot3 for garden side up.
        Path homePath = line(launchSpot3, homeLeft).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot3, homeLeft)));
        Path bHomePath = line(bLauchSpot3, homeLeft).heading(Interpolator.piecewise().until(1, Interpolator.linear(bLauchSpot3, homeLeft)));
        // Flower side up, with 7 s left: out from home to launch spot 3 for one more launch, and back.
        // First, once the wait is up: autoHomeNudgeIn (3) closer to the human player, still facing them.
        Pose homeCloser = poseFactory.of(homeLeft.x() - botProperties.autoHomeNudgeIn, homeLeft.y(), 180);
        Path homeNudgePath = line(homeLeft, homeCloser).constant(homeCloser);
        Path homeToLaunchPath = line(homeCloser, launchSpot3).heading(Interpolator.piecewise().until(1, Interpolator.linear(homeCloser, launchSpot3)));
        Path launchToHomePath = line(launchSpot3, homeLeft).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot3, homeLeft)));

        // ---- PARK HOME RIGHT instead of home left ----------------------------------------------
        // Uncomment ALL six lines below together. They move both parks, and the human player
        // part at the end, to homeRight.
        // homePath = line(launchSpot3, homeRight).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot3, homeRight)));
        // bHomePath = line(bLauchSpot3, homeRight).heading(Interpolator.piecewise().until(1, Interpolator.linear(bLauchSpot3, homeRight)));
        // homeCloser = poseFactory.of(homeRight.x() - botProperties.autoHomeNudgeIn, homeRight.y(), 180);
        // homeNudgePath = line(homeRight, homeCloser).constant(homeCloser);
        // homeToLaunchPath = line(homeCloser, launchSpot3).heading(Interpolator.piecewise().until(1, Interpolator.linear(homeCloser, launchSpot3)));
        // launchToHomePath = line(launchSpot3, homeRight).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot3, homeRight)));


        Path bLaunchSpot2Path = line(tipDetectSpot, bLaunchSpot2).heading(Interpolator.piecewise().until(1, Interpolator.linear(bLaunchSpot2Segment1Start, bLaunchSpot2Segment1End)));

        Path bHiveTunnelStartPath = line(bLaunchSpot2, bHiveTunnelStart).heading(Interpolator.piecewise().until(1, Interpolator.linear(bHiveTunnelStartSegment1Start, bHiveTunnelStartSegment1End)));

        Path bHiveTunnelEndPath = line(bHiveTunnelStart, bHiveTunnelEnd).heading(Interpolator.piecewise().until(1, Interpolator.constant(bHiveTunnelEndSegment1Heading)));

        Path bFlowerPickupPath = line(bHiveTunnelEnd, homeFlowerPickup).heading(Interpolator.piecewise().until(1, Interpolator.linear(bHiveTunnelEnd, homeFlowerPickup)));

        Path bLauchSpot3Path = line(homeFlowerPickup, launchSpot3).heading(Interpolator.piecewise().until(1, Interpolator.linear(homeFlowerPickup, launchSpot3)));

        Path noTipHomePath = line(bLaunchSpot2, homeLeft).heading(Interpolator.piecewise().until(1, Interpolator.linear(bLaunchSpot2, homeLeft)));

        List<Path> pathsList = new ArrayList<>();
        pathsList.add(launchSpot1Path);
        pathsList.add(LAUNCH_UNTIL_EMPTY);
        pathsList.add(INTAKE_ON);
        pathsList.add(FLOWER_OUT);
        pathsList.add(gardenFlowerPickupPath);
        pathsList.add(gardenFlowerPickupIntakePath);
        pathsList.add(DWELL(botProperties.autoGardenFlowerDwellSeconds));   // intake on the flower
        pathsList.add(tipDetectSpotPath);
        pathsList.add(FLOWER_IN);
        pathsList.add(INTAKE_OFF);
        pathsList.add(WAIT_FOR_TIP);     // watch the hive up to autoTipWaitSeconds: has it tipped
        pathsList.add(IF_FLOWER_SIDE_UP);
        pathsList.add(launchSpot2Path);
        pathsList.add(LAUNCH);
        pathsList.add(INTAKE_ON);
        pathsList.add(homeFlowerPickupPath);
        pathsList.add(FLOWER);
        pathsList.add(INTAKE_OFF);
        pathsList.add(launchSpot3Path);
        pathsList.add(LAUNCH_UNTIL_EMPTY);
        pathsList.add(INTAKE_ON);   // always on the way home: start TeleOp loaded
        pathsList.add(homePath);
        pathsList.add(IF_GARDEN_SIDE_UP);
        pathsList.add(bLaunchSpot2Path);
        pathsList.add(LAUNCH_UNTIL_EMPTY);
        pathsList.add(bHiveTunnelStartPath);
        pathsList.add(bHiveTunnelEndPath);
        pathsList.add(INTAKE_ON);
        pathsList.add(bFlowerPickupPath);
        pathsList.add(FLOWER);
        pathsList.add(bLauchSpot3Path);
        pathsList.add(INTAKE_OFF);
        pathsList.add(LAUNCH_UNTIL_EMPTY);
        pathsList.add(INTAKE_ON);   // always on the way home: start TeleOp loaded
        pathsList.add(bHomePath);
        pathsList.add(IF_NOT_TIPPED);
        // No tip seen in time: launch on the garden side ourselves, then home up the
        // drivers' side, clear of the hive.
        pathsList.add(bLaunchSpot2Path);
        pathsList.add(LAUNCH_UNTIL_EMPTY);
        pathsList.add(INTAKE_ON);
        pathsList.add(noTipHomePath);
        pathsList.add(END_IF);

        // Both routes are home now, whichever way the hive tipped. Run the intake, facing the
        // human player, and wait until 7 s are left (the partner goes first). Then, if the
        // flower side is up (the answer from the tip check above), launch what the human
        // player gave us, and go back home.
        pathsList.add(INTAKE_ON);
        pathsList.add(WAIT_UNTIL_SECONDS_LEFT);
        pathsList.add(homeNudgePath);            // a little closer, so the intake reaches the balls
        pathsList.add(CHECK_TIPPED);
        pathsList.add(IF_FLOWER_SIDE_UP);
        pathsList.add(homeToLaunchPath);
        pathsList.add(LAUNCH_UNTIL_EMPTY);
        pathsList.add(INTAKE_ON);   // always on the way home: start TeleOp loaded
        pathsList.add(launchToHomePath);
        pathsList.add(END_IF);

        return pathsList;
    }
}

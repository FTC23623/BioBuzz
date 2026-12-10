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
 * Gold: every pickup we have, in one auto, with the intake running the whole time. It
 * never drives under the hive: every crossing goes along the drivers' side.
 *
 * <ol>
 *   <li>launch from garden launch 2, sweep the garden corner,
 *   <li>launch from launch 3,
 *   <li>garden flower, launch from garden launch 2,
 *   <li>home left, nudge in to take balls from the human player,
 *   <li>launch from launch 3. It ends there.
 * </ol>
 *
 * <p>Whatever isn't done when the 30 s run out is simply not done.
 */
@Autonomous(name = "Auto: " + AutoStrategyGold.NAME, group = "Auto", preselectTeleOp = HyDrive.NAME)
public class AutoStrategyGold extends FieldAuto {
    /** The auto's name. On the Driver Station: "Auto: ", "Blue: " or "Red: " in front. */
    public static final String NAME = "Garden Side Gold";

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

        // Field spots, all from Autos G and H: x, y in inches, heading in degrees.
        Pose gardenLaunch2 = poseFactory.of(35.8914, 18.0748, 245);
        Pose launchSpot3 = poseFactory.of(31.3301, 118.7353, 127);
        Pose homeLeft = poseFactory.of(15.1484, 114.7445, 180);
        Pose homeCloser = poseFactory.of(homeLeft.x() - botProperties.autoHomeNudgeIn, homeLeft.y(), 180);
        Pose gardenFlowerPickup = poseFactory.of(12.5, 46.8224, 180);
        Pose gardenFlowerPickupIntake = poseFactory.of(11.5, 46.8224, 180);
        Pose tipDetectSpot = poseFactory.of(22.0341, 46.9085, 180);

        // The garden sweep, as in Auto H: facing 180, left side on the bottom wall.
        double gardenCenterY = botProperties.frameWidthIn / 2;
        double gardenCenterX = botProperties.frameLengthIn / 2;
        Pose gardenRunUp = poseFactory.of(
                gardenCenterX + AutoStrategyG.GARDEN_ROW_IN + AutoStrategyG.GARDEN_RUN_UP_IN, gardenCenterY, 180);
        Pose gardenCorner = poseFactory.of(gardenCenterX - AutoStrategyG.GARDEN_PUSH_IN, gardenCenterY, 180);


        Path toGardenLaunchPath = line(START, gardenLaunch2).heading(Interpolator.piecewise().until(1, Interpolator.linear(START, gardenLaunch2)));
        // Turn to 180 in the first 30%, while the robot is still far enough off the wall.
        Path toRunUpPath = line(gardenLaunch2, gardenRunUp).heading(Interpolator.piecewise().until(0.3, Interpolator.linear(gardenLaunch2, gardenRunUp)).until(1, Interpolator.constant(gardenRunUp)));
        Path sweepPath = line(gardenRunUp, gardenCorner).constant(gardenCorner);
        // Corner to launch 3, curving away from the wall so it clears the garden flower (about
        // 10 in) and the hive (about 4 in). Facing 180 for the first 20%, off the walls.
        Pose cornerCurve = poseFactory.of(30, 20, 180);
        Path cornerToLaunch3Path = curve(gardenCorner, cornerCurve, launchSpot3).heading(Interpolator.piecewise().until(0.2, Interpolator.constant(gardenCorner)).until(1, Interpolator.linear(gardenCorner, launchSpot3)));
        // Launch 3 down the drivers' side to the garden flower, clear of the hive and the
        // loading zone. Turned to 180 by halfway.
        Path toGardenFlowerPath = line(launchSpot3, gardenFlowerPickup).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(launchSpot3, gardenFlowerPickup)).until(1, Interpolator.constant(gardenFlowerPickup)));
        Path gardenFlowerIntakePath = line(gardenFlowerPickup, gardenFlowerPickupIntake).constant(gardenFlowerPickupIntake);
        Path backOffFlowerPath = line(gardenFlowerPickupIntake, tipDetectSpot).constant(tipDetectSpot);
        Path gardenFlowerToLaunchPath = line(tipDetectSpot, gardenLaunch2).heading(Interpolator.piecewise().until(1, Interpolator.linear(tipDetectSpot, gardenLaunch2)));
        // Garden launch 2 up the drivers' side to home left, clear of the hive.
        Path toHomeLeftPath = line(gardenLaunch2, homeLeft).heading(Interpolator.piecewise().until(1, Interpolator.linear(gardenLaunch2, homeLeft)));
        Path homeNudgePath = line(homeLeft, homeCloser).constant(homeCloser);
        Path homeToLaunch3Path = line(homeCloser, launchSpot3).heading(Interpolator.piecewise().until(1, Interpolator.linear(homeCloser, launchSpot3)));

        List<Path> pathsList = new ArrayList<>();
        pathsList.add(INTAKE_ON);   // on for the whole auto: there is no INTAKE_OFF
        pathsList.add(toGardenLaunchPath);
        pathsList.add(LAUNCH_UNTIL_EMPTY);
        // Garden pickup, then launch 3.
        pathsList.add(toRunUpPath);
        pathsList.add(sweepPath);
        pathsList.add(FLOWER_DWELL);
        pathsList.add(cornerToLaunch3Path);
        pathsList.add(LOOK_BEFORE_FLOWER_LAUNCH);
        pathsList.add(LAUNCH_UNTIL_EMPTY);
        // Straight to the garden flower, then garden launch 2.
        pathsList.add(FLOWER_OUT);
        pathsList.add(toGardenFlowerPath);
        pathsList.add(gardenFlowerIntakePath);
        pathsList.add(DWELL(botProperties.autoGardenFlowerDwellSeconds));   // intake on the flower
        pathsList.add(backOffFlowerPath);
        pathsList.add(FLOWER_IN);
        pathsList.add(gardenFlowerToLaunchPath);
        pathsList.add(LOOK_BEFORE_GARDEN_LAUNCH);
        pathsList.add(LAUNCH_UNTIL_EMPTY);
        // Human player at home left, then launch 3.
        pathsList.add(toHomeLeftPath);
        pathsList.add(homeNudgePath);
        pathsList.add(DWELL(botProperties.autoHumanPlayerDwellSeconds));   // time for the human player's balls
        pathsList.add(DEAD_HEADING);   // nectar now: this launch faces the dead heading
        pathsList.add(homeToLaunch3Path);
        pathsList.add(LOOK_BEFORE_FLOWER_LAUNCH);
        pathsList.add(LAUNCH_UNTIL_EMPTY);

        return pathsList;
    }
}

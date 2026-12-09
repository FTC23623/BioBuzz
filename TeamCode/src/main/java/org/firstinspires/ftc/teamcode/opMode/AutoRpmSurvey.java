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
 * Not for matches: a tool for setting fixed launcher speeds. It drives to every launch spot
 * the match autos use, holds still {@code autoLogRpmWaitSeconds} (2) at each so the robot has
 * really stopped, and writes down the speeds the camera's distance asks for (LOG_RPM).
 * Nothing is launched. The numbers stay on the Driver Station to the end, and are in the
 * robot log under "RPM_LOG".
 *
 * <p>Why: a launch right after a drive reads the distance while the robot is still rolling,
 * a few inches short of where it stops. Measured standing still, each spot can get its own
 * fixed speed.
 *
 * <ol>
 *   <li>garden launch 1 (G, H),
 *   <li>garden launch 2 (F, G, H, Gold),
 *   <li>up the drivers' side to launch 3 (F, G, Gold),
 *   <li>flower launch 2 (G, H),
 *   <li>flower launch 1 (F's spot off the wall).
 * </ol>
 *
 * Starts where Auto G starts. Turn the hive so its tags face the robot as in a match.
 */
@Autonomous(name = "Auto: " + AutoRpmSurvey.NAME, group = "Auto", preselectTeleOp = HyDrive.NAME)
public class AutoRpmSurvey extends FieldAuto {
    /** The auto's name. On the Driver Station: "Auto: " in front. */
    public static final String NAME = "RPM Survey (not for matches)";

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

        // The launch spots, copied from the match autos. Change them here too if they move.
        Pose gardenLaunch1 = poseFactory.of(41, 12, 250);
        Pose gardenLaunch2 = poseFactory.of(35.8914, 18.0748, 245);
        Pose launchSpot3 = poseFactory.of(31.3301, 120.7353, 120);
        Pose flowerLaunch2 = poseFactory.of(43.7238, 127, 100);
        Pose flowerLaunch1 = poseFactory.of(55, 129, 95);
        // Up the drivers' side between them, clear of the hive and the loading zone.
        Pose lane = poseFactory.of(24, 70, 180);

        List<Path> pathsList = new ArrayList<>();
        pathsList.add(drive(START, gardenLaunch1));
        pathsList.add(LOG_RPM);
        pathsList.add(drive(gardenLaunch1, gardenLaunch2));
        pathsList.add(LOG_RPM);
        pathsList.add(drive(gardenLaunch2, lane));
        pathsList.add(drive(lane, launchSpot3));
        pathsList.add(LOG_RPM);
        pathsList.add(drive(launchSpot3, flowerLaunch2));
        pathsList.add(LOG_RPM);
        pathsList.add(drive(flowerLaunch2, flowerLaunch1));
        pathsList.add(LOG_RPM);

        return pathsList;
    }

    /** A straight drive, turning evenly from one heading to the other on the way. */
    private static Path drive(Pose from, Pose to) {
        return line(from, to).heading(Interpolator.piecewise().until(1, Interpolator.linear(from, to)));
    }
}

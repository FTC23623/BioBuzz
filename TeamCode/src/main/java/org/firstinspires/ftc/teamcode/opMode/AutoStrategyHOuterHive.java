package org.firstinspires.ftc.teamcode.opMode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import java.util.List;

/**
 * {@link AutoStrategyH}, except when the garden side never comes up it goes AROUND the outside
 * of the hive, not under it: up the drivers' side lane (the same safe path the RPM survey
 * drives from the garden to launch spot 3), launches at launch spot 3, and parks at home right.
 * Everything before that is the same as H.
 */
@Autonomous(name = "Auto: " + AutoStrategyHOuterHive.NAME, group = "Auto", preselectTeleOp = HyDrive.NAME)
public class AutoStrategyHOuterHive extends AutoStrategyH {
    /** The auto's name. On the Driver Station: "Auto: ", "Blue: " or "Red: " in front. */
    public static final String NAME = "Garden Side H - Outer Hive";

    /** Garden side to launch spot 3 around the outside of the hive, then home right. */
    @Override
    protected void AddTimeoutSteps(List<Path> pathsList, PoseFactory poseFactory, Pose launchSpot1, Pose homeRight) {
        // Up the drivers' side between the hive and the loading zone, like the RPM survey.
        Pose lane = poseFactory.of(24, 70, 180);
        Pose launchSpot3 = poseFactory.of(31.3301, 118.7353, 127);
        Path toLanePath = line(launchSpot1, lane).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot1, lane)));
        Path laneToLaunchPath = line(lane, launchSpot3).heading(Interpolator.piecewise().until(1, Interpolator.linear(lane, launchSpot3)));
        Path homePath = line(launchSpot3, homeRight).heading(Interpolator.piecewise().until(1, Interpolator.linear(launchSpot3, homeRight)));

        pathsList.add(toLanePath);
        pathsList.add(laneToLaunchPath);
        pathsList.add(LOOK_BEFORE_FLOWER_LAUNCH);
        pathsList.add(LAUNCH_UNTIL_EMPTY);
        pathsList.add(INTAKE_ON);   // always on the way home: start TeleOp loaded
        pathsList.add(homePath);
    }
}

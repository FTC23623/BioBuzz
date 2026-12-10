package org.firstinspires.ftc.teamcode.opMode;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

/**
 * The match autos: their names on the Driver Station, their order, the TeleOp each one picks
 * when it ends, and which way each starts facing (docs/decisions/0046).
 */
@DisplayName("Match OpModes: names, order and the TeleOp after the auto")
class MatchOpModesTest {

    private static Autonomous auto(Class<?> opMode) {
        return opMode.getAnnotation(Autonomous.class);
    }

    private static String teleOpName(Class<?> opMode) {
        return opMode.getAnnotation(TeleOp.class).name();
    }

    @Test
    @DisplayName("the autos are named by field side")
    void names() {
        assertEquals("Auto: Garden Side A", auto(AutoStrategyA.class).name());
        assertEquals("Auto: Flower Side B", auto(AutoStrategyB.class).name());
        assertEquals("Auto: Flower Side C", auto(AutoStrategyC.class).name());
        assertEquals("Red: Garden Side A", auto(AutoStrategyARed.class).name());
        assertEquals("Blue: Flower Side C", auto(AutoStrategyCBlue.class).name());
        assertEquals("Auto: Garden Side D", auto(AutoStrategyGardenD.class).name());
        assertEquals("Blue: Garden Side D", auto(AutoStrategyGardenDBlue.class).name());
        assertEquals("Red: Garden Side D", auto(AutoStrategyGardenDRed.class).name());
        assertEquals("Auto: Garden Side E", auto(AutoStrategyGardenE.class).name());
        assertEquals("Blue: Garden Side E", auto(AutoStrategyGardenEBlue.class).name());
        assertEquals("Red: Garden Side E", auto(AutoStrategyGardenERed.class).name());
        assertEquals("Auto: Flower Side F", auto(AutoStrategyF.class).name());
        assertEquals("Blue: Flower Side F", auto(AutoStrategyFBlue.class).name());
        assertEquals("Red: Flower Side F", auto(AutoStrategyFRed.class).name());
        assertEquals("Auto: Garden Side G", auto(AutoStrategyG.class).name());
        assertEquals("Blue: Garden Side G", auto(AutoStrategyGBlue.class).name());
        assertEquals("Red: Garden Side G", auto(AutoStrategyGRed.class).name());
        assertEquals("Auto: Garden Side H", auto(AutoStrategyH.class).name());
        assertEquals("Blue: Garden Side H", auto(AutoStrategyHBlue.class).name());
        assertEquals("Red: Garden Side H", auto(AutoStrategyHRed.class).name());
        assertEquals("Auto: Garden Side H - Outer Hive", auto(AutoStrategyHOuterHive.class).name());
        assertEquals("Blue: Garden Side H - Outer Hive", auto(AutoStrategyHOuterHiveBlue.class).name());
        assertEquals("Red: Garden Side H - Outer Hive", auto(AutoStrategyHOuterHiveRed.class).name());
        assertEquals("Auto: Garden Side Gold", auto(AutoStrategyGold.class).name());
        assertEquals("Blue: Garden Side Gold", auto(AutoStrategyGoldBlue.class).name());
        assertEquals("Red: Garden Side Gold", auto(AutoStrategyGoldRed.class).name());
    }

    @Test
    @DisplayName("groups Auto (reads the magnet), Blue and Red, in that order on the Driver Station")
    void order() {
        // The Driver Station sorts by group: Auto, then Blue, then Red.
        Class<?>[] sensing = {AutoStrategyA.class, AutoStrategyB.class, AutoStrategyC.class,
                AutoStrategyGardenD.class, AutoStrategyGardenE.class,
                AutoStrategyF.class, AutoStrategyG.class, AutoStrategyH.class, AutoStrategyHOuterHive.class, AutoStrategyGold.class};
        for (Class<?> opMode : sensing) {
            assertEquals("Auto", auto(opMode).group(), opMode.getSimpleName());
        }
        Class<?>[] blue = {AutoStrategyABlue.class, AutoStrategyBBlue.class, AutoStrategyCBlue.class,
                AutoStrategyGardenDBlue.class, AutoStrategyGardenEBlue.class,
                AutoStrategyFBlue.class, AutoStrategyGBlue.class, AutoStrategyHBlue.class, AutoStrategyHOuterHiveBlue.class, AutoStrategyGoldBlue.class};
        for (Class<?> opMode : blue) {
            assertEquals("Blue", auto(opMode).group(), opMode.getSimpleName());
            assertTrue(auto(opMode).name().startsWith("Blue: "), opMode.getSimpleName());
        }
        Class<?>[] red = {AutoStrategyARed.class, AutoStrategyBRed.class, AutoStrategyCRed.class,
                AutoStrategyGardenDRed.class, AutoStrategyGardenERed.class,
                AutoStrategyFRed.class, AutoStrategyGRed.class, AutoStrategyHRed.class, AutoStrategyHOuterHiveRed.class, AutoStrategyGoldRed.class};
        for (Class<?> opMode : red) {
            assertEquals("Red", auto(opMode).group(), opMode.getSimpleName());
            assertTrue(auto(opMode).name().startsWith("Red: "), opMode.getSimpleName());
        }
    }

    @Test
    @DisplayName("a color-sensing auto goes on to HyDrive, which also reads the magnet")
    void sensingGoesToHyDrive() {
        String hyDrive = teleOpName(HyDrive.class);
        assertEquals(hyDrive, auto(AutoStrategyA.class).preselectTeleOp());
        assertEquals(hyDrive, auto(AutoStrategyB.class).preselectTeleOp());
        assertEquals(hyDrive, auto(AutoStrategyC.class).preselectTeleOp());
        assertEquals(hyDrive, auto(AutoStrategyGardenD.class).preselectTeleOp());
        assertEquals(hyDrive, auto(AutoStrategyGardenE.class).preselectTeleOp());
        assertEquals(hyDrive, auto(AutoStrategyF.class).preselectTeleOp());
        assertEquals(hyDrive, auto(AutoStrategyG.class).preselectTeleOp());
        assertEquals(hyDrive, auto(AutoStrategyH.class).preselectTeleOp());
        assertEquals(hyDrive, auto(AutoStrategyHOuterHive.class).preselectTeleOp());
        assertEquals(hyDrive, auto(AutoStrategyGold.class).preselectTeleOp());
    }

    @Test
    @DisplayName("a color backup auto goes on to the HyDrive backup of the same color")
    void backupsGoToTheirColor() {
        String red = teleOpName(HyDriveRed.class);
        String blue = teleOpName(HyDriveBlue.class);
        assertEquals(red, auto(AutoStrategyARed.class).preselectTeleOp());
        assertEquals(red, auto(AutoStrategyBRed.class).preselectTeleOp());
        assertEquals(red, auto(AutoStrategyCRed.class).preselectTeleOp());
        assertEquals(blue, auto(AutoStrategyABlue.class).preselectTeleOp());
        assertEquals(blue, auto(AutoStrategyBBlue.class).preselectTeleOp());
        assertEquals(blue, auto(AutoStrategyCBlue.class).preselectTeleOp());
        assertEquals(red, auto(AutoStrategyGardenDRed.class).preselectTeleOp());
        assertEquals(blue, auto(AutoStrategyGardenDBlue.class).preselectTeleOp());
        assertEquals(red, auto(AutoStrategyGardenERed.class).preselectTeleOp());
        assertEquals(blue, auto(AutoStrategyGardenEBlue.class).preselectTeleOp());
    }

    @Test
    @DisplayName("start facing, seen from the driver: garden side autos to the right, flower side autos to the left")
    void startFacing() {
        assertEquals(-90, new AutoStrategyA().StartFacingDeg(), 1e-9);
        assertEquals(90, new AutoStrategyB().StartFacingDeg(), 1e-9);
        assertEquals(90, new AutoStrategyC().StartFacingDeg(), 1e-9);
        assertEquals(-90, new AutoStrategyGardenD().StartFacingDeg(), 1e-9);
        assertEquals(-90, new AutoStrategyGardenE().StartFacingDeg(), 1e-9);
        assertEquals(90, new AutoStrategyF().StartFacingDeg(), 1e-9);
        assertEquals(-90, new AutoStrategyG().StartFacingDeg(), 1e-9);
        // The backups start the same way as the auto they copy.
        assertEquals(-90, new AutoStrategyARed().StartFacingDeg(), 1e-9);
        assertEquals(90, new AutoStrategyCBlue().StartFacingDeg(), 1e-9);
    }

    @Test
    @DisplayName("heading handoff counts only the turn since the start: the same for a start-measured and a field-spot auto")
    void handoffFromStart() {
        // Garden Side A: measured from its start, now turned 30 left.
        double fromStartAuto = PedroAuto.HandoffYaw(-90, new Pose(0, 0, 0), Math.toRadians(30));
        // Garden Side E: field spots, start heading 270, now at 300: also 30 left.
        double fieldSpotAuto = PedroAuto.HandoffYaw(-90, new AutoStrategyGardenE().StartPose(), Math.toRadians(300));
        assertEquals(-60, fromStartAuto, 1e-9);
        assertEquals(-60, fieldSpotAuto, 1e-9);
    }

    @Test
    @DisplayName("F and G are field-spot autos: Pedro starts at the start spot they give")
    void fieldAutosStartWhereTheySay() {
        assertEquals(132.5, new AutoStrategyF().StartPose().y(), 1e-9);
        assertEquals(Math.toRadians(90), new AutoStrategyF().StartPose().heading(), 1e-9);
        assertEquals(9, new AutoStrategyG().StartPose().y(), 1e-9);
        assertEquals(Math.toRadians(270), new AutoStrategyG().StartPose().heading(), 1e-9);
        assertEquals(new AutoStrategyG().StartPose().x(), new AutoStrategyG().FieldStartBlue().x(), 1e-9);
    }

    @Test
    @DisplayName("an auto that does not say how it starts hands TeleOp nothing")
    void unknownStart() {
        assertTrue(Double.isNaN(new AutoStrategyD().StartFacingDeg()));
        assertTrue(Double.isNaN(new AutoShapeZ().StartFacingDeg()));
    }
}

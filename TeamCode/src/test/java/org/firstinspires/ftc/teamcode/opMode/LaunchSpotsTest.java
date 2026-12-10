package org.firstinspires.ftc.teamcode.opMode;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pedropathing.math.Pose;
import java.util.Arrays;
import java.util.List;
import org.firstinspires.ftc.teamcode.bot.BotProperties;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

@DisplayName("Launch spots: fixed launcher speeds by where the robot is")
class LaunchSpotsTest {
    private final List<LaunchSpots.Spot> spots = Arrays.asList(
            new LaunchSpots.Spot("A", 41, 12, 2900, 3000),
            new LaunchSpots.Spot("B", 35.9, 18.1, 3100, 0),
            new LaunchSpots.Spot("Empty", 31.3, 120.7, 0, 0));

    @Test
    @DisplayName("the nearest spot within the radius, never one with no speed filled in")
    void near() {
        assertEquals("A", LaunchSpots.Near(spots, 41, 12, 3).name);
        assertEquals("B", LaunchSpots.Near(spots, 37, 17, 3).name);
        assertNull(LaunchSpots.Near(spots, 45, 12, 3));
        assertNull(LaunchSpots.Near(spots, 31.3, 120.7, 3));
    }

    @Test
    @DisplayName("every spot has a name, and none sit close enough to be mixed up")
    void spotsApart() {
        BotProperties p = new BotProperties();
        for (LaunchSpots.Spot a : LaunchSpots.SPOTS) {
            for (LaunchSpots.Spot b : LaunchSpots.SPOTS) {
                if (a != b) {
                    double apart = Math.hypot(a.x - b.x, a.y - b.y);
                    assertTrue(apart > 2 * p.autoFixedRpmRadiusIn, a.name + " and " + b.name);
                }
            }
        }
    }

    @Test
    @DisplayName("autoFixedRpm off: no spot, the camera sets the speed")
    void off() {
        BotProperties p = new BotProperties();
        p.autoFixedRpm = false;
        assertNull(PedroAuto.FixedRpmSpot(new Pose(41, 12, 0), p));
    }

    @Test
    @DisplayName("LOG_RPM rows: the header once, then every row added to the same file")
    void rpmFile(@org.junit.jupiter.api.io.TempDir java.io.File dir) throws Exception {
        java.io.File folder = new java.io.File(dir, "logs");
        assertTrue(PedroAuto.AppendRow(folder, PedroAuto.RPM_LOG_FILE, PedroAuto.RPM_LOG_HEADER, "a").startsWith("written"));
        assertTrue(PedroAuto.AppendRow(folder, PedroAuto.RPM_LOG_FILE, PedroAuto.RPM_LOG_HEADER, "b").startsWith("written"));
        List<String> lines = java.nio.file.Files.readAllLines(new java.io.File(folder, PedroAuto.RPM_LOG_FILE).toPath());
        assertEquals(Arrays.asList(PedroAuto.RPM_LOG_HEADER, "a", "b"), lines);
    }

    @Test
    @DisplayName("naming a spot does not need its speeds filled in")
    void nearestNames() {
        assertEquals("Garden launch 2", LaunchSpots.Nearest(35.9, 18.1, 3).name);
    }
}

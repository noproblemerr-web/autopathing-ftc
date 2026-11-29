package org.firstinspires.ftc.teamcode;

/**
 * Shared static memory bridging Autonomous -> TeleOp field pose across OpModes
 * inside the same Robot Controller session.
 */
public final class PoseStorage {
    public static boolean hasSavedPose = false;
    public static double arenaXIn = 0.0;
    public static double arenaYIn = 0.0;
    public static double arenaHeadingDeg = 0.0;
    public static long savedTimeMs = 0L;

    private PoseStorage() {}

    public static void saveArenaPose(double xIn, double yIn, double headingDeg) {
        arenaXIn = xIn;
        arenaYIn = yIn;
        arenaHeadingDeg = headingDeg;
        savedTimeMs = System.currentTimeMillis();
        hasSavedPose = true;
    }

    public static boolean hasFreshAutoPose() {
        return hasSavedPose && (System.currentTimeMillis() - savedTimeMs) < 120_000L;
    }

    public static void clear() {
        hasSavedPose = false;
        arenaXIn = 0.0;
        arenaYIn = 0.0;
        arenaHeadingDeg = 0.0;
        savedTimeMs = 0L;
    }
}

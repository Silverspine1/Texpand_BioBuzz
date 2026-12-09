package org.firstinspires.ftc.teamcode.fastvision;

import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.Locale;

/**
 * Goal sensor for an AUTO: our HIVE rocker's angle, swing rate and TIPs from the cameras (Rust, libfastvision.so, goal.rs).
 * It sees the rocker's alliance-coloured outline (not the AprilTags), so it works from the alliance sides of the field too.
 * Computation only; the cameras are opened through the SDK (VisionPortal) like the vision test.
 *
 * Use (all inches / radians in the FIELD frame: origin field centre, x toward the blue wall, y away from the audience):
 * <pre>
 *   init:   goal = new GoalSensor(hardwareMap, blue, cameras, skipCameraName, cores);   // opens the cameras
 *   start:  goal.startMatch();                                  // the rocker starts on its known side; TIP count 0
 *   loop:   goal.update(xIn, yIn, headingRad);                  // odometry pose = the vision's pose prior
 *           if (goal.fresh(0.3)) ... goal.angleDeg(), goal.rateDps();   goal.tips() counts TIPs seen
 *   stop:   goal.close();
 * </pre>
 * TIP rule (Rust GoalFilter): the confirmed side of the rocker (2 frames in a row beyond +-SIDE_DEG) flips. A blind spell
 * counts nothing; if the rocker is seen on the other side afterwards, that flip is counted then (one TIP).
 *
 * NOT VERIFIED on a robot: tested only on simulated camera frames (fastvision fvgoal). The colour windows below are the sim's;
 * check them on real frames (Vision Test (cameras) with VisionConfig.GOAL on shows the goal angle and its outline).
 */
public final class GoalSensor {
    /** Colour windows (OpenCV HSV) of the CELLs: red wraps (h >= RED_H_LOW or h <= RED_H_HIGH). */
    public static int RED_H_LOW = 165, RED_H_HIGH = 10, BLUE_H_LOW = 95, BLUE_H_HIGH = 130, S_MIN = 90, V_MIN = 45;
    /** TIP rule: side threshold (deg), frames in a row; optional swing-rate rule (deg/s, frames in a row; 0 = off). */
    public static double SIDE_DEG = 10, RATE_DPS = 60;
    public static int SIDE_FRAMES = 2, RATE_FRAMES = 0;

    private final FastVisionRunner runner;
    private final LiveCameras cams;
    private final boolean blue;
    public final String setup;

    /**
     * @param blue           our alliance (whose rocker is ours)
     * @param cameras        0 BACK only, 1 FRONT only, 2 BOTH (VisionConfig camera names)
     * @param skipCameraName a webcam another subsystem already opened (e.g. the collect vision's); that camera is not opened. null = none
     * @param cores          worker threads (1-3)
     */
    public GoalSensor(HardwareMap hw, boolean blue, int cameras, String skipCameraName, int cores) {
        this.blue = blue;
        boolean back = cameras == 0 || cameras == 2, front = cameras == 1 || cameras == 2;
        String why = "";
        if (skipCameraName != null && back && skipCameraName.equals(VisionConfig.BACK_CAMERA_NAME)) {
            back = false;
            why += " BACK camera skipped (" + skipCameraName + " is used by another subsystem)";
        }
        if (skipCameraName != null && front && skipCameraName.equals(VisionConfig.FRONT_CAMERA_NAME)) {
            front = false;
            why += " FRONT camera skipped (" + skipCameraName + " is used by another subsystem)";
        }
        runner = new FastVisionRunner(VisionConfig.CAPTURE_WIDTH, VisionConfig.CAPTURE_HEIGHT);
        runner.setDisplay(false);
        runner.configure(FastVision.GOAL, false, false);
        runner.setParam(FastVision.P_GOAL_BLUE, blue ? 1 : 0);
        runner.setParam(FastVision.P_GOAL_RED_H_LOW, RED_H_LOW);
        runner.setParam(FastVision.P_GOAL_RED_H_HIGH, RED_H_HIGH);
        runner.setParam(FastVision.P_GOAL_BLUE_H_LOW, BLUE_H_LOW);
        runner.setParam(FastVision.P_GOAL_BLUE_H_HIGH, BLUE_H_HIGH);
        runner.setParam(FastVision.P_GOAL_S_MIN, S_MIN);
        runner.setParam(FastVision.P_GOAL_V_MIN, V_MIN);
        runner.setParam(FastVision.P_GOAL_SIDE_DEG, SIDE_DEG);
        runner.setParam(FastVision.P_GOAL_SIDE_FRAMES, SIDE_FRAMES);
        runner.setParam(FastVision.P_GOAL_RATE_DPS, RATE_DPS);
        runner.setParam(FastVision.P_GOAL_RATE_FRAMES, RATE_FRAMES);
        runner.setActiveCameras(back, front);
        runner.setCores(cores);
        runner.goalReset(blue ? 1 : -1);
        cams = new LiveCameras(runner);
        if (back || front) cams.start(hw, back, front);
        setup = (back ? "BACK " : "") + (front ? "FRONT " : "") + (back || front ? "" : "NO camera") + why;
    }

    /** Start of the match: the rocker is on its start side (red -30 deg, blue +30 deg); the TIP count restarts at 0. */
    public void startMatch() {
        runner.goalReset(blue ? 1 : -1);
    }

    /** Every loop: the odometry pose (field inches, heading rad CCW from +x) is the pose prior of the next frames. */
    public void update(double xIn, double yIn, double headingRad) {
        runner.setOdometry(xIn, yIn, headingRad);
        cams.update();
    }

    /** The newest result of either camera (the TIP filter state travels with every result). */
    private FastVision.Result newest() {
        FastVision.Result a = runner.latest(0), b = runner.latest(1);
        if (a == null) return b;
        if (b == null) return a;
        double ta = Double.isNaN(a.goalFiltT) ? -1e18 : a.goalFiltT, tb = Double.isNaN(b.goalFiltT) ? -1e18 : b.goalFiltT;
        return ta >= tb ? a : b;
    }

    private static double now() {
        return System.nanoTime() * 1e-9;
    }

    /** Seconds since the last frame that measured the rocker (Infinity = never). */
    public double ageS() {
        FastVision.Result r = newest();
        return r == null || Double.isNaN(r.goalFiltValidT) ? Double.POSITIVE_INFINITY : Math.max(0, now() - r.goalFiltValidT);
    }

    /** The rocker was measured within maxAgeS. */
    public boolean fresh(double maxAgeS) {
        return ageS() <= maxAgeS;
    }

    /** Rocker angle (deg about the field x axis; red rests at -30, blue at +30) of the newest valid frame, NaN if none. */
    public double angleDeg() {
        FastVision.Result r = newest();
        return r == null ? Double.NaN : r.goalFiltDeg;
    }

    /** Swing rate (deg/s, least squares over the last 0.15 s of valid frames), NaN when there are too few frames. */
    public double rateDps() {
        FastVision.Result r = newest();
        return r == null ? Double.NaN : r.goalRateDps;
    }

    /** TIPs seen since startMatch(). */
    public int tips() {
        FastVision.Result r = newest();
        return r == null ? 0 : r.goalTips;
    }

    /** Confirmed side of the rocker: -1 / +1 (sign of its angle), 0 unknown. */
    public int side() {
        FastVision.Result r = newest();
        return r == null ? 0 : r.goalSide;
    }

    /** Seconds since the last TIP was seen (NaN = none). */
    public double sinceTipS() {
        FastVision.Result r = newest();
        return r == null || Double.isNaN(r.goalTipT) ? Double.NaN : now() - r.goalTipT;
    }

    public String telemetry() {
        FastVision.Result r = newest();
        if (r == null) return "goal: no frame yet (" + setup + ")";
        String why = r.goalReason >= 0 && r.goalReason < FastVision.GOAL_REASONS.length ? FastVision.GOAL_REASONS[r.goalReason] : "?";
        return String.format(Locale.US, "goal %s  angle %.1f deg  rate %.0f deg/s  side %+d  TIPs %d  age %.2f s  (last frame: %s, %.1f ms; %s)",
                fresh(0.3) ? "SEEN" : "BLIND", angleDeg(), rateDps(), side(), tips(), ageS(), why, r.goalUs / 1000.0, setup);
    }

    public void close() {
        cams.stop();
        runner.close();
    }
}

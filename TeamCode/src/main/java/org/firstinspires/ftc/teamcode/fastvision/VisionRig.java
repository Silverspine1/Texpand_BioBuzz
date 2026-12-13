package org.firstinspires.ftc.teamcode.fastvision;

import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The vision as a part of a competition OpMode: one camera (mount index 0 = the camera named BACK in the optimizer study, which is
 * physically on the FRONT of the robot now), balls + AprilTags (no robot detection), the odometry (team frame) as the pose prior at
 * the moment each frame was exposed, and the timestamped pose reset. VisionTestTele has the full test version of the same pieces.
 *
 * Usage: construct, {@link #start}, then {@link #update} with the odometry every loop, read {@link #latest}, {@link #stop} at the end.
 * Tunables: VisionConfig (Dashboard). No hardware access other than the camera through LiveCameras.
 */
public final class VisionRig {
    public final FastVisionRunner runner;
    public final PoseHistory history = new PoseHistory();
    public final VisionReset reset;
    private final LiveCameras live;
    private int[] applied = {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1};
    private static final int[] PARAM_IDS = {0, 1, 2, 3, 4, 5, FastVision.P_BALL_ADAPTIVE, FastVision.P_BALL_NEST_PCT, FastVision.P_BALL_FILL_PCT, FastVision.P_BALL_V_FLOOR};
    private double[] appliedField = {Double.NaN, 0, 0, 0};
    private boolean configured;
    public String status = "not started";

    /** Throws when libfastvision.so cannot load (the caller keeps running without vision). */
    public VisionRig() {
        boolean high = VisionConfig.HIGH_RES_RIG;
        runner = new FastVisionRunner(high ? 2592 : VisionConfig.CAPTURE_WIDTH, high ? 1944 : VisionConfig.CAPTURE_HEIGHT);
        reset = new VisionReset(history, runner.w);
        runner.setPriorProvider(n -> {
            double[] t = history.at(n);
            return t == null ? null : TeamFrame.poseToRust(t[0], t[1], t[2]);
        });
        runner.setDisplay(false);
        live = new LiveCameras(runner);
    }

    /** Opens the camera (mount 0) and starts the workers. */
    public void start(HardwareMap hw) {
        runner.setActiveCameras(true, false);
        live.start(hw, true, false);
        runner.setCores(Math.max(1, Math.min(3, VisionConfig.CORES)));
        configured = false;
        status = "starting";
    }

    /** Every loop with the odometry in the TEAM frame (X cm, Y cm, heading deg). */
    public void update(double xCm, double yCm, double headingDeg) {
        update(xCm, yCm, headingDeg, false);
    }

    /** Search beyond the odometry prediction while the driver needs a fix. */
    public void update(double xCm, double yCm, double headingDeg, boolean resetPending) {
        history.record(System.nanoTime(), xCm, yCm, headingDeg);
        double[] rp = TeamFrame.poseToRust(xCm, yCm, headingDeg);
        runner.setOdometry(rp[0], rp[1], rp[2]);
        live.update();
        push(resetPending);
        FastVision.Result r = runner.latest(0);
        status = runner.w + "x" + runner.h + " " + (r == null ? "waiting for frames: " + live.status[0]
                : String.format(java.util.Locale.US, "%s, %.0f fps, %d balls, %d tags%s", live.status[0], runner.stats[0].visionFps.get(), r.nBalls, r.nTags,
                r.poseValid ? " (tag fix: " + r.poseTags + ")" : ""));
    }

    private void push(boolean resetPending) {
        if (!configured) {
            runner.configure(FastVision.BALLS | FastVision.TAGS, false, false);
            configured = true;
        }
        int[] p = {VisionConfig.BALL_H_LOW, VisionConfig.BALL_H_HIGH, VisionConfig.BALL_S_MIN, VisionConfig.BALL_V_MIN,
                VisionConfig.ROBOT_FLOOR_TOLERANCE, resetPending ? 1 : VisionConfig.TAG_MODE,
                VisionConfig.BALL_ADAPTIVE ? 1 : 0, VisionConfig.BALL_NEST_MIN_PCT, VisionConfig.BALL_FILL_MIN_PCT, VisionConfig.BALL_V_FLOOR};
        for (int i = 0; i < p.length; i++) {
            if (p[i] != applied[i]) {
                runner.setParam(PARAM_IDS[i], p[i]);
                applied[i] = p[i];
            }
        }
        double[] f = fieldBounds();
        if (f[0] != appliedField[0] || f[1] != appliedField[1] || f[2] != appliedField[2] || f[3] != appliedField[3]) {
            runner.setField(f[0], f[1], f[2], f[3]);
            appliedField = f;
        }
    }

    /** The field that exists [x0, x1, y0, y1] in the Rust frame (inches, centre origin) from the team-frame config. */
    public static double[] fieldBounds() {
        if (!VisionConfig.PARTIAL_FIELD) return new double[]{-70.5, 70.5, -70.5, 70.5};
        double w = TeamFrame.pointToRust(0, VisionConfig.PARTIAL_WALL_Y_CM)[0];
        return VisionConfig.PARTIAL_WALL_ON_LOW_Y ? new double[]{w, 70.5, -70.5, 70.5} : new double[]{-70.5, w, -70.5, 70.5};
    }

    public FastVision.Result latest() {
        return runner.latest(0);
    }

    /** After odometry was set from a tag fix: the vision's own localizer restarts from that pose (no double correction). */
    public void resetLocalizer(double xCm, double yCm, double headingDeg) {
        double[] rp = TeamFrame.poseToRust(xCm, yCm, headingDeg);
        runner.resetLocalizer(rp[0], rp[1], rp[2]);
    }

    public void stop() {
        try {
            live.stop();
        } finally {
            runner.close();
        }
    }
}

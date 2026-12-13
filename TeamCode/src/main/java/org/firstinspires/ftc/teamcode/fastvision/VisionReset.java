package org.firstinspires.ftc.teamcode.fastvision;

import java.util.Locale;

/**
 * Latency-compensated pose reset from the AprilTag fix.
 *
 * A camera frame is exposed at time tF, processed ~50-150 ms later, and the robot keeps moving meanwhile. The tag fix is the robot's
 * pose AT tF. Odometry was O(tF) then and is O(now) now; the robot moved O(tF)^-1 o O(now) in ITS OWN frame since the frame. So
 *
 *     corrected pose now  =  fixAtFrame  o  ( O(tF)^-1 o O(now) )      (planar SE(2), heading wrapped)
 *
 * which is exactly right whatever drift odometry has accumulated (a rigid error in odometry cancels in O(tF)^-1 o O(now)). The robot
 * can be driving while the reset is applied; the only requirement is that the frame was not blurred (speed / turn rate gates) and the
 * fix is good (tags, rms), fresh (age) and new (each frame is used once).
 *
 * Frames: everything here is the TEAM frame (cm, deg, heading 0 = +X, growing toward +Y). The planar composition is the same for any
 * handedness because positions and heading both live in that one (X, Y) plane.
 */
public final class VisionReset {
    /** Where the corrected pose goes (Odometry::setPose). */
    public interface PoseSink {
        void setPose(double xCm, double yCm, double headingDeg);
    }

    /** Result of testing one frame against the gates. */
    public static final class Gate {
        public boolean ok;
        public String why = "";
        public double ageMs, speedCmS, turnDps, blurPx, sigmaCm;
        public int tags;
        public double rmsPx;
        /** corrected pose now {X, Y, heading}, valid when ok */
        public double[] corrected;
        /** the fix at the frame time {X, Y, heading} (team frame) */
        public double[] fixAtFrame;
        /** distance (cm) and heading difference (deg) between corrected and the odometry now */
        public double jumpCm, jumpDeg;
        public long frameNanos;
    }

    /** focal length in pixels of the assumed lens (Rust Lens f at 1280 wide) */
    private static final double FOCAL_PX = 560.0;
    public final PoseHistory history;
    /** how often each gate blocked, for the telemetry */
    public final java.util.LinkedHashMap<String, Integer> blocked = new java.util.LinkedHashMap<>();
    private long lastUsedFrame = Long.MIN_VALUE;
    public String lastStatus = "no vision fix yet";
    public boolean lastApplied;
    public int applied;

    private final double pixelScale;

    public VisionReset(PoseHistory history) {
        this(history, 1280);
    }

    VisionReset(PoseHistory history, int width) {
        pixelScale = width / 1280.0;
        this.history = history;
    }

    /** fix o (frame^-1 o now), all {X cm, Y cm, heading deg} in the team frame. */
    public static double[] compose(double[] fix, double[] odomAtFrame, double[] odomNow) {
        double dx = odomNow[0] - odomAtFrame[0], dy = odomNow[1] - odomAtFrame[1];
        double fh = Math.toRadians(odomAtFrame[2]), c = Math.cos(fh), s = Math.sin(fh);
        // the motion since the frame, in the robot frame of the frame: rotate by -heading
        double rx = c * dx + s * dy, ry = -s * dx + c * dy;
        double dh = TeamFrame.wrap180(odomNow[2] - odomAtFrame[2]);
        double vh = Math.toRadians(fix[2]), vc = Math.cos(vh), vs = Math.sin(vh);
        return new double[]{fix[0] + vc * rx - vs * ry, fix[1] + vs * rx + vc * ry, TeamFrame.norm360(fix[2] + dh)};
    }

    /** Tests the vision result of one camera (does not change anything). nowNanos = System.nanoTime(). */
    public Gate evaluate(FastVision.Result r, long nowNanos) {
        Gate g = new Gate();
        if (r == null) {
            g.why = "no vision result yet";
            return g;
        }
        g.tags = r.poseTags;
        g.rmsPx = r.poseRmsPx;
        g.frameNanos = r.frameNanos;
        if (!r.poseValid) {
            g.why = r.nTags > 0 ? "tags read but no agreed position" : "no AprilTag fix in this frame";
            return g;
        }
        if (r.poseTags < VisionConfig.RESET_MIN_TAGS) {
            g.why = String.format(Locale.US, "%d tag(s) < RESET_MIN_TAGS %d", r.poseTags, VisionConfig.RESET_MIN_TAGS);
            return g;
        }
        // Keep the same angular tolerance when the same 4:3 view has more pixels.
        double rmsLimit = VisionConfig.RESET_MAX_RMS_PX * pixelScale;
        if (r.poseRmsPx > rmsLimit) {
            g.why = String.format(Locale.US, "fit residual %.1f px over the sanity limit RESET_MAX_RMS_PX %.1f (tags disagree)", r.poseRmsPx, rmsLimit);
            return g;
        }
        g.sigmaCm = Math.max(r.poseSxIn, r.poseSyIn) * 2.54;
        if (g.sigmaCm > VisionConfig.RESET_MAX_SIGMA_CM) {
            g.why = String.format(Locale.US, "position uncertainty %.1f cm > RESET_MAX_SIGMA_CM %.1f (%d tags)", g.sigmaCm, VisionConfig.RESET_MAX_SIGMA_CM, r.poseTags);
            return g;
        }
        long fn = r.frameNanos;
        g.ageMs = (nowNanos - fn) * 1e-6;
        if (g.ageMs < -20 || g.ageMs > VisionConfig.RESET_MAX_AGE_MS) {
            g.why = String.format(Locale.US, "frame is %.0f ms old (limit %.0f)", g.ageMs, VisionConfig.RESET_MAX_AGE_MS);
            return g;
        }
        double[] fa = history.at(fn);
        double[] now = history.at(nowNanos);
        if (fa == null || now == null) {
            g.why = "no odometry history at the frame time";
            return g;
        }
        double[] mo = history.motionAt(fn, 40_000_000L);
        if (mo != null) {
            g.speedCmS = mo[0];
            g.turnDps = mo[1];
        }
        // smear of a tag in the picture during the exposure: sideways motion over the range plus the turn, times the focal length
        double expS = (VisionConfig.EXPOSURE_AUTO ? 20.0 : VisionConfig.EXPOSURE_MS) * 1e-3;
        g.blurPx = FOCAL_PX * pixelScale * expS * (g.speedCmS / Math.max(30.0, VisionConfig.RESET_BLUR_RANGE_CM) + Math.toRadians(g.turnDps));
        double blurLimit = VisionConfig.RESET_MAX_BLUR_PX * pixelScale;
        if (g.blurPx > blurLimit) {
            g.why = String.format(Locale.US, "motion blur ~%.1f px (limit %.1f): %.0f cm/s, %.0f deg/s at the frame", g.blurPx, blurLimit, g.speedCmS, g.turnDps);
            return g;
        }
        if (fn == lastUsedFrame) {
            g.why = "this frame was already used";
            return g;
        }
        double[] fix = TeamFrame.poseToTeam(r.poseX, r.poseY, r.poseTh);
        g.fixAtFrame = fix;
        g.corrected = compose(fix, fa, now);
        g.jumpCm = Math.hypot(g.corrected[0] - now[0], g.corrected[1] - now[1]);
        g.jumpDeg = TeamFrame.wrap180(g.corrected[2] - now[2]);
        if (applied > 0 && g.jumpCm > VisionConfig.RESET_MAX_JUMP_CM) {
            g.why = String.format(Locale.US, "would move the robot %.0f cm (limit RESET_MAX_JUMP_CM %.0f)", g.jumpCm, VisionConfig.RESET_MAX_JUMP_CM);
            return g;
        }
        g.ok = true;
        g.why = "ok";
        return g;
    }

    /** Applies the correction when the gates pass; returns a status line for the telemetry. */
    public String apply(FastVision.Result r, PoseSink sink, long nowNanos) {
        Gate g = evaluate(r, nowNanos);
        lastApplied = false;
        if (!g.ok) {
            String key = g.why.length() > 30 ? g.why.substring(0, 30) : g.why;
            blocked.merge(key, 1, Integer::sum);
            lastStatus = "not applied: " + g.why;
            return lastStatus;
        }
        double[] now = history.at(nowNanos);
        double a = (g.jumpCm > VisionConfig.RESET_SNAP_CM || applied == 0) ? 1.0 : Math.max(0.05, Math.min(1.0, VisionConfig.RESET_BLEND));
        double[] to = {now[0] + a * (g.corrected[0] - now[0]), now[1] + a * (g.corrected[1] - now[1]), TeamFrame.norm360(now[2] + a * g.jumpDeg)};
        sink.setPose(to[0], to[1], to[2]);
        lastUsedFrame = g.frameNanos;
        lastApplied = true;
        applied++;
        lastStatus = String.format(Locale.US, "APPLIED x%.2f: X %.0f, Y %.0f, heading %.0f (fix off by %.1f cm, %.1f deg; %d tags, +-%.1f cm, %.1f px, blur %.1f px, frame %.0f ms old)",
                a, to[0], to[1], to[2], g.jumpCm, g.jumpDeg, g.tags, g.sigmaCm, g.rmsPx, g.blurPx, g.ageMs);
        return lastStatus;
    }

    /** The reasons frames were blocked so far, most common first, for the telemetry. */
    public String blockedSummary() {
        if (blocked.isEmpty()) return "none blocked so far";
        StringBuilder sb = new StringBuilder();
        blocked.entrySet().stream().sorted((x, y) -> y.getValue() - x.getValue()).limit(4)
                .forEach(e -> sb.append(e.getValue()).append("x ").append(e.getKey()).append("; "));
        return sb.toString();
    }

    /** One line for the telemetry about the newest frame: would it pass, and why not. */
    public String gateText(FastVision.Result r, long nowNanos) {
        Gate g = evaluate(r, nowNanos);
        if (g.ok) {
            return String.format(Locale.US, "reset READY (frame %.0f ms old, %d tags, +-%.1f cm, moving %.0f cm/s %.0f deg/s, would move %.1f cm)",
                    g.ageMs, g.tags, g.sigmaCm, g.speedCmS, g.turnDps, g.jumpCm);
        }
        return String.format(Locale.US, "reset blocked: %s", g.why);
    }
}

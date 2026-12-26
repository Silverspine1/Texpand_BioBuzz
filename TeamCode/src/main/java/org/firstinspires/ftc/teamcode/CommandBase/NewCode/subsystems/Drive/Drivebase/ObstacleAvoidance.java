package org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Drivebase;

import org.firstinspires.ftc.teamcode.fastvision.TeamFrame;

/**
 * Basic obstacle avoidance for the driver's field-centric command. Pure Java (no SDK, no allocation per loop).
 *
 * <p>All positions are the TEAM frame (cm, origin = red audience-left corner, +X audience wall -> back wall, +Y toward blue,
 * heading 0 = facing +X, growing toward +Y; the robot's forward is (cos h, sin h), its right (-sin h, cos h)). The obstacles come from the
 * official field CAD (field_geometry_extracted.json: centre origin, inches, x red -> blue, y audience -> back wall) through
 * {@link TeamFrame#pointToTeam}:
 * <ul>
 * <li>the four perimeter walls (inner faces at 0 and {@link TeamFrame#W_IN} x 2.54 = 359.0 cm),</li>
 * <li>the four FLOWERS against the walls (CAD bounding boxes, edges only),</li>
 * <li>the truss: the two foot bars and the four leaning legs, each leg cut at the chassis height (it leans inward, so
 *     above that it is over the robot, not in its way). The truss stands on the field centre (179.5, 179.5 cm).</li>
 * </ul>
 * The robot is an oriented rectangle (half length / half width around the odometry point), so it can pass between the truss legs.
 *
 * <p>What it does: the driver's command is a velocity (stick fraction x {@link #maxSpeed}). For every obstacle the speed at which
 * the robot may approach it is {@code touchSpeed + sqrt(2 * decel * gap)}; a faster approach has its excess taken off the component
 * along the obstacle's normal (so contact is still possible, at a creep, never a slam). For the truss a part of what was removed is
 * added sideways ({@code steerTruss}), which slides the robot around the leg instead of just stopping it. The result never has a larger
 * magnitude than the driver's command. Turning is not touched.
 */
public final class ObstacleAvoidance {
    // ---- settings (cm, cm/s, cm/s^2); ObstacleAvoidanceTuning copies the Dashboard values in every loop ----
    /** Robot speed at full stick, cm/s: the command is read as stick x this. */
    public double maxSpeed = 300.0;
    /** Braking the limit assumes, cm/s^2. Lower = it slows down earlier. */
    public double decel = 400.0;
    /** Approach speed still allowed at (and inside) the margin, cm/s: touching is possible, slamming is not. */
    public double touchSpeed = 30.0;
    /** Extra clearance kept around the truss and the flowers, cm (the legs lean over the robot's edge). */
    public double marginCm = 4.0;
    /** The same for the walls, cm. */
    public double wallMarginCm = 1.0;
    /** Robot half length (along the heading) and half width, cm, around the odometry point. */
    public double halfLenCm = 22.0, halfWidCm = 16.0;
    /** Share of the removed approach speed that is added sideways around the truss (0 = just brake). */
    public double steerTruss = 0.6;
    /** Truss height used for the legs, inches (chassis top edge 185 mm). */
    public double trussHeightIn = 7.3;

    // ---- obstacle table ----
    private static final int WALL = 0, FLOWER = 1, TRUSS = 2;
    private static final int MAX_OBS = 40;
    private final double[] ax = new double[MAX_OBS], ay = new double[MAX_OBS], bx = new double[MAX_OBS], by = new double[MAX_OBS];
    private final double[] rad = new double[MAX_OBS];
    private final int[] kind = new int[MAX_OBS];
    private int n = 0;
    private double builtHeightIn = Double.NaN;

    // ---- outputs of the last apply() ----
    /** Field-frame command after avoidance (unit stick scale), robot-frame vertical / strafe of it. */
    public double outX, outY, vertical, strafe;
    /** True when the last apply() changed the command; the obstacle responsible; the smallest gap to anything, cm. */
    public boolean limited;
    public String limitedBy = "";
    public double nearestGapCm = Double.POSITIVE_INFINITY;
    public String nearestName = "";

    private final String[] names = new String[MAX_OBS];

    public ObstacleAvoidance() {
        rebuild();
    }

    // ---------------------------------------------------------------- field model

    /** (Re)builds the obstacle table (the truss legs depend on {@link #trussHeightIn}). */
    private void rebuild() {
        builtHeightIn = trussHeightIn;
        n = 0;
        final double w = TeamFrame.W_IN * TeamFrame.CM_PER_IN;
        addTeam(0, 0, w, 0, 0, WALL, "red wall (Y=0)");
        addTeam(w, 0, w, w, 0, WALL, "back wall (X=max)");
        addTeam(w, w, 0, w, 0, WALL, "blue wall (Y=max)");
        addTeam(0, w, 0, 0, 0, WALL, "audience wall (X=0)");

        // FLOWERS: CAD bbox {x_lo, y_lo, x_hi, y_hi} in the centre-origin inch frame (x red -> blue, y audience -> back wall)
        final double[][] flowers = {
                {-26.729, 64.405, -20.056, 71.803},
                {20.056, -71.803, 26.729, -64.405},
                {-71.803, -26.729, -64.405, -20.056},
                {64.405, 20.056, 71.803, 26.729}};
        for (int i = 0; i < flowers.length; i++) {
            double[] f = flowers[i];
            String nm = "flower " + (i + 1);
            addRust(f[0], f[1], f[2], f[1], 0, FLOWER, nm);
            addRust(f[2], f[1], f[2], f[3], 0, FLOWER, nm);
            addRust(f[2], f[3], f[0], f[3], 0, FLOWER, nm);
            addRust(f[0], f[3], f[0], f[1], 0, FLOWER, nm);
        }

        // TRUSS (CAD frame.foot_bar_segments / leg_segments_approx, inches). Foot bars: 2 in wide, radius ~1 in.
        addRust(23.74, -19.4723, 23.74, 19.4723, 1.0 * TeamFrame.CM_PER_IN, TRUSS, "truss foot bar");
        addRust(-23.74, -19.4723, -23.74, 19.4723, 1.0 * TeamFrame.CM_PER_IN, TRUSS, "truss foot bar");
        // legs: foot (x, y, 0.45 in) up to the top bar end (x, 0, 41.4 in); only the part below the chassis height counts. 1 in tube: radius 0.7 in
        final double[][] legs = {
                {24.2956, 18.5, 12.2574}, {24.2956, -18.5, 12.2574}, {-24.2808, 18.5, -12.2426}, {-24.2808, -18.5, -12.2426}};
        double t = Math.max(0.0, Math.min(1.0, (trussHeightIn - 0.45) / (41.4 - 0.45)));
        for (double[] l : legs) {
            double x1 = l[0] + (l[2] - l[0]) * t, y1 = l[1] + (0.0 - l[1]) * t;
            addRust(l[0], l[1], x1, y1, 0.7 * TeamFrame.CM_PER_IN, TRUSS, "truss leg");
        }
    }

    /** Segment given in the centre-origin inch frame of the CAD. */
    private void addRust(double x0, double y0, double x1, double y1, double radiusCm, int k, String name) {
        double[] p = TeamFrame.pointToTeam(x0, y0), q = TeamFrame.pointToTeam(x1, y1);
        addTeam(p[0], p[1], q[0], q[1], radiusCm, k, name);
    }

    private void addTeam(double x0, double y0, double x1, double y1, double radiusCm, int k, String name) {
        ax[n] = x0; ay[n] = y0; bx[n] = x1; by[n] = y1; rad[n] = radiusCm; kind[n] = k; names[n] = name;
        n++;
    }

    // ---------------------------------------------------------------- geometry (robot frame)

    /** Scratch results of {@link #gap}: distance between rectangle and segment and the unit normal obstacle -> robot, FIELD frame. */
    private double gapNx, gapNy;

    /**
     * Distance between the robot rectangle (centre x, y, heading) and obstacle i's segment, minus its radius. 0 and the normal toward
     * the centre when they overlap. The normal (obstacle -> robot) is left in gapNx / gapNy, field frame.
     */
    private double gap(int i, double x, double y, double c, double s) {
        // segment ends in the robot frame (xr along the heading, yr to the robot's right)
        double dx0 = ax[i] - x, dy0 = ay[i] - y, dx1 = bx[i] - x, dy1 = by[i] - y;
        double x0 = dx0 * c + dy0 * s, y0 = -dx0 * s + dy0 * c, x1 = dx1 * c + dy1 * s, y1 = -dx1 * s + dy1 * c;
        final double hl = halfLenCm, hw = halfWidCm;
        double bestD2 = Double.POSITIVE_INFINITY, nx = 0, ny = 0;   // normal rect <- seg direction i.e. obstacle -> robot, robot frame

        if (segmentHitsRect(x0, y0, x1, y1, hl, hw)) {
            // overlap: push away from the segment's point nearest the centre
            double sx = x1 - x0, sy = y1 - y0, sl2 = sx * sx + sy * sy;
            double u = sl2 > 1e-12 ? Math.max(0, Math.min(1, -(x0 * sx + y0 * sy) / sl2)) : 0;
            double px = x0 + u * sx, py = y0 + u * sy, d = Math.hypot(px, py);
            if (d > 1e-9) {
                nx = -px / d;
                ny = -py / d;
            } else {
                nx = -sy;
                ny = sx;
                double m = Math.hypot(nx, ny);
                if (m > 0) { nx /= m; ny /= m; }
            }
            return toField(0.0, nx, ny, c, s);
        }
        // segment end points against the rectangle
        for (int e = 0; e < 2; e++) {
            double px = e == 0 ? x0 : x1, py = e == 0 ? y0 : y1;
            double qx = Math.max(-hl, Math.min(hl, px)), qy = Math.max(-hw, Math.min(hw, py));
            double d2 = (px - qx) * (px - qx) + (py - qy) * (py - qy);
            if (d2 < bestD2) { bestD2 = d2; nx = qx - px; ny = qy - py; }
        }
        // rectangle corners against the segment
        double ex = x1 - x0, ey = y1 - y0, l2 = ex * ex + ey * ey;
        for (int k = 0; k < 4; k++) {
            double qx = (k & 1) == 0 ? -hl : hl, qy = (k & 2) == 0 ? -hw : hw;
            double u = l2 > 1e-12 ? Math.max(0, Math.min(1, ((qx - x0) * ex + (qy - y0) * ey) / l2)) : 0;
            double px = x0 + u * ex, py = y0 + u * ey;
            double d2 = (px - qx) * (px - qx) + (py - qy) * (py - qy);
            if (d2 < bestD2) { bestD2 = d2; nx = qx - px; ny = qy - py; }
        }
        double d = Math.sqrt(bestD2);
        if (d > 1e-9) { nx /= d; ny /= d; }
        return toField(Math.max(0.0, d - rad[i]), nx, ny, c, s);
    }

    /** Robot-frame normal -> field frame (forward (c, s), right (-s, c)); stores it and returns the gap. */
    private double toField(double g, double nxr, double nyr, double c, double s) {
        gapNx = nxr * c - nyr * s;
        gapNy = nxr * s + nyr * c;
        return g;
    }

    /** Does the segment touch the rectangle |x| <= hl, |y| <= hw (Liang-Barsky)? */
    private static boolean segmentHitsRect(double x0, double y0, double x1, double y1, double hl, double hw) {
        double t0 = 0, t1 = 1, dx = x1 - x0, dy = y1 - y0;
        double[] p = {-dx, dx, -dy, dy};
        double[] q = {x0 + hl, hl - x0, y0 + hw, hw - y0};
        for (int k = 0; k < 4; k++) {
            if (Math.abs(p[k]) < 1e-12) {
                if (q[k] < 0) return false;
            } else {
                double r = q[k] / p[k];
                if (p[k] < 0) { if (r > t1) return false; if (r > t0) t0 = r; }
                else { if (r < t0) return false; if (r < t1) t1 = r; }
            }
        }
        return true;
    }

    /** Width over which an obstacle beside the swept path fades out of the limit, cm. */
    private static final double TAPER_CM = 5.0;

    /**
     * 1 when travelling along (vx, vy) would sweep the robot into obstacle i, fading to 0 over {@link #TAPER_CM} for an obstacle that
     * passes beside the path. (The gap alone is the closest distance, which also slows a robot that is only passing a leg.)
     */
    private double corridorWeight(int i, double vx, double vy, double x, double y, double c, double s, double margin) {
        double sp = Math.hypot(vx, vy);
        if (sp < 1e-9) return 1.0;
        double dx = vx / sp, dy = vy / sp;
        double l0 = (ax[i] - x) * dy - (ay[i] - y) * dx, l1 = (bx[i] - x) * dy - (by[i] - y) * dx;   // sideways offsets of the ends
        double near = (l0 < 0) != (l1 < 0) ? 0.0 : Math.min(Math.abs(l0), Math.abs(l1));
        double pf = -dy * c + dx * s, pr = dy * s + dx * c;                                              // path normal in the robot frame
        double corridor = Math.abs(pf) * halfLenCm + Math.abs(pr) * halfWidCm + margin + rad[i];
        return Math.max(0.0, Math.min(1.0, 1.0 - (near - corridor) / TAPER_CM));
    }

    // ---------------------------------------------------------------- the filter

    /**
     * @param ux          driver command, field frame, X component (unit stick: 1 = full speed along +X)
     * @param uy          the same, Y component
     * @param x           odometry X, cm (team frame)
     * @param y           odometry Y, cm
     * @param headingDeg  Odometry.Heading()
     * Results: {@link #outX}, {@link #outY} (field frame), {@link #vertical}, {@link #strafe} (robot frame, as FieldDrive).
     */
    public void apply(double ux, double uy, double x, double y, double headingDeg) {
        if (Math.abs(builtHeightIn - trussHeightIn) > 1e-9) rebuild();
        double h = Math.toRadians(headingDeg), c = Math.cos(h), s = Math.sin(h);
        double vx = ux * maxSpeed, vy = uy * maxSpeed;
        limited = false;
        limitedBy = "";
        nearestGapCm = Double.POSITIVE_INFINITY;
        nearestName = "";
        for (int pass = 0; pass < 2; pass++) {       // 2nd pass: a correction for one obstacle may push into the next (corners)
            for (int i = 0; i < n; i++) {
                double g = gap(i, x, y, c, s);
                double nx = gapNx, ny = gapNy;
                if (pass == 0 && g < nearestGapCm) { nearestGapCm = g; nearestName = names[i]; }
                g -= kind[i] == WALL ? wallMarginCm : marginCm;
                double approach = -(vx * nx + vy * ny);
                if (approach <= 0) continue;
                double allowed = touchSpeed + Math.sqrt(2.0 * decel * Math.max(0.0, g));
                if (approach <= allowed) continue;
                double excess = (approach - allowed) * corridorWeight(i, vx, vy, x, y, c, s, kind[i] == WALL ? wallMarginCm : marginCm);
                if (excess <= 0.0) continue;
                vx += excess * nx;
                vy += excess * ny;
                if (kind[i] == TRUSS && steerTruss > 0.0) {
                    double tx = -ny, ty = nx;
                    double side = vx * tx + vy * ty;                      // keep the side the driver is already going toward
                    if (Math.abs(side) < 1e-6 * maxSpeed) {                 // head-on: go round the nearer end of the part
                        double mx = 0.5 * (ax[i] + bx[i]) - x, my = 0.5 * (ay[i] + by[i]) - y;
                        side = -(mx * tx + my * ty);
                        if (side == 0.0) side = 1.0;
                    }
                    double k = (side >= 0 ? 1.0 : -1.0) * steerTruss * excess;
                    vx += k * tx;
                    vy += k * ty;
                }
                limited = true;
                limitedBy = names[i];
            }
        }
        double in = Math.hypot(ux, uy) * maxSpeed, out = Math.hypot(vx, vy);
        if (out > in && out > 1e-9) { vx *= in / out; vy *= in / out; }      // never faster than the driver asked
        outX = vx / maxSpeed;
        outY = vy / maxSpeed;
        vertical = outX * c + outY * s;
        strafe = -outX * s + outY * c;
    }
}

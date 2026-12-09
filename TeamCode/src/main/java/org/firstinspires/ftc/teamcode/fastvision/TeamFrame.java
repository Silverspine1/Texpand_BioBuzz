package org.firstinspires.ftc.teamcode.fastvision;

/**
 * Field frames. The Rust vision works in a CENTRE-origin INCH frame; everything the team sees and every odometry value is in the
 * TEAM frame. This is the only place the two are converted.
 *
 * TEAM frame (as Odometry.X() / Y() / Heading(), ShotFrame, memory 'team-field-frame'): origin = the red audience-side LEFT corner
 * seen from the audience (no negative field positions), +X = audience wall -> back wall, +Y = to the right seen from the audience
 * (toward blue), centimetres, heading in degrees with 0 = facing the back wall (+X), growing toward +Y.
 *
 * RUST frame (native/fastvision/src/geom.rs): inches, origin = field centre, x_r toward blue (+Y team), y_r toward the back wall
 * (+X team), th_r counter-clockwise from +x_r (radians). The field is W = 141.348 in = 359.0 cm across (ShotFrame.W_IN).
 *
 *   X_cm = (y_r + W/2) * 2.54        Y_cm = (x_r + W/2) * 2.54        heading_deg = 90 - th_r_deg  (normalised to 0..360)
 *
 * Directions (a robot-relative offset, no origin): team (dX, dY) = (dy_r, dx_r).
 * Pure Java, no Android / SDK imports (also used by the bench copy).
 */
public final class TeamFrame {
    private TeamFrame() { }

    /** Field width [in] (= ShotFrame.W_IN). */
    public static final double W_IN = 141.348;
    public static final double HALF_IN = W_IN / 2.0;
    public static final double CM_PER_IN = 2.54;
    public static final double IN_PER_CM = 1.0 / 2.54;

    // ---------------------------------------------------------------- points
    /** Rust field point (inches, centre origin) -> team point {X cm, Y cm}. */
    public static double[] pointToTeam(double xr, double yr) {
        return new double[]{(yr + HALF_IN) * CM_PER_IN, (xr + HALF_IN) * CM_PER_IN};
    }

    /** Team point (cm) -> Rust field point {x_r in, y_r in}. */
    public static double[] pointToRust(double xCm, double yCm) {
        return new double[]{yCm * IN_PER_CM - HALF_IN, xCm * IN_PER_CM - HALF_IN};
    }

    // ---------------------------------------------------------------- poses
    /** Rust pose (x in, y in, theta rad) -> team pose {X cm, Y cm, heading deg 0..360}. */
    public static double[] poseToTeam(double xr, double yr, double thRad) {
        double[] p = pointToTeam(xr, yr);
        return new double[]{p[0], p[1], norm360(90.0 - Math.toDegrees(thRad))};
    }

    /** Team pose (X cm, Y cm, heading deg) -> Rust pose {x in, y in, theta rad in -pi..pi}. */
    public static double[] poseToRust(double xCm, double yCm, double headingDeg) {
        double[] p = pointToRust(xCm, yCm);
        return new double[]{p[0], p[1], wrapPi(Math.toRadians(90.0 - headingDeg))};
    }

    // ---------------------------------------------------------------- angles
    /** Rust heading rad -> team heading deg 0..360. */
    public static double headingToTeam(double thRad) {
        return norm360(90.0 - Math.toDegrees(thRad));
    }

    /** Team heading deg -> Rust heading rad. */
    public static double headingToRust(double headingDeg) {
        return wrapPi(Math.toRadians(90.0 - headingDeg));
    }

    public static double norm360(double d) {
        double r = d % 360.0;
        return r < 0 ? r + 360.0 : r;
    }

    public static double wrap180(double d) {
        double r = (d + 180.0) % 360.0;
        if (r < 0) r += 360.0;
        return r - 180.0;
    }

    public static double wrapPi(double a) {
        double r = (a + Math.PI) % (2 * Math.PI);
        if (r < 0) r += 2 * Math.PI;
        return r - Math.PI;
    }

    // ---------------------------------------------------------------- text
    /** "X 146 cm, Y 147 cm" */
    public static String pointText(double xr, double yr) {
        double[] p = pointToTeam(xr, yr);
        return String.format(java.util.Locale.US, "X %.0f cm, Y %.0f cm", p[0], p[1]);
    }

    /** "X 146 cm, Y 147 cm, heading 93 deg" from a Rust pose. */
    public static String poseText(double xr, double yr, double thRad) {
        double[] p = poseToTeam(xr, yr, thRad);
        return String.format(java.util.Locale.US, "X %.0f cm, Y %.0f cm, heading %.0f deg", p[0], p[1], p[2]);
    }

    // ---------------------------------------------------------------- self check
    /** null when every check passes, else what failed (run once from a scratch test: no robot needed). */
    public static String selfCheck() {
        StringBuilder bad = new StringBuilder();
        java.util.Random rnd = new java.util.Random(7);
        for (int i = 0; i < 1000; i++) {
            double X = rnd.nextDouble() * 359.0, Y = rnd.nextDouble() * 359.0, H = rnd.nextDouble() * 360.0;
            double[] r = poseToRust(X, Y, H);
            double[] t = poseToTeam(r[0], r[1], r[2]);
            if (Math.abs(t[0] - X) > 1e-9 || Math.abs(t[1] - Y) > 1e-9 || Math.abs(wrap180(t[2] - H)) > 1e-9) {
                bad.append(String.format(java.util.Locale.US, "round trip failed at (%.2f, %.2f, %.2f) -> (%.2f, %.2f, %.2f); ", X, Y, H, t[0], t[1], t[2]));
                break;
            }
            double[] pp = pointToTeam(pointToRust(X, Y)[0], pointToRust(X, Y)[1]);
            if (Math.abs(pp[0] - X) > 1e-9 || Math.abs(pp[1] - Y) > 1e-9) bad.append("point round trip failed; ");
        }
        // the origin corner (0, 0 team) is the corner x_r = y_r = -W/2
        double[] o = pointToRust(0, 0);
        if (Math.abs(o[0] + HALF_IN) > 1e-9 || Math.abs(o[1] + HALF_IN) > 1e-9) bad.append("origin corner wrong; ");
        // red HIVE: its pivot x_r = -12.7416 maps to Y = 147.1 cm (= the red goal Y in ShotControlTuning), the blue one (x_r = +12.7584) to 211.9 cm
        double[] red = pointToTeam(-12.7416, -12.8875);   // red HIVE audience-side cell tag cluster centre (tags 34-37)
        double[] blue = pointToTeam(12.7584, -11.3942);   // blue HIVE audience-side cell cluster (tags 38-41)
        if (Math.abs(red[1] - 147.1) > 0.5 || Math.abs(blue[1] - 211.9) > 0.5) bad.append(String.format(java.util.Locale.US, "HIVE Y wrong (red %.1f, blue %.1f); ", red[1], blue[1]));
        if (Math.abs(red[0] - 146.8) > 0.5) bad.append(String.format(java.util.Locale.US, "audience cluster X wrong (%.1f); ", red[0]));
        // heading: facing the back wall (+X team) = th_r 90 deg; facing blue (+Y team) = th_r 0 = heading 90
        if (Math.abs(headingToTeam(Math.PI / 2)) > 1e-9 && Math.abs(headingToTeam(Math.PI / 2) - 360) > 1e-9) bad.append("heading 0 wrong; ");
        if (Math.abs(headingToTeam(0) - 90.0) > 1e-9) bad.append("heading 90 wrong; ");
        return bad.length() == 0 ? null : bad.toString();
    }
}

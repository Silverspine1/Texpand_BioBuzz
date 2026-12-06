package org.firstinspires.ftc.teamcode.fastvision;

/**
 * Three-wheel arc odometry in plain Java (the same maths as native/odo3 and the old ODO.java): two parallel pods + one
 * perpendicular pod. Frame: x forward, y left, heading counter-clockwise, centimetres, from the pose it was reset to.
 * Used here only to give the vision a pose prior; the odometry tuner (RustOdoTuner) owns the tuning.
 */
final class Odo3 {
    double x, y, h;
    private int lastL, lastR, lastB;
    private boolean init;

    void reset() {
        x = y = h = 0;
        init = false;
    }

    /** ticks are the raw encoder counts (sign already applied); cmPerTick = 0.1 / ticks-per-mm. */
    void update(int l, int r, int b, double cmPerTick, double trackCm, double perpOffsetCm) {
        if (!init) {
            lastL = l; lastR = r; lastB = b;
            init = true;
            return;
        }
        double dl = (l - lastL) * cmPerTick, dr = (r - lastR) * cmPerTick, db = (b - lastB) * cmPerTick;
        lastL = l; lastR = r; lastB = b;
        double dth = (dr - dl) / trackCm;
        double fwd = 0.5 * (dl + dr);
        double strafe = db - perpOffsetCm * dth;
        double s, c;
        if (Math.abs(dth) < 1e-6) {
            s = 1.0 - dth * dth / 6.0;
            c = dth / 2.0;
        } else {
            s = Math.sin(dth) / dth;
            c = (1.0 - Math.cos(dth)) / dth;
        }
        double lx = s * fwd - c * strafe, ly = c * fwd + s * strafe;
        double sh = Math.sin(h), ch = Math.cos(h);
        x += ch * lx - sh * ly;
        y += sh * lx + ch * ly;
        h += dth;
    }
}

package org.firstinspires.ftc.teamcode.fastvision;

/**
 * Ring buffer of the odometry pose in the TEAM frame (X cm, Y cm, heading deg) with System.nanoTime() stamps, about 2 s long. Record
 * once per loop; look the pose up at the time a camera frame was EXPOSED to know where odometry thought the robot was then.
 * Thread-safe (the vision workers ask for the prior of a frame while the loop records).
 */
public final class PoseHistory {
    private static final int CAP = 1024;
    private final long[] t = new long[CAP];
    private final double[] x = new double[CAP], y = new double[CAP], h = new double[CAP];
    private int n, head;     // head = index of the newest
    private static final long SPAN_NS = 2_000_000_000L;

    public synchronized void record(long nanos, double xCm, double yCm, double headingDeg) {
        if (n > 0 && nanos <= t[head]) return;           // time must move forward
        head = (head + 1) % CAP;
        t[head] = nanos;
        x[head] = xCm;
        y[head] = yCm;
        h[head] = headingDeg;
        if (n < CAP) n++;
    }

    public synchronized boolean isEmpty() {
        return n == 0;
    }

    public synchronized long newestNanos() {
        return n == 0 ? 0 : t[head];
    }

    public synchronized long oldestNanos() {
        return n == 0 ? 0 : t[(head - n + 1 + CAP) % CAP];
    }

    /**
     * Interpolated pose {X, Y, heading} at `nanos`, or null when the buffer is empty or `nanos` is more than `slackNs` outside what it
     * holds (older than ~2 s or in the future).
     */
    public synchronized double[] at(long nanos, long slackNs) {
        if (n == 0) return null;
        long newest = t[head], oldest = t[(head - n + 1 + CAP) % CAP];
        if (nanos > newest + slackNs || nanos < oldest - slackNs) return null;
        if (nanos >= newest) return new double[]{x[head], y[head], h[head]};
        if (nanos <= oldest) {
            int i = (head - n + 1 + CAP) % CAP;
            return new double[]{x[i], y[i], h[i]};
        }
        int hi = head;
        for (int k = 0; k < n - 1; k++) {
            int lo = (hi - 1 + CAP) % CAP;
            if (t[lo] <= nanos) {
                double f = (double) (nanos - t[lo]) / Math.max(1L, t[hi] - t[lo]);
                double dh = TeamFrame.wrap180(h[hi] - h[lo]);
                return new double[]{x[lo] + f * (x[hi] - x[lo]), y[lo] + f * (y[hi] - y[lo]), TeamFrame.norm360(h[lo] + f * dh)};
            }
            hi = lo;
        }
        return new double[]{x[hi], y[hi], h[hi]};
    }

    public double[] at(long nanos) {
        return at(nanos, 50_000_000L);
    }

    /** {speed cm/s, turn rate deg/s} around `nanos` (central difference over +-halfWindowNs), or null if it cannot be told. */
    public double[] motionAt(long nanos, long halfWindowNs) {
        double[] a = at(nanos - halfWindowNs, 0), b = at(nanos + halfWindowNs, 0);
        if (a == null || b == null) {
            // at the edge of the buffer: use whatever one-sided window exists
            double[] c = at(nanos, 20_000_000L);
            if (c == null) return null;
            if (a == null) a = c;
            if (b == null) b = c;
            long span = Math.max(1L, (b == c ? nanos : nanos + halfWindowNs) - (a == c ? nanos : nanos - halfWindowNs));
            return motion(a, b, span);
        }
        return motion(a, b, 2 * halfWindowNs);
    }

    private static double[] motion(double[] a, double[] b, long spanNs) {
        double dt = spanNs * 1e-9;
        if (dt <= 0) return new double[]{0, 0};
        return new double[]{Math.hypot(b[0] - a[0], b[1] - a[1]) / dt, Math.abs(TeamFrame.wrap180(b[2] - a[2])) / dt};
    }
}

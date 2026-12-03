package org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter;

/**
 * Two set-position servos on one geared shaft, both driven together except where one is out of range.
 *
 * A set-position Axon covers only `range` (about 355) of the 360 degrees of one shaft turn, and the turret needs
 * about 2.2 shaft turns. The two servos are mounted so their dead zones (the gap outside their range) sit at
 * different shaft angles. Normally BOTH have PWM on and get the same target. Only while the shaft is in, or is
 * about to cross, one servo's dead zone is that servo switched off (it must be programmed, Axon programmer "lost
 * signal", to release) and the other drives alone; it comes back on once the move no longer needs its dead zone.
 *
 * All angles here are in the encoder's raw frame (shaft degrees, any number of turns, not wrapped). Servo i
 * command u_i = dir_i * (q - rawZero_i) wrapped to [0,360); it is usable while margin <= u_i <= range_i - margin;
 * the servo position is u_i / range_i.
 *
 * A set-position servo given a target outside its range has unknown wrap behaviour, so this class never asks for
 * one: each servo's command is clamped to its usable range and the move is limited to `leash` ahead of the actual
 * shaft. A servo that cannot reach the whole move is switched off while the other can. A servo that was off only
 * comes back once the shaft is `reenter` degrees inside its range (so a shaft that is a little behind the
 * assumed position cannot get it commanded across its dead zone).
 *
 * How far apart the dead zones are decides how much room the handoffs have: the two unusable arcs are
 * (360 - range + 2 * margin) wide, so with the zones only 15 deg apart there are 4 deg between them and no room
 * for `reenter` at all. 90 to 180 deg apart leaves a hundred degrees or more.
 *
 * No FTC SDK dependency, so it runs in the plain-Java rig (tools/turret_servo_sim/java_rig, DualRig/ControllerRig).
 */
public class DualServoWrap {

    public final double[] range = {355, 355};
    public final double[] rawZero = {0, 0};
    public final double[] dir = {1, 1};

    /** Keep this far inside each end of the range. */
    public double margin = 1.5;

    /** Most the commanded point may lead the actual shaft, raw degrees. */
    public double leash = 120;

    /** A servo stays on while it can carry the whole move to within this many degrees. */
    public double switchGain = 0.5;

    /** A servo that was off only comes back this far inside its range. Set from the dead-zone spacing. */
    public double reenter = 0;
    /**
     * Extra re-entry margin per servo (deg): how far the real shaft may be from the given (estimated) position. The
     * controller sets it for the encoder's servo while the encoder is dead, so that servo is not switched back on while
     * the real shaft could still be in its dead zone (it would then be driven the long way round).
     */
    public final double[] reenterExtra = new double[2];

    /**
     * The servo that carries the encoder (0 or 1), or -1. Switching it off kills the encoder, and while it is off the
     * other servo has to drag its unpowered gearbox. So while it is usable but cannot carry the move it is kept ON and
     * told to hold the shaft where it is (position = the shaft position plus followLead, the distance the shaft moves
     * in the command latency), so it pulls neither way. It goes off only inside its own dead zone.
     */
    public int followIdx = -1;
    public double followLead = 0;
    /** The shaft position is only assumed: follow only when it is well inside the servo's range (reenter). */
    public boolean followStrict = false;

    private final boolean[] wasOn = new boolean[2];

    public static class Plan {
        /** Which servos should have PWM on this loop. Both false: the shaft is in both dead zones. */
        public final boolean[] on = new boolean[2];
        /** Position (0..1) for each servo that is on. */
        public final double[] position = new double[2];
        /** Raw-frame point being commanded (actual + reached). */
        public double carrot;
        /** Signed distance commanded from the actual shaft position (the larger of the servos that are on). */
        public double reached;
        /** The on/off pattern changed since the last plan. */
        public boolean switched;
        /** Shaft was in both dead zones: one servo is sent to the nearest end of its range. */
        public boolean fallback;
        /** This servo is on only to hold the shaft where it is (it does not drive). */
        public final boolean[] follow = new boolean[2];

        public int count() {
            return (on[0] ? 1 : 0) + (on[1] ? 1 : 0);
        }
    }

    public void reset() {
        wasOn[0] = wasOn[1] = false;
    }

    /** The caller overrode the plan and switched this servo off. */
    public void markOff(int i) {
        wasOn[i] = false;
    }

    public static double wrap360(double x) {
        return x - 360.0 * Math.floor(x / 360.0);
    }

    public static double wrap180(double x) {
        double w = wrap360(x);
        return w > 180 ? w - 360 : w;
    }

    /** Position of the shaft in servo i's own frame, 0..360. */
    public double servoU(int i, double q) {
        return wrap360(dir[i] * (q - rawZero[i]));
    }

    public boolean usable(int i, double q) {
        double u = servoU(i, q);
        return u >= margin - 1e-9 && u <= range[i] - margin + 1e-9;
    }

    /** Shaft angle (mod 360) at the middle of servo i's dead zone. */
    public double deadZoneCentre(int i) {
        return rawZero[i] + dir[i] * (range[i] + (360.0 - range[i]) / 2.0);
    }

    /** How far apart (deg, 0..180) the two dead zones are, centre to centre. */
    public double deadZoneSeparation() {
        return Math.abs(wrap180(deadZoneCentre(0) - deadZoneCentre(1)));
    }

    /** The separation the two dead zones need so the shaft is never in both. */
    public double requiredSeparation() {
        double a = 360.0 - range[0] + 2 * margin;
        double b = 360.0 - range[1] + 2 * margin;
        return (a + b) / 2.0;
    }

    public Plan plan(double actual, double target) {
        double delta = Math.max(-leash, Math.min(leash, target - actual));
        Plan p = new Plan();
        p.carrot = actual;

        boolean[] ok = new boolean[2];
        boolean[] elig = new boolean[2];
        boolean[] innerOk = new boolean[2];
        double[] ua = new double[2];
        // the extra margin may only use the room the dead-zone spacing leaves (else the other servo reaches its own dead
        // zone first and neither can drive)
        double reCap = Math.max(reenter, (deadZoneSeparation() - requiredSeparation()) / 2.0 - 1.0);
        for (int i = 0; i < 2; i++) {
            double lo = margin;
            double hi = range[i] - margin;
            ua[i] = servoU(i, actual);
            ok[i] = ua[i] >= lo - 1e-9 && ua[i] <= hi + 1e-9;
            double re = Math.min(reCap, reenter + Math.max(0, reenterExtra[i]));
            boolean inner = ua[i] >= lo + re - 1e-9 && ua[i] <= hi - re + 1e-9;
            innerOk[i] = ok[i] && inner;
            elig[i] = ok[i] && (wasOn[i] || inner);
        }
        if (!elig[0] && !elig[1]) {            // nothing passes the re-entry test: relax it rather than let go
            elig[0] = ok[0];
            elig[1] = ok[1];
        }

        if (!elig[0] && !elig[1]) {
            // Both dead zones: send the nearer servo to the nearest end of its range, the shortest way out.
            int best = 0;
            double bestD = Double.MAX_VALUE, bestEnd = 0, bestMove = 0;
            for (int i = 0; i < 2; i++) {
                double lo = margin, hi = range[i] - margin;
                double toHi = ua[i] - hi;                 // back down to the top end
                double toLo = (360.0 - ua[i]) + lo;       // on up through the wrap to the bottom end
                double d = Math.min(toHi, toLo);
                if (d < bestD) {
                    bestD = d;
                    best = i;
                    bestEnd = toHi <= toLo ? hi : lo;
                    bestMove = toHi <= toLo ? -toHi : toLo;
                }
            }
            p.on[best] = true;
            p.position[best] = bestEnd / range[best];
            p.reached = dir[best] * bestMove;
            p.carrot = actual + p.reached;
            p.fallback = true;
            p.switched = p.on[0] != wasOn[0] || p.on[1] != wasOn[1];
            wasOn[0] = p.on[0];
            wasOn[1] = p.on[1];
            return p;
        }

        double[] reach = new double[2];
        double[] endU = new double[2];
        for (int i = 0; i < 2; i++) {
            if (!elig[i]) continue;
            double lo = margin, hi = range[i] - margin;
            double ue = Math.max(lo, Math.min(hi, ua[i] + dir[i] * delta));
            endU[i] = ue;
            reach[i] = dir[i] * (ue - ua[i]);
        }

        // A servo stays on while it can carry the whole move (within switchGain). One that can't is about to hit its
        // dead zone: it goes off if the other can do better.
        double full = Math.abs(delta) - switchGain;
        boolean f0 = elig[0] && Math.abs(reach[0]) >= full;
        boolean f1 = elig[1] && Math.abs(reach[1]) >= full;
        if (f0 || f1) {
            p.on[0] = f0;
            p.on[1] = f1;
        } else {
            int best = !elig[0] ? 1 : !elig[1] ? 0 : Math.abs(reach[1]) > Math.abs(reach[0]) ? 1 : 0;
            p.on[best] = true;
        }

        // The encoder's servo stays on, following the shaft, while it can't drive but is not in its dead zone.
        // Only while the point it is told to follow is inside its range: clamped to its end it would hold the shaft
        // there against the driving servo (the two fight and the shaft stalls at the end of the follower's range until
        // the driver wins and lurches it on).
        if (followIdx >= 0 && elig[followIdx] && !p.on[followIdx] && (!followStrict || innerOk[followIdx])) {
            int c = followIdx;
            double lo = margin, hi = range[c] - margin;
            double u = servoU(c, actual + followLead);
            if (u >= lo && u <= hi) {
                p.on[c] = true;
                p.follow[c] = true;
                endU[c] = u;
            }
        }

        double far = 0;
        for (int i = 0; i < 2; i++) {
            if (!p.on[i]) continue;
            p.position[i] = endU[i] / range[i];
            if (!p.follow[i] && Math.abs(reach[i]) >= Math.abs(far)) far = reach[i];
        }
        p.reached = far;
        p.carrot = actual + far;
        p.switched = p.on[0] != wasOn[0] || p.on[1] != wasOn[1];
        wasOn[0] = p.on[0];
        wasOn[1] = p.on[1];
        return p;
    }
}

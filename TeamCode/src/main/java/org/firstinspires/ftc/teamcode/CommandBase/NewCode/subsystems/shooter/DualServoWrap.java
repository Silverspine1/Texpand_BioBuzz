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
 * shaft. A servo that cannot reach the whole move is switched off while the other can.
 *
 * No FTC SDK dependency, so it runs in the plain-Java rig (tools/turret_servo_sim/java_rig, DualRig).
 */
public class DualServoWrap {

    public final double[] range = {355, 355};
    public final double[] rawZero = {0, 0};
    public final double[] dir = {1, 1};

    /** Keep this far inside each end of the range. Two dead arcs must be further apart than 360 - range + 2 * margin. */
    public double margin = 3;

    /** Most the commanded point may lead the actual shaft, raw degrees. Keeps each command a short, unambiguous move. */
    public double leash = 120;

    /** Only hand over when the other servo gets this many degrees further toward the target. */
    public double switchGain = 0.5;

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

        public int count() {
            return (on[0] ? 1 : 0) + (on[1] ? 1 : 0);
        }
    }

    public void reset() {
        wasOn[0] = wasOn[1] = false;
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
        double[] reach = new double[2];
        double[] endU = new double[2];
        for (int i = 0; i < 2; i++) {
            double lo = margin;
            double hi = range[i] - margin;
            double ua = servoU(i, actual);
            ok[i] = ua >= lo - 1e-9 && ua <= hi + 1e-9;
            if (!ok[i]) continue;
            double ue = Math.max(lo, Math.min(hi, ua + dir[i] * delta));
            endU[i] = ue;
            reach[i] = dir[i] * (ue - ua);
        }

        // A servo stays on while it can carry the whole move (within switchGain). One that can't is about to hit its
        // dead zone: it goes off if the other can do better.
        double full = Math.abs(delta) - switchGain;
        boolean[] full_ = {ok[0] && Math.abs(reach[0]) >= full, ok[1] && Math.abs(reach[1]) >= full};
        if (full_[0] || full_[1]) {
            p.on[0] = full_[0];
            p.on[1] = full_[1];
        } else if (ok[0] || ok[1]) {
            int best = !ok[0] ? 1 : !ok[1] ? 0 : Math.abs(reach[1]) > Math.abs(reach[0]) ? 1 : 0;
            p.on[best] = true;
        } else {
            p.switched = wasOn[0] || wasOn[1];
            reset();
            return p;
        }

        double far = 0;
        for (int i = 0; i < 2; i++) {
            if (!p.on[i]) continue;
            p.position[i] = endU[i] / range[i];
            if (Math.abs(reach[i]) >= Math.abs(far)) far = reach[i];
        }
        p.reached = far;
        p.carrot = actual + far;
        p.switched = p.on[0] != wasOn[0] || p.on[1] != wasOn[1];
        wasOn[0] = p.on[0];
        wasOn[1] = p.on[1];
        return p;
    }
}

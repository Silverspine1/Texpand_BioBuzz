package org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter;

/**
 * Everything between the encoder reading and the two servo commands, with no FTC SDK in it (so the plain-Java rig
 * can run it against a physics model).
 *
 * Encoder: it is powered through its servo, so it reads garbage while that servo's PWM is off. While it is
 * unusable the shaft is ASSUMED to be at the point last commanded. When both servos have been on for
 * recoverSeconds, consecutive readings must agree with each other and be near the assumed position before it is
 * trusted again, then the position is re-synced from the reading (nearest turn to the assumed position).
 *
 * Command: the commanded point moves toward the target no faster than slewRate (shaft deg/s) and, while the encoder
 * is alive, never more than `leash` ahead of the real shaft. If the shaft is seen lagging that far behind, the rate
 * is cut automatically. The set-position servos only ever get small steps, never the whole target at once.
 *
 * The caller must report every servo output through noteOutputs() so the controller knows when the encoder lost power.
 */
public class DualServoController {

    public final DualServoWrap wrap = new DualServoWrap();

    // ---- tuning
    /** Fastest the commanded point advances (shaft deg/s). */
    public double slewRate = 300;
    /** Fastest the commanded point advances while the encoder is dead (shaft deg/s). */
    public double deadSlewRate = 150;
    /** Most the commanded point may lead the real shaft while the encoder is alive (shaft deg). */
    public double leash = 30;
    public double recoverSeconds = 0.15;
    public double confirmTol = 4;
    public int confirmLoops = 3;
    /** A resync more than this far from the assumed position is refused (until giveUpSeconds has passed). */
    public double plausibleDeg = 45;
    /** A reading under this many volts is a dead encoder (an Axon that is powered never reads this low for long). */
    public double minVolts = 0.05;
    public double giveUpSeconds = 1.5;
    /** One reading this far from the last is dropped as a spike (twice in a row it is believed). */
    public double spikeDeg = 90;
    /** 1 or 2: that servo carries the encoder. 0: not known (either servo off kills it). 3: never dies. */
    public int encoderServo = 0;

    // ---- state
    private boolean started;
    private double actual, cmd;
    private double lastLoss = -1e9;
    private double poweredSince;
    private boolean dead;
    private int confirmCount;
    private double confirmRef;
    private int spikeCount, stuckCount;
    /** Loops of an unmoving reading with the command well ahead before the encoder is declared untrustworthy. */
    public int stuckLoops = 8;
    private double velocity;
    private double rateScale = 1.0;
    private double deadLag;
    private final boolean[] hasLast = new boolean[2];
    private final double[] lastPos = new double[2];
    /** Biggest change of one servo's command between two loops while it stays on (shaft deg). */
    public double maxServoStepDeg = 60;
    /**
     * Cut the slew rate when the shaft is seen trailing the command by most of the leash. Off by default: the leash
     * already stops the command running ahead, and this made the commanded speed ramp down and slowly back up, which
     * showed as the turret stalling and then rushing.
     */
    public boolean adaptRate = false;
    private int resyncs, refusals;
    private double lastResyncErr;
    /** What happened this loop (encoder lost / back / refused / stuck); the caller drains and logs it. */
    public final java.util.ArrayList<String> events = new java.util.ArrayList<>();

    private void ev(double now, String s) {
        if (events.size() < 50) events.add(String.format(java.util.Locale.US, "%.3f %s", now, s));
    }

    /** Seconds since the last PWM pattern that cut the encoder's power. */
    public double secondsSinceLoss(double now) {
        return now - lastLoss;
    }

    public static class Out {
        public final boolean[] on = new boolean[2];
        public final double[] position = new double[2];
        public boolean switched, fallback, encoderDead;
        /** Where the shaft is taken to be, and the point commanded (raw frame, shaft deg, unwrapped). */
        public double actual, carrot;
    }

    public void start(double now, double reading) {
        started = true;
        actual = reading;
        cmd = reading;
        dead = false;
        lastLoss = -1e9;
        confirmCount = 0;
        spikeCount = 0;
        velocity = 0;
        hasLast[0] = hasLast[1] = false;
        wrap.reset();
    }

    public double actual() {
        return actual;
    }

    public double commanded() {
        return cmd;
    }

    public boolean encoderDead() {
        return dead;
    }

    /** Shaft speed from the encoder, deg/s (0 while it is dead). */
    public double velocity() {
        return dead ? 0 : velocity;
    }

    public double rateScale() {
        return rateScale;
    }

    /** How far the encoder was from the assumed position when it was last trusted again (deg): the jump the assumption hid. */
    public double lastResyncErr() {
        return lastResyncErr;
    }

    public int resyncs() {
        return resyncs;
    }

    public int refusals() {
        return refusals;
    }

    /** True if having these two servos' PWM on/off pattern kills the encoder's power. */
    public boolean killsEncoder(boolean on0, boolean on1) {
        if (encoderServo == 1) return !on0;
        if (encoderServo == 2) return !on1;
        if (encoderServo == 3) return false;
        return !on0 || !on1;
    }

    private boolean curOn0 = true, curOn1 = true;

    public void noteOutputs(double now, boolean on0, boolean on1) {
        curOn0 = on0;
        curOn1 = on1;
        if (killsEncoder(on0, on1)) lastLoss = now;
    }

    /** The servo that carries the encoder has had its PWM on (known carrier only). */
    private boolean carrierOn() {
        if (encoderServo == 1) return curOn0;
        if (encoderServo == 2) return curOn1;
        return false;
    }

    /** Idle: follow the encoder, command nothing. */
    public void observe(double now, double dt, double reading, double volts) {
        if (!started) start(now, reading);
        updateEncoder(now, dt, reading, volts);
        if (!dead) cmd = actual;
    }

    private void updateEncoder(double now, double dt, double reading, double volts) {
        // A powered encoder reads close to 0 V when the shaft is within a few degrees of its 0/360 wrap, so a low
        // voltage only means 'dead' when the servo that powers it is not on (or when the carrier is not known).
        boolean live = volts >= minVolts || (carrierOn() && now - lastLoss >= recoverSeconds);
        // Alive but the signal has gone: the encoder lost power for a reason the PWM pattern did not predict (for
        // instance encoderServo is set wrong). Treat it as a power loss.
        if (!dead && !live) {
            lastLoss = now;
            ev(now, "ENCODER SIGNAL GONE while believed alive (volts " + String.format(java.util.Locale.US, "%.3f", volts) + "): treated as a power loss");
        }
        boolean powered = live && now - lastLoss >= recoverSeconds;
        if (!powered) {
            // The shaft trails the command by a few tens of degrees when it moves; remember that gap so the assumed
            // position keeps trailing the command by the same amount instead of jumping up to it (that jump was
            // 20-30 deg, and showed as the resync error every time the encoder came back).
            if (!dead) deadLag = Math.max(-leash, Math.min(leash, cmd - actual));
            if (!dead) ev(now, "encoder OFF (no power / signal), assuming the shaft is at the commanded point " + String.format(java.util.Locale.US, "%.1f", cmd));
            dead = true;
            confirmCount = 0;
            poweredSince = -1;
        } else if (dead) {
            if (poweredSince < 0) poweredSince = now;
            if (confirmCount == 0 || Math.abs(DualServoWrap.wrap180(reading - confirmRef)) > confirmTol) {
                confirmRef = reading;
                confirmCount = 1;
            } else {
                confirmCount++;
            }
            double e = DualServoWrap.wrap180(reading - actual);
            boolean plausible = Math.abs(e) <= plausibleDeg || now - poweredSince > giveUpSeconds;
            if (confirmCount >= confirmLoops) {
                if (plausible) {
                    ev(now, String.format(java.util.Locale.US, "encoder BACK: reading %.1f vs assumed %.1f -> error %+.1f deg (confirmed over %d loops)", reading, actual, e, confirmCount));
                    actual += e;
                    lastResyncErr = e;
                    dead = false;
                    velocity = 0;
                    spikeCount = 0;
                    resyncs++;
                } else {
                    if (refusals < 1000) ev(now, String.format(java.util.Locale.US, "encoder reading REFUSED: %.1f vs assumed %.1f -> %+.1f deg is more than %.0f", reading, actual, e, plausibleDeg));
                    refusals++;
                }
            }
        } else {
            double e = DualServoWrap.wrap180(reading - actual);
            if (Math.abs(e) > spikeDeg && spikeCount < 2) {
                ev(now, String.format(java.util.Locale.US, "spike ignored: reading %.1f is %+.1f from %.1f", reading, e, actual));
                spikeCount++;
            } else {
                spikeCount = 0;
                if (dt > 0) velocity += 0.3 * (e / dt - velocity);
                actual += e;
            }
            // A reading that does not move while the command is far ahead of it: the servos are not moving the shaft, or
            // the encoder is frozen. Either way the reading cannot be believed, so treat it as a loss of power.
            if (Math.abs(e) < 0.3 && Math.abs(cmd - actual) > 0.6 * leash) {
                if (++stuckCount >= stuckLoops) {
                    ev(now, String.format(java.util.Locale.US, "encoder STUCK: reading %.1f has not moved while the command %.1f is far ahead of %.1f", reading, cmd, actual));
                    lastLoss = now;
                    stuckCount = 0;
                }
            } else {
                stuckCount = 0;
            }
        }
        if (dead) actual = cmd - deadLag;
    }

    /** One loop: update the encoder, then work out the servo commands that move toward target (raw frame). */
    public Out step(double now, double dt, double reading, double volts, double target) {
        if (!started) start(now, reading);
        updateEncoder(now, dt, reading, volts);
        dt = Math.max(dt, 0.001);

        // How far the shaft is seen to lag the command tells whether the servos keep up with the slew rate.
        if (!dead && adaptRate) {
            double lag = Math.abs(cmd - actual);
            if (lag > 0.8 * leash) rateScale = Math.max(0.2, rateScale * 0.97);
            else if (lag < 0.3 * leash) rateScale = Math.min(1.0, rateScale * 1.003);
        }

        // While the encoder is dead the commanded point follows a plain motion profile at deadSlewRate at most. With
        // no leash to hold it back it would otherwise run at the full slew rate to catch up with the target, which
        // the shaft cannot follow (servo 1 alone, servo 2 unpowered): the shaft then lags the assumed position by
        // 20-30 deg and the servo that comes back pulls it forward hard.
        double rate = dead ? Math.min(slewRate, deadSlewRate) : slewRate;
        double stepMax = rate * rateScale * dt;
        double c = cmd + Math.max(-stepMax, Math.min(stepMax, target - cmd));
        if (!dead) {
            // The leash only stops the command getting further ahead of the shaft. It never pulls it back: when the
            // encoder returns and the position is re-synced, a command already beyond the leash is held, not
            // dragged back (that was a reverse jerk of up to 20-30 deg every time control passed between servos).
            double hi = Math.max(actual + leash, cmd), lo = Math.min(actual - leash, cmd);
            c = Math.max(lo, Math.min(hi, c));
        }

        wrap.leash = 720;                         // c is already limited above
        DualServoWrap.Plan p = wrap.plan(actual, c);
        cmd = p.carrot;

        // A servo that stays on is never asked to move more than maxServoStepDeg from where it was last told to be.
        // If the assumed shaft position jumps (an encoder resync) so that a servo's next position is further than
        // that, it is switched off for the loop when the other one can drive, rather than sent across its range.
        for (int i = 0; i < 2; i++) {
            if (!p.on[i] || !hasLast[i]) continue;
            double stepDeg = (p.position[i] - lastPos[i]) * wrap.range[i];
            if (Math.abs(stepDeg) <= maxServoStepDeg) continue;
            if (p.on[1 - i]) {
                ev(now, String.format(java.util.Locale.US, "servo %d command would jump %.0f deg: switched off for this loop", i + 1, stepDeg));
                p.on[i] = false;
                wrap.markOff(i);
            } else {
                ev(now, String.format(java.util.Locale.US, "servo %d command step %.0f deg limited to %.0f", i + 1, stepDeg, maxServoStepDeg));
                p.position[i] = lastPos[i] + Math.signum(stepDeg) * maxServoStepDeg / wrap.range[i];
            }
        }
        for (int i = 0; i < 2; i++) {
            hasLast[i] = p.on[i];
            if (p.on[i]) lastPos[i] = p.position[i];
        }

        Out o = new Out();
        o.on[0] = p.on[0];
        o.on[1] = p.on[1];
        o.position[0] = p.position[0];
        o.position[1] = p.position[1];
        o.switched = p.switched;
        o.fallback = p.fallback;
        o.encoderDead = dead;
        o.actual = actual;
        o.carrot = p.carrot;
        return o;
    }
}

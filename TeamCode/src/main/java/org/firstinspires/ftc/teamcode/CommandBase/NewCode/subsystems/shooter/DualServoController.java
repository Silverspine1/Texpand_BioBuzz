package org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter;

/**
 * Everything between the encoder reading and the two servo commands, with no FTC SDK in it (so the plain-Java rig
 * can run it against a physics model).
 *
 * Encoder: it is powered through its servo, so it reads garbage while that servo's PWM is off. While it is
 * unusable the shaft position is ESTIMATED: it follows the commanded point with the lag the servos showed while the
 * encoder was alive (time constant tau, learned per direction), and while the encoder's servo is off and the other one
 * drags it alone, no faster than the lone-servo speed learned from earlier re-syncs (per direction). When the
 * encoder's servo has been on for recoverSeconds (the robot logs show the Axon encoder reading correctly 13-36 ms after
 * its PWM comes back), consecutive readings with a real voltage must move the way the estimate moves before the
 * encoder is trusted again; then the position is re-synced from the reading (nearest turn to the estimate) and the
 * commanded point is shifted with it, so it keeps the lead it had over the shaft.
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
    public double deadSlewMargin = 1.25;
    /** Only a sweep slower than this (shaft deg/s) lifts the blind profile speed: a step move is not trusted to carry on. */
    public double deadSlewMax = 250;
    private double vAtLoss;
    /** Keep the encoder's servo on, holding the shaft, instead of switching it off when it can't carry the move. */
    public boolean followCarrier = true;
    /** The shaft moves this far (seconds of travel) between a command and the servo acting on it. */
    public double followLatency = 0.06;
    /** Most the commanded point may lead the real shaft while the encoder is alive (shaft deg). */
    public double leash = 30;
    public double recoverSeconds = 0.05;
    public double confirmTol = 4;
    public int confirmLoops = 3;
    /** A resync more than this far from the assumed position is refused (until giveUpSeconds has passed). */
    public double plausibleDeg = 45;
    /** A reading under this many volts is a dead encoder (an Axon that is powered never reads this low for long). */
    public double minVolts = 0.05;
    /** A powered, consistent reading further than plausibleDeg is believed anyway after this long (s). */
    public double giveUpSeconds = 0.3;
    /** Readings under minVolts only count towards re-trusting the encoder after its servo has been on this long (s). */
    public double lowVoltsConfirmSeconds = 0.25;
    /**
     * Learn the servos' lag (tau) and the lone-servo speed and use them for the estimate while the encoder is dead.
     * false = the shaft is assumed to trail the command by the gap it had when the encoder died (the old behaviour).
     */
    public boolean learnModel = false;

    /**
     * Learn the servos' constant offset and speed lag from the encoder while it is alive and send the servos the
     * command that cancels them. The logs show the shaft ending up about 10 deg below the command whatever the
     * direction (a constant load or a zero offset), plus a lag of about 0.07 s of travel: moving one way it trails the
     * command by ~20 deg, the other way by ~2. While the encoder is dead the position cannot be corrected, and the
     * shaft ends up 15-30 deg off the profile: behind it one way (the servos then rush to catch up), ahead of it the
     * other (the servos pull it back, a reverse jerk). Cancelling the offset in the command removes both.
     */
    public boolean learnBias = true;

    /**
     * The lone servo (the encoder's servo off) puts the shaft off the profile by a roughly constant amount (logs: 12-21 deg
     * at every resync, the same sign whichever way the turret was going, while with both servos on it is about 0). It is
     * learned from the resync errors after stretches the lone servo mostly drove and cancelled in the command while it
     * drives alone (ramped in and out so the command does not jump).
     */
    public boolean learnLone = false;
    public double loneGain = 0.5, loneCompMax = 45, loneRampSeconds = 0.12;
    private double loneComp, loneRamp, loneResyncE;
    private boolean loneResyncPending;

    public double loneComp() {
        return loneComp;
    }

    /** Ease the allowed command lead down while the shaft is stuck and cut it while the shaft surges (see step()). */
    public boolean dynamicLead = false;
    public double leashMin = 6, leashFall = 150, leashRise = 70, stallRatio = 0.35, burstRatio = 1.4;
    private double leashDyn = -1;

    public double leashDyn() {
        return leashDyn < 0 ? leash : leashDyn;
    }
    public double biasTimeSeconds = 12;
    public double biasMax = 15;
    /** The offset is learned only after shaft and command have moved at the same speed for this long (s). */
    public double biasSteadySeconds = 0.3;
    private double steadyTime;
    /** Shaft lag per deg/s of travel used until the data separates it from the offset (negative: trails the command). */
    public double biasLagDefault = -0.07;
    private double bMx, bMy, bMxx, bMxy, bN;
    private double bias, biasK = -0.07;
    private double sentPrev, cmdVel;
    private boolean sentValid;

    /** Speed of the commanded point (shaft deg/s, signed, smoothed). */
    public double cmdVelocity() {
        return cmdVel;
    }

    public double bias() {
        return bias;
    }

    public double biasK() {
        return biasK;
    }
    /** On a re-sync, move the commanded point by the re-sync error too, so it keeps its lead over the real shaft. */
    public boolean shiftCommandOnResync = false;
    /** Start values / limits of the learned model. */
    public double tauInit = 0.07, tauMin = 0.02, tauMax = 0.25;
    public double loneSpeedInit = 1000, loneSpeedMin = 40, loneSpeedMax = 1000;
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
    /** Once the command stops while the encoder is dead, the assumed lag of the shaft fades out with this time constant (s). */
    public double lagFadeSeconds = 0.15;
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
    // ---- dead-reckoning model (index 0: shaft moving +, 1: moving -)
    private final double[] tau = new double[2];
    private final double[] loneSpeed = new double[2];
    private boolean modelInit;
    private double blindStartEst, blindPredTravel, blindLoneSecs, blindLoneTravel, blindLoneAbs, blindSecs, blindUnc;
    private final boolean[] loneLearned = new boolean[2];
    /** Cap of the extra re-entry margin for the encoder's servo while the encoder is dead (deg). */
    public double maxReenterExtra = 30;
    private boolean blindLearn;
    private double confirmPrevReading, confirmPrevEst;
    /** Re-sync error not yet applied to the commanded point (step() applies it, it knows the target). */
    private double pendingShift;
    private double lastEventTime = -1e9;
    private boolean stepping;
    private double lastSampledCmd = Double.NaN;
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
        pendingShift = 0;
        hasLast[0] = hasLast[1] = false;
        initModel();
        wrap.reset();
    }

    /** The learned model survives start() (it is a property of the turret, not of one test). */
    private void initModel() {
        if (modelInit) return;
        tau[0] = tau[1] = tauInit;
        loneSpeed[0] = loneSpeed[1] = loneSpeedInit;
        modelInit = true;
    }

    /** Learned servo lag (s) with the shaft moving + (0) or - (1). */
    public double tau(int dirIndex) {
        initModel();
        return tau[dirIndex];
    }

    /** Learned speed (shaft deg/s) of the shaft with the encoder's servo off and the other dragging it, + (0) or - (1). */
    public double loneSpeed(int dirIndex) {
        initModel();
        return loneSpeed[dirIndex];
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
        if (on0 != curOn0 || on1 != curOn1) lastEventTime = now;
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
        stepping = false;
        if (!started) start(now, reading);
        updateEncoder(now, dt, reading, volts);
        if (!dead) cmd = actual;
    }

    /** One servo on, the encoder's servo off: the lone servo drags the unpowered one. */
    private boolean lone() {
        return (curOn0 ^ curOn1) && !carrierOn() && encoderServo != 3;
    }

    /** Encoder dead: move the estimated shaft position one loop toward the commanded point. */
    private void propagate(double dt) {
        double before = actual;
        if (!learnModel) {
            if (lone()) blindLoneSecs += dt;
            // The shaft only trails a moving command. Kept at rest, the lag left the estimate up to `leash` short for good: the
            // encoder's servo stayed off, and on the next move it came back at the wrong end and dragged the shaft a whole turn.
            if (Math.abs(cmdVel) < 0.3 * vAtLoss) deadLag *= Math.exp(-dt / lagFadeSeconds);
            actual = cmd - deadLag;
        } else {
            double gap = cmd - actual;
            int s = gap >= 0 ? 0 : 1;
            double step = gap * Math.min(1.0, dt / tau[s]);
            if (lone()) {
                double cap = loneSpeed[s] * dt;
                step = Math.max(-cap, Math.min(cap, step));
                blindLoneSecs += dt;
                blindLoneTravel += step;
                blindLoneAbs += Math.abs(step);
                // how far behind the estimate the real shaft might be: 60% of the lone travel until the lone speed this
                // way has been measured once (logs: the lone servo made 40-70% of the commanded travel), 25% after that
                blindUnc = Math.min(maxReenterExtra, blindUnc + Math.abs(step) * (loneLearned[s] ? 0.25 : 0.6));
            }
            actual += step;
        }
        blindPredTravel += actual - before;
        blindSecs += dt;
    }

    /**
     * The encoder came back e degrees from the estimate. If the lone servo carried most of that blind stretch, its
     * real speed is learned: slower than estimated -> the lone-servo speed is lowered toward what it really did,
     * faster -> raised. Robot logs: servo 1 alone moved the shaft at 50-95 deg/s one way (command 132) and at full
     * speed the other way, which made the estimate 11-29 deg ahead of the shaft every time one way.
     */
    private void learnFromResync(double now, double e) {
        if (!learnModel || !blindLearn) return;
        // only a stretch that went one way (a turnaround in the middle says nothing about the speed)
        if (blindLoneSecs < 0.08 || Math.abs(blindLoneTravel) < 6 || Math.abs(blindLoneTravel) < 0.9 * blindLoneAbs) return;
        double sign = blindLoneTravel > 0 ? 1 : -1;
        int s = sign > 0 ? 0 : 1;
        loneLearned[s] = true;
        // The error is put down to the lone stretch (the rest of the blind stretch, both servos on, is short). The two
        // servos catch up roughly a third of it between switching the encoder's servo back on and the re-sync (rig,
        // proportional servos), so the error is scaled by 1.5; repeated re-syncs converge either way.
        double predSpeed = Math.abs(blindLoneTravel) / blindLoneSecs;
        double obs = Math.max(0, predSpeed + 1.5 * sign * e / blindLoneSecs);
        double ratio = obs / Math.max(1e-6, predSpeed);
        double old = loneSpeed[s];
        if (ratio < 0.95) {
            // the cap was not what held the estimate back: take the observed speed outright, otherwise blend
            loneSpeed[s] = old > 1.5 * predSpeed ? obs : old + 0.7 * (obs - old);
        } else if (ratio > 1.05) {
            loneSpeed[s] = old + 0.7 * (obs - old);
        }
        loneSpeed[s] = Math.max(loneSpeedMin, Math.min(loneSpeedMax, loneSpeed[s]));
        if (Math.abs(loneSpeed[s] - old) > 1) {
            ev(now, String.format(java.util.Locale.US, "model: shaft moving %s with the encoder's servo off went %.0f%% of the estimate -> lone speed %.0f -> %.0f deg/s",
                    s == 0 ? "+" : "-", 100 * ratio, old > 999 ? Double.POSITIVE_INFINITY : old, loneSpeed[s]));
        }
    }

    private void updateEncoder(double now, double dt, double reading, double volts) {
        initModel();
        if (dead) propagate(Math.max(0, dt));
        boolean on = carrierOn();
        // A powered encoder reads close to 0 V when the shaft is within a few degrees of its 0/360 wrap, so a low
        // voltage only means 'dead' when the servo that powers it is not on (or when the carrier is not known).
        boolean live = volts >= minVolts || (on && now - lastLoss >= recoverSeconds);
        // Alive but the signal has gone. With the carrier on this is a power loss the PWM pattern did not predict (for
        // instance encoderServo is set wrong); with it off it is just the decay after switching it off.
        if (!dead && !live) {
            lastLoss = now;
            if (on || encoderServo == 0) {
                ev(now, "ENCODER SIGNAL GONE while believed alive (volts " + String.format(java.util.Locale.US, "%.3f", volts) + "): treated as a power loss");
            }
        }
        boolean powered = live && now - lastLoss >= recoverSeconds;
        if (!powered) {
            if (!dead) {
                // the old model: the shaft keeps trailing the command by the gap it had when the encoder died
                deadLag = Math.max(-leash, Math.min(leash, cmd - actual));
                ev(now, String.format(java.util.Locale.US, "encoder OFF (no power / signal) at %.1f, command %.1f: estimating the shaft position", actual, cmd));
                blindStartEst = actual;
                vAtLoss = Math.abs(cmdVel);
                blindPredTravel = 0;
                blindLoneSecs = 0;
                blindLoneTravel = 0;
                blindLoneAbs = 0;
                blindUnc = 0;
                blindSecs = 0;
                blindLearn = stepping;
            }
            dead = true;
            confirmCount = 0;
            poweredSince = -1;
        } else if (dead) {
            if (poweredSince < 0) poweredSince = now;
            // Readings count only with a real voltage (a dead Axon encoder reads 0 V), except after a while (a shaft
            // parked within a few degrees of the encoder's wrap reads under minVolts legitimately). Consecutive readings
            // must move the way the estimate moves; comparing them with the first one, as before, failed whenever the
            // shaft was moving and kept the encoder 'dead' for 0.15-0.3 s after it was back.
            boolean good = volts >= minVolts || now - poweredSince >= lowVoltsConfirmSeconds;
            if (!good) {
                confirmCount = 0;
            } else if (confirmCount == 0) {
                confirmCount = 1;
            } else {
                double dr = DualServoWrap.wrap180(reading - confirmPrevReading);
                double de = actual - confirmPrevEst;
                // (a reading that stays exactly put while the shaft is meant to be moving is a frozen, not a live, one)
                boolean frozen = Math.abs(de) > 0.5 && Math.abs(dr) < 0.05;
                if (!frozen && Math.abs(dr - de) <= confirmTol + 0.5 * Math.abs(de)) confirmCount++;
                else confirmCount = 1;
            }
            confirmPrevReading = reading;
            confirmPrevEst = actual;
            double e = DualServoWrap.wrap180(reading - actual);
            boolean plausible = Math.abs(e) <= plausibleDeg || now - poweredSince > giveUpSeconds;
            if (confirmCount >= confirmLoops) {
                if (plausible) {
                    ev(now, String.format(java.util.Locale.US, "encoder BACK: reading %.1f vs estimated %.1f -> error %+.1f deg (confirmed over %d loops, %.3f s after power, blind %.3f s)",
                            reading, actual, e, confirmCount, now - poweredSince, blindSecs));
                    learnFromResync(now, e);
                    if (learnLone && stepping && blindSecs > 0.1 && blindLoneSecs >= 0.6 * blindSecs) {
                        loneResyncE = e;
                        loneResyncPending = true;
                    }
                    actual += e;
                    if (stepping && shiftCommandOnResync) pendingShift += e;
                    lastResyncErr = e;
                    lastEventTime = now;
                    dead = false;
                    velocity = 0;
                    spikeCount = 0;
                    stuckCount = 0;
                    resyncs++;
                } else {
                    if (refusals < 1000) ev(now, String.format(java.util.Locale.US, "encoder reading REFUSED: %.1f vs estimated %.1f -> %+.1f deg is more than %.0f", reading, actual, e, plausibleDeg));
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
            // The servos' lag behind the command while both are on and the shaft moves steadily: the estimate uses it
            // while the encoder is dead.
            if (learnModel && stepping && curOn0 && curOn1 && now - lastEventTime > 0.3 && Math.abs(velocity) > 40) {
                double lead = cmd - actual;
                if (lead * velocity > 0 && Math.abs(lead) < 0.8 * leash) {
                    int s = velocity > 0 ? 0 : 1;
                    double obs = Math.max(tauMin, Math.min(tauMax, lead / velocity));
                    tau[s] += 0.02 * (obs - tau[s]);
                }
            }
            // A reading that does not move while the command is far ahead of it: the servos are not moving the shaft, or
            // the encoder is frozen. With the carrier known and powered (a real voltage) the encoder is not frozen: the
            // shaft really is stuck (in the logs: the gears had skipped and the servos fought), and calling the
            // encoder dead then only replaced a true reading by a wrong estimate. So only when the carrier is unknown.
            // A powered Axon read through the hub's ADC changes by at least one step (0.11 deg) every few loops even on a
            // stalled shaft (logs: 29.02 / 29.13 alternating every 2-4 loops), so with the carrier on only a reading
            // frozen to the last digit counts (a wrongly set encoderServo with a frozen dead reading).
            boolean trusted = on && volts >= minVolts;
            boolean still = trusted ? Math.abs(e) < 0.02 : Math.abs(e) < 0.3;
            int need = stuckLoops;
            if (still && Math.abs(cmd - actual) > 0.6 * leash) {
                if (++stuckCount >= need) {
                    ev(now, String.format(java.util.Locale.US, "encoder STUCK: reading %.1f has not moved while the command %.1f is far ahead of %.1f", reading, cmd, actual));
                    lastLoss = now;
                    stuckCount = 0;
                }
            } else {
                stuckCount = 0;
            }
        }
    }

    /** One loop: update the encoder, then work out the servo commands that move toward target (raw frame). */
    public Out step(double now, double dt, double reading, double volts, double target) {
        stepping = true;
        if (!started) start(now, reading);
        updateEncoder(now, dt, reading, volts);
        dt = Math.max(dt, 0.001);

        // A re-sync moved the shaft position by e: move the command with it so it keeps its lead over the real shaft.
        // Holding it where it was (the previous build) left it 25-45 deg ahead of a shaft that had fallen behind (both
        // servos then pulled flat out: the 'very fast' catch-up), or behind a shaft that had got ahead (the servos held
        // it back: the pause). Never shifted past the target.
        // Learn the plant: (shaft - command sent) = bias + biasK * travel speed, from loops where the encoder is alive.
        steadyTime = Math.abs(velocity - cmdVel) < 25 ? steadyTime + dt : 0;
        if (learnBias && sentValid && !dead && stepping && now - lastEventTime > 0.3 && steadyTime > biasSteadySeconds) {
            double y = actual - sentPrev, x = cmdVel;
            bN += 1;
            double a = Math.max(dt / biasTimeSeconds, 1.0 / (bN + 15));
            bMx += a * (x - bMx);
            bMy += a * (y - bMy);
            bMxx += a * (x * x - bMxx);
            bMxy += a * (x * y - bMxy);
            double var = bMxx - bMx * bMx;
            double k = biasLagDefault;
            if (var > 600 && bN > 30) k = Math.max(-0.3, Math.min(0, (bMxy - bMx * bMy) / var));
            biasK = k;
            bias = Math.max(-biasMax, Math.min(biasMax, bMy - k * bMx));
        }
        if (pendingShift != 0) {
            double c0 = cmd + pendingShift;
            if ((c0 - target) * (cmd - target) < 0) c0 = target;
            cmd = c0;
            pendingShift = 0;
        }

        // How far the shaft is seen to lag the command tells whether the servos keep up with the slew rate.
        if (!dead && adaptRate) {
            double lag = Math.abs(cmd - actual);
            if (lag > 0.8 * leash) rateScale = Math.max(0.2, rateScale * 0.97);
            else if (lag < 0.3 * leash) rateScale = Math.min(1.0, rateScale * 1.003);
        }

        // While the encoder is dead the commanded point moves at deadSlewRate at most, and (with the learned model) no
        // more than the leash ahead of the ESTIMATED shaft, which itself moves no faster than the lone servo has been
        // seen to manage. Otherwise the command runs away from a lone servo dragging the unpowered encoder servo (the
        // shaft lagged 11-29 deg in the logs) and the servo that comes back pulls it forward hard.
        // Stick-slip: the logs show the shaft sitting still with the command 20-30 deg ahead of it (both servos pushing
        // flat out), then breaking free and surging at 3x the target speed. That surge is what skips the gears. So while
        // the shaft is stuck the allowed lead is eased down, and it is raised again slowly: the shaft breaks away at the
        // smallest lead that moves it, not at the maximum. While it surges the lead is cut so the servos stop pushing.
        if (leashDyn < 0) leashDyn = leash;
        if (dynamicLead && !dead) {
            double v = Math.abs(velocity), vt = Math.abs(cmdVel);
            double lead = Math.abs(cmd - actual);
            boolean wants = Math.abs(target - cmd) > 3 && vt > 20;
            if (wants && v < stallRatio * vt && lead > 0.5 * leashDyn) leashDyn = Math.max(leashMin, leashDyn - leashFall * dt);
            else if (v > burstRatio * Math.max(vt, 30) && lead > 8) leashDyn = Math.max(leashMin, Math.min(leashDyn, lead * 0.6));
            else leashDyn = Math.min(leash, leashDyn + leashRise * dt);
        } else if (!dynamicLead) {
            leashDyn = leash;
        }

        // The blind profile speed: deadSlewRate, but never slower than the speed the command was already moving at
        // when the encoder went (times deadSlewMargin), so a faster sweep is not slowed down at every crossing.
        double rate = dead ? Math.min(slewRate, Math.max(deadSlewRate, vAtLoss <= deadSlewMax ? deadSlewMargin * vAtLoss : 0)) : slewRate;
        double stepMax = rate * rateScale * dt;
        double c = cmd + Math.max(-stepMax, Math.min(stepMax, target - cmd));
        if (dynamicLead && !dead) {
            // here the lead limit may also pull the command back toward the shaft (never behind it)
            c = Math.max(actual - leashDyn, Math.min(actual + leashDyn, c));
            if ((target - actual) * (actual - c) > 0) c = actual;
        } else if (!dead || learnModel) {
            // The leash only stops the command getting further ahead of the shaft; it never pulls it back by itself
            // (a re-sync shifts it by the re-sync error above, which keeps it on the same side of the shaft).
            double hi = Math.max(actual + leash, cmd), lo = Math.min(actual - leash, cmd);
            c = Math.max(lo, Math.min(hi, c));
            // The shaft is already past the command on its way to the target: bring the command up to the shaft rather
            // than have the servos hold it back (a pause).
            if (!dead && (target - actual) * (actual - c) > 0) c = actual;
        }

        wrap.followIdx = followCarrier ? (encoderServo == 1 ? 0 : encoderServo == 2 ? 1 : -1) : -1;
        wrap.followLead = dead ? 0 : velocity * followLatency;
        wrap.followStrict = dead;
        for (int i = 0; i < 2; i++) wrap.reenterExtra[i] = 0;
        if (dead && learnModel && (encoderServo == 1 || encoderServo == 2)) wrap.reenterExtra[encoderServo - 1] = blindUnc;
        wrap.leash = 720;                         // c is already limited above
        // The command that makes the shaft end up at c: cancel the learned offset and the speed lag. The profile
        // point (cmd) stays where the profile put it; only what is sent to the servos is shifted.
        double vNow = (c - cmd) / dt;
        cmdVel += 0.3 * (vNow - cmdVel);
        if (loneResyncPending) {
            loneComp = Math.max(-loneCompMax, Math.min(loneCompMax, loneComp - loneGain * loneResyncE));
            loneResyncPending = false;
            ev(now, String.format(java.util.Locale.US, "lone-servo offset: resync error %+.1f -> command correction while it drives alone now %+.1f deg", loneResyncE, loneComp));
        }
        loneRamp = lone() ? Math.min(1, loneRamp + dt / loneRampSeconds) : Math.max(0, loneRamp - dt / (0.6 * loneRampSeconds));
        double comp = (learnBias ? -bias - biasK * cmdVel : 0) + (learnLone ? loneComp * loneRamp : 0);
        double cSent = c + comp;
        DualServoWrap.Plan p = wrap.plan(actual, cSent);
        cmd = p.carrot - comp;
        sentPrev = p.carrot;
        sentValid = !p.fallback;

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

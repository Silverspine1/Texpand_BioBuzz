package org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.CommandBase.LoopProfiler;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.TurretDualServoTuning;
import org.firstinspires.ftc.teamcode.CommandBase.TurretLog;

import java.io.File;
import java.io.FileInputStream;
import java.io.InputStream;
import java.util.Locale;
import java.util.Properties;

/**
 * THE turret position controller: two Axon servos in SET-POSITION mode on one geared shaft, handing the shaft from one
 * to the other at each servo's dead zone (DualServoWrap / DualServoController hold the logic, this class is the robot
 * side: hardware, calibration file, target resolution). It replaces SetTurretAngle (the old continuous-rotation speed
 * controller).
 *
 * Needs the calibration made by the "Turret Dual Servo Test" OpMode (button A), saved to turret_dual_servo.properties on
 * the hub. Without it the turret is held at the mounting position (its middle) and targets are ignored: status() says so.
 *
 * Every loop update() reads the encoder, runs the controller and sets the servos. The encoder is powered through servo 2,
 * so it is dead while that servo is off; the controller assumes the shaft follows the commanded point through those
 * stretches. The turret angle and speed are then published into the AxonEncoder (external mode), so everything that
 * reads encoder.getTurretAngle() / getVelocity() sees the estimate.
 *
 * The turret angle is 0 at the mounting position (the turret's middle, "straight forward") when the program starts.
 */
public class DualServoTurret {

    public static final String CAL_FILE = "turret_dual_servo.properties";
    /** MANUAL debug mode: how fast the stick moves the target (turret deg/s per unit of power). */
    public static final double MANUAL_DEG_PER_SEC = 90.0;

    private final ServoImplEx[] servos = new ServoImplEx[2];
    private AxonEncoder encoder;
    public final DualServoController ctl = new DualServoController();
    private final DualServoWrap wrap = ctl.wrap;
    private final double[] baseZero = {0, 0};

    private boolean calibrated = false;
    private int detectedCarrier = 0;
    private String status = "not initialised";

    /** Controller raw frame (shaft deg, unwrapped) at turret angle 0. */
    private double r0;

    private double requested = 0, tolerance = 1.0;
    private boolean active = false;
    private double resolvedTarget = 0;

    // turret log bookkeeping: how often and how far the aim is changed
    private long lastUpdateNs, lastSetTargetNs;
    private int targetCalls;
    private double lastTargetStep;
    private boolean lastDead;

    private long t0Nanos;
    private double lastT;
    private double now;
    private boolean started;

    private double turretAngle, turretVelocity, carrotTurret;
    private DualServoController.Out out = new DualServoController.Out();
    private boolean outValid;
    private final double[] sentPos = {Double.NaN, Double.NaN};
    private int handoffs;

    // ---- setup -------------------------------------------------------------------------------------------

    /** Where the turret was when the previous program stopped (see {@link #snapshot()}). */
    public static final class Snapshot {
        double turretDeg, r0;
        final double[] zeroCorr = new double[2];
    }

    /** The turret's present state, for the next program; null when the position is not known. */
    public Snapshot snapshot() {
        if (!started || !calibrated || startupFault) return null;
        Snapshot s = new Snapshot();
        s.turretDeg = turretAngle;
        s.r0 = r0;
        s.zeroCorr[0] = zeroCorr[0];
        s.zeroCorr[1] = zeroCorr[1];
        return s;
    }

    private boolean resumed;

    /** True when init() carried on from a snapshot: the angle is already known, so it must not be zeroed at PLAY. */
    public boolean resumed() {
        return resumed;
    }

    public void init(HardwareMap hw, AxonEncoder enc) {
        init(hw, enc, null);
    }

    /**
     * @param previous where the turret was left, or null. The shaft turns more than twice per turret turn, so centring a turret
     *                 left far round can end a whole shaft turn out; with a snapshot it is held where it is instead.
     */
    public void init(HardwareMap hw, AxonEncoder enc, Snapshot previous) {
        encoder = enc;
        servos[0] = hw.get(ServoImplEx.class, "turretServo1");
        servos[1] = hw.get(ServoImplEx.class, "turretServo2");
        for (ServoImplEx s : servos) {
            s.setPwmRange(new PwmControl.PwmRange(TurretDualServoTuning.pwmLowUs, TurretDualServoTuning.pwmHighUs));
        }
        loadCalibration();
        t0Nanos = System.nanoTime();
        now = 0;
        lastT = 0;
        applyTuning();
        // Staged start: the encoder's servo goes to the mounting position ALONE, the shaft is read, and the other servo is only
        // brought in once the shaft is where that servo's own mounting position would put it. Both servos at once, when the
        // shaft is not where they both expect it, make them pull against each other (they turn opposite ways and skip).
        if (previous != null && resume(hw, previous)) {
            started = true;
            return;
        }
        startupCheck(hw);
        applyTuning();
        // Any position command powers the servo port (and so the encoder). The mounting position puts the turret at its middle.
        if (startupFault) driveCarrierOnly(); else driveMount();
        ctl.start(now, encoder.getRawDegrees());
        r0 = ctl.actual();
        publish();
        started = true;
    }

    public boolean isCalibrated() {
        return calibrated && !startupFault;
    }

    public String status() {
        return status;
    }

    private double mountPos(int servo) {
        double p = TurretDualServoTuning.midPosition;
        if (servo == 1) p += TurretDualServoTuning.servo2OffsetDeg / TurretDualServoTuning.assumedRangeDeg;
        return Math.max(0, Math.min(1, p));
    }

    // ---- staged start -------------------------------------------------------------------------------------

    /** Extra zero correction found at start for each servo (shaft deg): a tooth that slipped since the calibration. */
    private final double[] zeroCorr = {0, 0};
    private boolean startupFault = false;
    private String startupNote = "";
    /** Startup deviations beyond this are corrected for; beyond maxCorrection the other servo is not used at all. */
    private static final double STARTUP_TOLERANCE_DEG = 5, STARTUP_MAX_CORRECTION_DEG = 80, STARTUP_CARRIER_MAX_DEG = 60;

    private double expectedRaw(int servo) {
        return DualServoWrap.wrap360(wrap.rawZero[servo] + wrap.dir[servo] * mountPos(servo) * wrap.range[servo]);
    }

    private int carrierIndex() {
        int c = TurretDualServoTuning.encoderServo >= 0 ? TurretDualServoTuning.encoderServo : detectedCarrier;
        return c == 1 ? 0 : c == 2 ? 1 : -1;
    }

    private void driveCarrierOnly() {
        int c = Math.max(0, carrierIndex());
        setServos(c == 0, mountPos(0), c == 1, mountPos(1));
    }

    /** Wait (up to maxSeconds) for the encoder reading to stop moving; returns the reading, NaN if it never settles. */
    private double settleReading(java.util.List<com.qualcomm.hardware.lynx.LynxModule> hubs, double maxSeconds) {
        long t0 = System.nanoTime();
        double last = Double.NaN, still = -1;
        while ((System.nanoTime() - t0) / 1e9 < maxSeconds) {
            try {
                Thread.sleep(15);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
            for (com.qualcomm.hardware.lynx.LynxModule h : hubs) h.clearBulkCache();
            double el = (System.nanoTime() - t0) / 1e9;
            double r = encoder.getRawDegrees(), v = encoder.getVoltage();
            if (v >= 0.05 && !Double.isNaN(last) && Math.abs(wrap180(r - last)) < 0.8) {
                if (still < 0) still = el;
                if (el - still >= 0.25 && el >= 0.4) return r;
            } else {
                still = -1;
            }
            last = r;
        }
        return Double.isNaN(last) ? Double.NaN : last;
    }

    /** A first reading further than this (shaft deg) from the snapshot means the turret was turned by hand. */
    private static final double RESUME_MAX_DEG = 45;
    /** Closer than this (shaft deg) to an end of its range, the encoder's servo is not used to hold the shaft. */
    private static final double RESUME_END_DEG = 15;

    /** The position that holds servo i at a shaft angle (its nearest end inside the dead zone). */
    private double holdPos(int i, double raw) {
        double u = DualServoWrap.wrap360(wrap.dir[i] * (raw - wrap.rawZero[i]));
        if (u > (wrap.range[i] + 360) / 2) u = 0;
        return Math.min(u, wrap.range[i]) / wrap.range[i];
    }

    /** Hold the turret where the snapshot says it is, if the encoder agrees. false = centre it as usual. */
    private boolean resume(HardwareMap hw, Snapshot s) {
        int ci = carrierIndex();
        java.util.List<com.qualcomm.hardware.lynx.LynxModule> hubs = hw.getAll(com.qualcomm.hardware.lynx.LynxModule.class);
        if (!calibrated || ci < 0 || hubs == null) return false;
        zeroCorr[0] = s.zeroCorr[0];
        zeroCorr[1] = s.zeroCorr[1];
        applyTuning();
        double expected = s.r0 + AxonEncoder.TURRET_DIRECTION * s.turretDeg * encoder.getGearRatio();
        double[] pos = {holdPos(0, expected), holdPos(1, expected)};
        // Near its dead zone the encoder's servo could go round the long way: the other servo holds the shaft then, and the encoder's
        // servo is only powered for a moment, to check the reading.
        boolean nearEnd = Math.min(pos[ci], 1 - pos[ci]) * wrap.range[ci] < RESUME_END_DEG;
        setServos(ci == 0 || nearEnd, pos[0], ci == 1 || nearEnd, pos[1]);
        double first = firstReading(hubs);
        double rc = Double.isNaN(first) || Math.abs(wrap180(first - expected)) > RESUME_MAX_DEG ? Double.NaN
                : nearEnd ? first : settleReading(hubs, 2.0);
        if (Double.isNaN(rc) || Math.abs(wrap180(rc - expected)) > RESUME_MAX_DEG) {
            zeroCorr[0] = zeroCorr[1] = 0;
            applyTuning();
            return false;
        }
        double turret = s.turretDeg + AxonEncoder.TURRET_DIRECTION * wrap180(rc - expected) / encoder.getGearRatio();
        ctl.start(now, rc);
        if (nearEnd) setServos(ci != 0, pos[0], ci != 1, pos[1]);
        r0 = rc - AxonEncoder.TURRET_DIRECTION * turret * encoder.getGearRatio();
        resumed = true;
        publish();
        status += String.format(Locale.US, " | carried on from the auto at %.0f deg", turret);
        return true;
    }

    /** The first believable encoder reading after its servo is powered, before the servo has moved the shaft far; NaN if none. */
    private double firstReading(java.util.List<com.qualcomm.hardware.lynx.LynxModule> hubs) {
        long t0 = System.nanoTime();
        double last = Double.NaN, low = Double.NaN;
        while ((System.nanoTime() - t0) / 1e9 < 0.3) {
            try {
                Thread.sleep(5);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return Double.NaN;
            }
            for (com.qualcomm.hardware.lynx.LynxModule h : hubs) h.clearBulkCache();
            double v = encoder.getVoltage(), r = encoder.getRawDegrees();
            if (v < 0.05) {
                low = r;
                last = Double.NaN;
                continue;
            }
            low = Double.NaN;
            if (!Double.isNaN(last) && Math.abs(wrap180(r - last)) < 12) return last;
            last = r;
        }
        return low;      // powered for 0.3 s and still about 0 V: the shaft is at the encoder's 0 / 360 wrap
    }

    private void startupCheck(HardwareMap hw) {
        int ci = carrierIndex();
        if (!calibrated || ci < 0) {
            startupNote = calibrated ? "startup check skipped (encoder's servo unknown)" : "";
            return;
        }
        int oi = 1 - ci;
        java.util.List<com.qualcomm.hardware.lynx.LynxModule> hubs = hw.getAll(com.qualcomm.hardware.lynx.LynxModule.class);
        if (hubs == null) return;
        driveCarrierOnly();
        double rc = settleReading(hubs, 2.0);
        if (Double.isNaN(rc)) {
            startupFault = true;
            startupNote = "startup: the encoder never settled with servo " + (ci + 1) + " alone";
            status += " | " + startupNote;
            return;
        }
        double dCarrier = wrap180(rc - expectedRaw(ci));
        double dOther = wrap180(rc - expectedRaw(oi));
        StringBuilder note = new StringBuilder(String.format(Locale.US,
                "startup: servo %d alone put the encoder at %.1f deg (calibration expects %.1f for it, %.1f for servo %d)",
                ci + 1, rc, expectedRaw(ci), expectedRaw(oi), oi + 1));
        if (Math.abs(dCarrier) > STARTUP_CARRIER_MAX_DEG) {
            startupFault = true;
            note.append(String.format(Locale.US, "; %.0f deg from where the calibration puts it: the turret is blocked or the calibration is stale", dCarrier));
        } else if (Math.abs(dOther) <= STARTUP_TOLERANCE_DEG) {
            note.append("; both servos agree");
        } else if (Math.abs(dOther) <= STARTUP_MAX_CORRECTION_DEG) {
            zeroCorr[oi] = dOther;
            note.append(String.format(Locale.US, "; servo %d disagrees by %+.1f deg (a gear tooth slipped since the calibration): its zero is corrected for this run", oi + 1, dOther));
        } else {
            startupFault = true;
            note.append(String.format(Locale.US, "; servo %d disagrees by %+.1f deg: too much to correct. Turret held by servo %d alone. Check the gears, then re-run 'Turret Dual Servo Test' (A)", oi + 1, dOther, ci + 1));
        }
        startupNote = note.toString();
        status += " | " + startupNote;
        try (java.io.Writer w = new java.io.FileWriter(AppUtil.getInstance().getSettingsFile("turret_startup_log.txt"))) {
            w.write(startupNote + "\n");
        } catch (Exception ignored) {
        }
    }

    private void driveMount() {
        setServos(true, mountPos(0), true, mountPos(1));
    }

    private void loadCalibration() {
        File f = AppUtil.getInstance().getSettingsFile(CAL_FILE);
        if (!f.exists()) {
            calibrated = false;
            status = "NOT CALIBRATED (no " + CAL_FILE + "): run 'Turret Dual Servo Test' and press A. Turret held at its middle.";
            return;
        }
        Properties p = new Properties();
        try (InputStream in = new FileInputStream(f)) {
            p.load(in);
            for (int i = 0; i < 2; i++) {
                double range = Double.parseDouble(p.getProperty("range" + i));
                double dir = Double.parseDouble(p.getProperty("dir" + i));
                double zero = Double.parseDouble(p.getProperty("rawZero" + i));
                if (!(range >= 150 && range <= 365) || !(dir == 1 || dir == -1) || Double.isNaN(zero)) {
                    throw new IllegalArgumentException("bad value");
                }
                baseZero[i] = zero;
                wrap.dir[i] = dir;
                wrap.range[i] = range;
            }
            detectedCarrier = Integer.parseInt(p.getProperty("encoderServo", "0"));
            double savedOffset = Double.parseDouble(p.getProperty("servo2OffsetDeg", "NaN"));
            double savedMid = Double.parseDouble(p.getProperty("midPosition", "NaN"));
            if (!(Math.abs(savedOffset - TurretDualServoTuning.servo2OffsetDeg) < 0.5)
                    || !(Math.abs(savedMid - TurretDualServoTuning.midPosition) < 0.001)) {
                calibrated = false;
                status = String.format(Locale.US, "NOT CALIBRATED: the saved calibration used servo 2 offset %.1f / mid %.3f, now %.1f / %.3f. Re-run 'Turret Dual Servo Test' (A).",
                        savedOffset, savedMid, TurretDualServoTuning.servo2OffsetDeg, TurretDualServoTuning.midPosition);
                return;
            }
            calibrated = true;
            status = String.format(Locale.US, "calibrated (range %.0f, dir %+.0f, encoder on servo %d)", wrap.range[0], wrap.dir[0], detectedCarrier);
        } catch (Exception e) {
            calibrated = false;
            status = "NOT CALIBRATED: " + CAL_FILE + " unreadable (" + e.getMessage() + "). Re-run 'Turret Dual Servo Test' (A).";
        }
    }

    /** Dashboard settings (TurretDualServoTuning) into the controller; called every loop so they are live. */
    private void applyTuning() {
        wrap.margin = TurretDualServoTuning.marginDeg;
        wrap.switchGain = TurretDualServoTuning.switchGainDeg;
        ctl.slewRate = TurretDualServoTuning.slewDegPerSec;
        ctl.deadSlewRate = TurretDualServoTuning.deadSlewDegPerSec;
        ctl.followCarrier = TurretDualServoTuning.followCarrier;
        ctl.followLatency = TurretDualServoTuning.followLatencySeconds;
        ctl.learnModel = TurretDualServoTuning.learnServoModel;
        ctl.learnBias = TurretDualServoTuning.learnBias;
        ctl.dynamicLead = TurretDualServoTuning.dynamicLead;
        ctl.learnLone = TurretDualServoTuning.learnLoneOffset;
        ctl.leashMin = TurretDualServoTuning.leashMinDeg;
        ctl.leashFall = TurretDualServoTuning.leashFallDegPerSec;
        ctl.leashRise = TurretDualServoTuning.leashRiseDegPerSec;
        ctl.stallRatio = TurretDualServoTuning.stallSpeedRatio;
        ctl.burstRatio = TurretDualServoTuning.burstSpeedRatio;
        ctl.shiftCommandOnResync = TurretDualServoTuning.shiftCommandOnResync;
        ctl.leash = TurretDualServoTuning.leashDeg;
        ctl.recoverSeconds = TurretDualServoTuning.encoderRecoverSeconds;
        ctl.giveUpSeconds = TurretDualServoTuning.encoderGiveUpSeconds;
        ctl.minVolts = TurretDualServoTuning.encoderMinVolts;
        ctl.confirmTol = TurretDualServoTuning.encoderConfirmTolDeg;
        ctl.confirmLoops = TurretDualServoTuning.encoderConfirmLoops;
        ctl.plausibleDeg = TurretDualServoTuning.encoderPlausibleDeg;
        ctl.encoderServo = TurretDualServoTuning.encoderServo >= 0 ? TurretDualServoTuning.encoderServo : detectedCarrier;
        if (calibrated) {
            wrap.rawZero[0] = DualServoWrap.wrap360(baseZero[0] + TurretDualServoTuning.zeroTrim1Deg + zeroCorr[0]);
            wrap.rawZero[1] = DualServoWrap.wrap360(baseZero[1] + TurretDualServoTuning.zeroTrim2Deg + zeroCorr[1]);
            double slack = wrap.deadZoneSeparation() - wrap.requiredSeparation();
            wrap.reenter = Math.max(0, Math.min(TurretDualServoTuning.reenterMarginDeg, slack / 2.0 - 1.0));
        }
    }

    // ---- frames ------------------------------------------------------------------------------------------

    private double toRaw(double turretDeg) {
        return r0 + AxonEncoder.TURRET_DIRECTION * turretDeg * encoder.getGearRatio();
    }

    private double toTurret(double raw) {
        return AxonEncoder.TURRET_DIRECTION * (raw - r0) / encoder.getGearRatio();
    }

    /** Declare the turret's present position to be angle 0 ("straight forward"). */
    public void zeroHere() {
        r0 = ctl.actual();
        active = false;
        publish();
    }

    // ---- commands ----------------------------------------------------------------------------------------

    /** Aim the turret at angle (turret deg, any equivalent angle: the nearest one inside the travel limit is used). */
    public void setTarget(double angle, double tol, boolean useExtraRange) {
        if (Double.isNaN(angle) || Double.isInfinite(angle)) return;
        lastSetTargetNs = System.nanoTime();
        targetCalls++;
        lastTargetStep = wrap180(angle - requested);
        requested = angle;
        tolerance = Math.abs(tol);
        active = true;
    }

    public void setTarget(double angle, double tol) {
        setTarget(angle, tol, false);
    }

    /** No aim: the turret is held where it is (both servos stay powered, so the encoder stays alive). */
    public void stop() {
        active = false;
    }

    /** MANUAL debug: move the target with a stick, power -1..1 (MANUAL_DEG_PER_SEC at full power). */
    public void nudge(double power, double dt) {
        if (Math.abs(power) < 1e-3) {
            if (active) requested = resolvedTarget;
            return;
        }
        double base = active ? resolvedTarget : turretAngle;
        requested = clampTravel(base + power * MANUAL_DEG_PER_SEC * dt);
        active = true;
    }

    private static double wrap180(double x) {
        return DualServoWrap.wrap180(x);
    }

    private double clampTravel(double a) {
        if (TurretDualServoTuning.continuous) return a;
        double lim = Math.abs(TurretDualServoTuning.limitDeg);
        return Math.max(-lim, Math.min(lim, a));
    }

    /** The equivalent of angle (mod 360) inside the travel limit that is nearest the present angle. */
    private double resolve(double angle) {
        if (TurretDualServoTuning.continuous) return turretAngle + wrap180(angle - turretAngle);
        double lim = Math.abs(TurretDualServoTuning.limitDeg);
        double best = Double.NaN;
        for (int n = -3; n <= 3; n++) {
            double c = angle + 360.0 * n;
            if (Math.abs(c) <= lim && (Double.isNaN(best) || Math.abs(c - turretAngle) < Math.abs(best - turretAngle))) best = c;
        }
        if (Double.isNaN(best)) best = Math.max(-lim, Math.min(lim, wrap180(angle)));      // behind the travel limits: the nearest end
        return best;
    }

    // ---- per loop ----------------------------------------------------------------------------------------

    /** Call once per loop, after the target for this loop has been set. */
    public void update() {
        if (!started) return;
        long u0 = System.nanoTime();
        double gapMs = lastUpdateNs == 0 ? Double.NaN : (u0 - lastUpdateNs) / 1e6;   // the real update period of the turret
        lastUpdateNs = u0;
        double t = (u0 - t0Nanos) / 1e9;
        double dt = Math.max(0.001, Math.min(0.1, t - lastT));
        lastT = t;
        now = t;
        applyTuning();

        long tEnc = LoopProfiler.t();
        double reading = encoder.getRawDegrees();
        double volts = encoder.getVoltage();
        LoopProfiler.add(LoopProfiler.TUR_ENCODER, tEnc);
        outValid = false;
        long tStep = LoopProfiler.t();
        boolean switchedNow = false;
        if (!calibrated || startupFault) {
            ctl.observe(now, dt, reading, volts);
            LoopProfiler.add(LoopProfiler.TUR_STEP, tStep);
            if (startupFault) driveCarrierOnly(); else driveMount();
        } else {
            if (active) {
                resolvedTarget = resolve(requested);
                out = ctl.step(now, dt, reading, volts, toRaw(resolvedTarget));
            } else {
                out = ctl.step(now, dt, reading, volts, ctl.commanded());
                resolvedTarget = turretAngle;
            }
            LoopProfiler.add(LoopProfiler.TUR_STEP, tStep);
            outValid = true;
            if (out.switched) {
                handoffs++;
                switchedNow = true;
            }
            setServos(out.on[0], out.position[0], out.on[1], out.position[1]);
            carrotTurret = toTurret(out.carrot);
        }
        publish();
        // ---- continuous turret log (append-only, /sdcard/FIRST/logs/turret_log.csv) ----
        double costMs = (System.nanoTime() - u0) / 1e6;
        long tLog = LoopProfiler.t();
        boolean dead = ctl.encoderDead();
        if (TurretLog.due()) {
            if (switchedNow) TurretLog.event("servo handoff #" + handoffs);
            if (dead != lastDead) TurretLog.event(dead ? "encoder LOST" : "encoder back");
            LoopProfiler lp = LoopProfiler.active();
            double targetAgeMs = lastSetTargetNs == 0 ? Double.NaN : (u0 - lastSetTargetNs) / 1e6;
            TurretLog.row(gapMs, costMs, lp == null ? Double.NaN : lp.lastInsideMs(), active, requested, resolvedTarget, turretAngle,
                    turretVelocity, resolvedTarget - turretAngle, carrotTurret, sentPos[0], sentPos[1], reading, volts, dead, ctl.bias(), handoffs,
                    targetAgeMs, lastTargetStep, targetCalls, (startupFault ? 1 : 0) | (calibrated ? 0 : 2));
            targetCalls = 0;
        }
        lastDead = dead;
        LoopProfiler.add(LoopProfiler.TUR_LOG, tLog);
    }

    private void publish() {
        turretAngle = toTurret(ctl.actual());
        turretVelocity = AxonEncoder.TURRET_DIRECTION * ctl.velocity() / encoder.getGearRatio();
        encoder.setExternal(turretAngle, turretVelocity);
    }

    private void setServos(boolean on0, double pos0, boolean on1, double pos1) {
        long tw = LoopProfiler.t();
        setServosInner(on0, pos0, on1, pos1);
        LoopProfiler.add(LoopProfiler.TUR_SERVO_WRITE, tw);
    }

    // isPwmEnabled() is a blocking round trip to the hub (~1.3 ms each, 4 per loop before this cache), and a setPosition to
    // the pulse the servo already has costs the same again. Keep our own copy of both and only talk to the hub on a change.
    private final int[] pwmState = {-1, -1};      // -1 unknown, 0 off, 1 on
    private final int[] lastPulse = {-1, -1};     // last position sent, in 1/2000 steps (the hub's 1 us resolution)

    private void setServosInner(boolean on0, double pos0, boolean on1, double pos1) {
        ctl.noteOutputs(now, on0, on1);
        sentPos[0] = on0 ? Math.max(0, Math.min(1, pos0)) : Double.NaN;
        sentPos[1] = on1 ? Math.max(0, Math.min(1, pos1)) : Double.NaN;
        // servos going off are switched off before any come on, so a handoff never has a moment of both fighting
        if (!on0) pwmOff(0);
        if (!on1) pwmOff(1);
        if (on0) pwmOn(0, sentPos[0]);
        if (on1) pwmOn(1, sentPos[1]);
    }

    private void pwmOff(int i) {
        if (pwmState[i] < 0) pwmState[i] = servos[i].isPwmEnabled() ? 1 : 0;
        if (pwmState[i] == 1) servos[i].setPwmDisable();
        pwmState[i] = 0;
        lastPulse[i] = -1;
    }

    private void pwmOn(int i, double pos) {
        int q = (int) Math.round(pos * 2000.0);
        if (pwmState[i] != 1 || q != lastPulse[i]) servos[i].setPosition(pos);
        lastPulse[i] = q;
        if (pwmState[i] < 0) pwmState[i] = servos[i].isPwmEnabled() ? 1 : 0;
        if (pwmState[i] == 0) servos[i].setPwmEnable();
        pwmState[i] = 1;
    }


    // ---- state for displays and gates --------------------------------------------------------------------

    public boolean isActive() {
        return active;
    }

    /** True while the position comes from the encoder (not assumed through a servo hand-over). */
    public boolean positionTrusted() {
        return calibrated && !startupFault && !ctl.encoderDead();
    }

    public boolean atTarget() {
        return active && calibrated && !startupFault && Math.abs(resolvedTarget - turretAngle) <= tolerance;
    }

    public double getTargetPosition() {
        return resolvedTarget;
    }

    public double getActualPosition() {
        return turretAngle;
    }

    public double getVelocity() {
        return turretVelocity;
    }

    public double getPositionError() {
        return resolvedTarget - turretAngle;
    }

    /** The point the servos are being told to reach (turret deg): the motion profile. */
    public double getProfilePosition() {
        return carrotTurret;
    }

    public double getProfileVelocity() {
        return AxonEncoder.TURRET_DIRECTION * ctl.cmdVelocity() / encoder.getGearRatio();
    }

    /** The learned offset between command and shaft (shaft deg). */
    public double getOutput() {
        return ctl.bias();
    }

    /** Servo 1 position written this loop (NaN when it is off). */
    public double getServoCommand() {
        return sentPos[0];
    }

    public double getServoCommand2() {
        return sentPos[1];
    }

    public boolean encoderDead() {
        return ctl.encoderDead();
    }

    public int handoffs() {
        return handoffs;
    }

    /** One line for the displays. */
    public String statusLine() {
        if (!calibrated || startupFault) return status;
        return String.format(Locale.US, "%s | servo1 %s servo2 %s | encoder %s | bias %+.1f deg", active ? "tracking" : "holding",
                Double.isNaN(sentPos[0]) ? "off" : String.format(Locale.US, "%.3f", sentPos[0]),
                Double.isNaN(sentPos[1]) ? "off" : String.format(Locale.US, "%.3f", sentPos[1]),
                ctl.encoderDead() ? "BLIND (assumed)" : "ok", ctl.bias());
    }
}

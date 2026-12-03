package org.firstinspires.ftc.teamcode.CommandBase.NewCode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.AxonEncoder;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.DualServoWrap;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.FileWriter;
import java.io.InputStream;
import java.io.OutputStream;
import java.io.Writer;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Properties;

/*
 * Turret driven by the two Axon servos in SET-POSITION mode (see DualServoWrap): both servos run together, and one
 * is switched off only while it is out of range (or about to be) and the other is still in range. Separate from the
 * normal turret code: it does not touch SetTurretAngle, ShooterController or the saved tune.
 *
 * The Axon encoder (turretEncoder) is powered through its servo, so it goes dead while that servo's PWM is off.
 * While it is dead the turret position is taken to be the commanded point (no feedback); it is re-synced from the
 * real reading a moment after both servos are on again. Two encoders would remove this.
 *
 * Setting up:
 *  - Program BOTH servos in the Axon programmer: set-position mode, range ~355, lost signal = RELEASE.
 *  - INIT drives both servos to the mounting position (servo 2 shifted by servo2OffsetDeg) and holds them there.
 *    Put the turret in its middle, fit both horns, then press A.
 *  - A: swings both servos together (mid, +, -, mid), measures direction and range from the encoder, works out
 *    where each servo's zero and dead zone sit, saves it, and makes the turret's middle angle 0.
 *
 * Gamepad 1:  A calibrate (turret swings about 40 deg each way)   X set-position test   Y tracking test
 *             B stop the test and hold here   D-pad up: back to the mounting position   left bumper: this is turret 0
 * STOP switches both servos off.
 */
@TeleOp(name = "Turret Dual Servo Test", group = "Tuning")
public class TurretDualServoTest extends OpMode {

    private static final String CAL_FILE = "turret_dual_servo.properties";
    private static final String LOG_FILE = "turret_dual_servo_log.csv";
    private static final int LOG_MAX_LINES = 40000;
    private static final double CAL_SWING = 0.25;         // mid, mid+0.25, mid-0.25, mid
    private static final int CAL_SAMPLES = 12;

    private enum Mode {IDLE, CALIBRATE, STEPS, TRACK}

    private final ServoImplEx[] servos = new ServoImplEx[2];
    private final DualServoWrap wrap = new DualServoWrap();
    private AxonEncoder encoder;
    private List<LynxModule> hubs;

    private Mode mode = Mode.IDLE;
    private boolean calibrated = false;
    private String calStatus = "none: fit the horns at the mounting position, then press A";
    /** Idle drives the mounting position (true) or holds where the turret is (false, needs calibration). */
    private boolean holdMount = true;

    // Raw frame of the encoder at turret 0.
    private double r0;

    // Encoder power: it is dead while the servo that carries it has PWM off.
    private double loopNow;
    private double lastLossTime = -10;
    private boolean wasDead = false;
    private boolean encoderDead = false;
    /** Where the shaft is taken to be while the encoder is dead (raw frame): the point last commanded. */
    private double estRaw;
    /** The point last commanded (raw frame). While the encoder is dead the estimate chases it at assumedShaftSpeed. */
    private double lastCarrotRaw;
    private double lastLoopTime;

    private boolean lastA, lastB, lastX, lastY, lastLB, lastUp, lastRB, lastDown, lastRight;
    /** Tracking past the limit (D-pad right): the target is not clamped to limitDeg. */
    private boolean trackOver;
    private static final double LIMIT_DEFAULT = 140.0;
    private double modeStart;
    private double targetTurret;
    private double carrotTurret;
    private DualServoWrap.Plan plan = new DualServoWrap.Plan();
    private int handoffs;
    private double lastHandoffTime = -10;
    private double errAfterHandoff;

    // Calibration state
    private int calPhase;
    private double calPhaseStart, calStillSince;
    private double calFirst, calSum;
    private int calSampleCount;
    private final double[] calRaw = new double[4];

    // Step test state
    private double[] steps = {0};
    private int stepIndex;
    private double stepStart, stepInSince, stepPeak;
    private double stepFrom;
    private boolean stepSettled;
    private final List<String> stepResults = new ArrayList<>();

    // Tracking metrics
    private double trackSumSq, trackMax, trackStart;
    private int trackN;

    private final StringBuilder log = new StringBuilder();
    private int logLines;

    @Override
    public void init() {
        // The team OpModes (OpModeEX) run the hubs in MANUAL bulk caching and clear the cache every loop. This OpMode
        // does not extend OpModeEX, so it has to do the same, or the analog encoder read can stay stale between loops.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        servos[0] = hardwareMap.get(ServoImplEx.class, "turretServo1");
        servos[1] = hardwareMap.get(ServoImplEx.class, "turretServo2");
        for (ServoImplEx s : servos) {
            s.setPwmRange(new PwmControl.PwmRange(TurretDualServoTuning.pwmLowUs, TurretDualServoTuning.pwmHighUs));
        }
        encoder = new AxonEncoder();
        encoder.init(hardwareMap, "turretEncoder");
        loadCalibration();
        // Any position command powers the servo port 5 V (and so the encoder). Mounting position, held from now on.
        driveMount();
        zeroHere();
        log.append("t,mode,target,carrot,actual,err,on1,pos1,on2,pos2,encoderDead,handoffs,gate\n");
        telemetry.addLine("Servos are at the mounting position. Turret to its middle, fit the horns, then START and press A.");
        telemetry.addData("calibration", calStatus);
        telemetry.update();
    }

    @Override
    public void init_loop() {
        // Keep the servos commanded (and the encoder powered) while waiting for START.
        for (LynxModule hub : hubs) hub.clearBulkCache();
        loopNow = getRuntime();
        driveMount();
        telemetry.addData("servos", "mounting position: servo 1 %.3f, servo 2 %.3f", mountPos(0), mountPos(1));
        telemetry.addData("encoder raw / volts", "%.1f deg / %.3f V", encoder.getRawDegrees(), encoder.getVoltage());
        telemetry.addData("calibration", calStatus);
        telemetry.update();
    }

    @Override
    public void start() {
        zeroHere();
    }

    private void zeroHere() {
        encoder.zeroHere();
        r0 = encoder.getRawDegrees();
        estRaw = r0;
        lastCarrotRaw = r0;
    }

    // ---- mounting position -------------------------------------------------------------------------------

    private double mountPos(int servo) {
        double p = TurretDualServoTuning.midPosition;
        if (servo == 1) p += TurretDualServoTuning.servo2OffsetDeg / TurretDualServoTuning.assumedRangeDeg;
        return p;
    }

    private void driveMount() {
        setServos(true, mountPos(0), true, mountPos(1));
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double now = getRuntime();
        loopNow = now;
        applyTuning();

        // Encoder: live only if its servo has had PWM on for a moment. While dead, don't read it.
        encoderDead = now - lastLossTime < TurretDualServoTuning.encoderRecoverSeconds;
        double dt = Math.max(0, Math.min(0.1, now - lastLoopTime));
        lastLoopTime = now;
        if (encoderDead) {
            // No feedback: the shaft is assumed to travel toward the last commanded point at a finite speed, not to
            // arrive at once. Jumping straight to it would hand the shaft back to the other servo while it is still
            // short of that servo's range.
            double speed = TurretDualServoTuning.assumedShaftSpeedDegPerSec;
            if (speed <= 0) {
                estRaw = lastCarrotRaw;       // assume it is already where it was told to go
            } else {
                double step = speed * dt;
                estRaw += Math.max(-step, Math.min(step, lastCarrotRaw - estRaw));
            }
            wasDead = true;
        } else {
            if (wasDead) {
                encoder.resyncNearest(estRaw - r0, r0);
                wasDead = false;
            }
            encoder.UpdatePosition();
        }

        boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y, lb = gamepad1.left_bumper;
        boolean up = gamepad1.dpad_up;
        boolean rb = gamepad1.right_bumper, down = gamepad1.dpad_down, right = gamepad1.dpad_right;
        if (rb && !lastRB) TurretDualServoTuning.limitDeg += TurretDualServoTuning.extendStepDeg;
        if (down && !lastDown) TurretDualServoTuning.limitDeg = LIMIT_DEFAULT;
        lastRB = rb;
        lastDown = down;
        lastRight = right;
        if (b && !lastB) stopAll();
        if (lb && !lastLB && mode == Mode.IDLE && !encoderDead) zeroHere();
        if (up && !lastUp && mode == Mode.IDLE) holdMount = true;
        if (a && !lastA && mode == Mode.IDLE) startCalibration(now);
        if (x && !lastX && mode == Mode.IDLE && requireCalibration()) startSteps(now);
        if (y && !lastY && mode == Mode.IDLE && requireCalibration()) startTrack(now, false);
        if (right && !lastRight && mode == Mode.IDLE && requireCalibration()) startTrack(now, true);
        lastA = a;
        lastB = b;
        lastX = x;
        lastY = y;
        lastLB = lb;
        lastUp = up;

        double actual = actualTurret();
        switch (mode) {
            case CALIBRATE:
                stepCalibration(now);
                break;
            case STEPS:
                stepSteps(now, actual);
                break;
            case TRACK:
                stepTrack(now, actual);
                break;
            default:
                break;
        }

        if (mode == Mode.STEPS || mode == Mode.TRACK) {
            driveToward(now);
        } else if (mode == Mode.IDLE) {
            idle();
        }
        showTelemetry(now, actual);
        logLoop(now, actual);
    }

    @Override
    public void stop() {
        disableAll();
        writeLog();
    }

    // ---- frames ------------------------------------------------------------------------------------------

    /** Turret degrees -> encoder raw frame (shaft degrees, not wrapped). */
    private double toRaw(double turretDeg) {
        return r0 + AxonEncoder.TURRET_DIRECTION * turretDeg * encoder.getGearRatio();
    }

    private double toTurret(double raw) {
        return AxonEncoder.TURRET_DIRECTION * (raw - r0) / encoder.getGearRatio();
    }

    /** Where the shaft is: the encoder, or the commanded point while the encoder is dead. */
    private double actualRaw() {
        return encoderDead ? estRaw : r0 + encoder.getTotalPosition();
    }

    private double actualTurret() {
        return toTurret(actualRaw());
    }

    private void applyTuning() {
        wrap.margin = TurretDualServoTuning.marginDeg;
        wrap.leash = TurretDualServoTuning.leashDeg;
        wrap.switchGain = TurretDualServoTuning.switchGainDeg;
    }

    // ---- servo power -------------------------------------------------------------------------------------

    private boolean killsEncoder(boolean on0, boolean on1) {
        int e = TurretDualServoTuning.encoderServo;
        if (e == 1) return !on0;
        if (e == 2) return !on1;
        return !on0 || !on1;
    }

    /** Servos going off are switched off before any come on, so a handoff never has a moment of both fighting. */
    private void setServos(boolean on0, double pos0, boolean on1, double pos1) {
        if (killsEncoder(on0, on1)) lastLossTime = loopNow;
        if (!on0) servos[0].setPwmDisable();
        if (!on1) servos[1].setPwmDisable();
        if (on0) {
            servos[0].setPosition(Math.max(0, Math.min(1, pos0)));
            if (!servos[0].isPwmEnabled()) servos[0].setPwmEnable();
        }
        if (on1) {
            servos[1].setPosition(Math.max(0, Math.min(1, pos1)));
            if (!servos[1].isPwmEnabled()) servos[1].setPwmEnable();
        }
    }

    private void disableAll() {
        setServos(false, 0, false, 0);
    }

    private void stopAll() {
        mode = Mode.IDLE;
        wrap.reset();
        holdMount = !calibrated;     // before calibration there is no map of the servos, so the only thing it can do is the mounting position
    }

    /**
     * Between tests: drive the mounting position until calibrated; after that hold where the turret is (each servo
     * in range commanded to its own present position). With idleHold off both servos are switched off instead,
     * which also kills the encoder.
     */
    private void idle() {
        if (!TurretDualServoTuning.idleHold) {
            disableAll();
            return;
        }
        if (holdMount || !calibrated) {
            driveMount();
            return;
        }
        double q = actualRaw();
        DualServoWrap.Plan hold = wrap.plan(q, q);
        if (hold.count() == 0) return;
        setServos(hold.on[0], hold.position[0], hold.on[1], hold.position[1]);
        lastCarrotRaw = q;
    }

    private boolean requireCalibration() {
        if (!calibrated) calStatus = "NOT CALIBRATED: press A first";
        return calibrated;
    }

    // ---- calibration -------------------------------------------------------------------------------------

    private void startCalibration(double now) {
        mode = Mode.CALIBRATE;
        calPhase = 0;
        calPhaseStart = now;
        calStillSince = -1;
        calSampleCount = 0;
        calStatus = "running";
    }

    /** Commanded base position for the phase: mid, mid + swing, mid - swing, mid. */
    private double calBase(int phase) {
        double mid = TurretDualServoTuning.midPosition;
        return phase == 1 ? mid + CAL_SWING : phase == 2 ? mid - CAL_SWING : mid;
    }

    private void stepCalibration(double now) {
        double base = calBase(calPhase);
        double shift2 = TurretDualServoTuning.servo2OffsetDeg / TurretDualServoTuning.assumedRangeDeg;
        setServos(true, base, true, base + shift2);

        boolean still = Math.abs(encoder.getVelocity()) < TurretDualServoTuning.calStillTurretDegPerSec;
        if (!still) calStillSince = -1;
        else if (calStillSince < 0) calStillSince = now;
        double elapsed = now - calPhaseStart;
        boolean settled = elapsed >= TurretDualServoTuning.calSettleMinSeconds && calStillSince >= 0 && now - calStillSince > 0.15;
        if (!settled && elapsed < TurretDualServoTuning.calSettleMaxSeconds) {
            calSampleCount = 0;
            return;
        }
        // Out of time without a clean rest: take the reading anyway. Real faults (no movement, wrong direction, wild
        // range) are caught by the checks in finishCalibration.

        // Absolute encoder angle averaged over a few loops (not the running total, which mis-signs fast moves).
        if (calSampleCount == 0) {
            calFirst = encoder.getRawDegrees();
            calSum = 0;
        } else {
            calSum += DualServoWrap.wrap180(encoder.getRawDegrees() - calFirst);
        }
        calSampleCount++;
        if (calSampleCount < CAL_SAMPLES) return;
        calRaw[calPhase] = DualServoWrap.wrap360(calFirst + calSum / (CAL_SAMPLES - 1));
        calSampleCount = 0;

        if (calPhase < 3) {
            calPhase++;
            calPhaseStart = now;
            calStillSince = -1;
            return;
        }
        finishCalibration();
    }

    private void finishCalibration() {
        double mid = calRaw[0];
        double plus = DualServoWrap.wrap180(calRaw[1] - mid);
        double minus = DualServoWrap.wrap180(calRaw[2] - mid);
        double back = DualServoWrap.wrap180(calRaw[3] - mid);
        String readings = String.format(Locale.US, "encoder: mid %.1f, +0.25 -> %+.1f, -0.25 -> %+.1f, back at mid %+.1f deg", mid, plus, minus, back);

        double expected = CAL_SWING * TurretDualServoTuning.assumedRangeDeg;
        if (Math.abs(plus) < 10 && Math.abs(minus) < 10) {
            failCalibration(readings + ". The shaft did not move: servos not in set-position mode, horns not fitted, or the encoder is not on a servo that is driven.");
            return;
        }
        if (plus * minus >= 0) {
            failCalibration(readings + ". The two swings went the same way: the servos fight each other (one is reversed relative to the other) or a hard stop was hit.");
            return;
        }
        double range = (Math.abs(plus) + Math.abs(minus)) / 2.0 / CAL_SWING;
        if (range < 120 || range > 420 || Math.abs(Math.abs(plus) - Math.abs(minus)) > 0.6 * expected || Math.abs(back) > 40) {
            failCalibration(String.format(Locale.US, "%s. Expected about +-%.0f deg each way and a return to mid (range %.0f). Wrong PWM range, a hard stop, or slipping gears.", readings, expected, range));
            return;
        }

        double dir = plus > 0 ? 1 : -1;
        double rawZero0 = mid - dir * TurretDualServoTuning.midPosition * range;
        double rawZero1 = mid - dir * mountPos(1) * range;
        for (int i = 0; i < 2; i++) {
            wrap.dir[i] = dir;
            wrap.range[i] = range;
        }
        wrap.rawZero[0] = DualServoWrap.wrap360(rawZero0);
        wrap.rawZero[1] = DualServoWrap.wrap360(rawZero1);
        calibrated = true;
        mode = Mode.IDLE;
        wrap.reset();
        holdMount = false;
        saveCalibration();
        zeroHere();                       // the turret is at its middle: that is angle 0 from here
        calStatus = describeCalibration() + ". " + readings;
    }

    private void failCalibration(String why) {
        mode = Mode.IDLE;
        holdMount = true;
        calStatus = "FAILED: " + why;
    }

    private String describeCalibration() {
        applyTuning();
        double sep = wrap.deadZoneSeparation();
        String warn = sep > wrap.requiredSeparation() ? "" : String.format(Locale.US, "  WARNING dead zones too close (need > %.1f)", wrap.requiredSeparation());
        return String.format(Locale.US, "range %.0f deg, dir %+.0f, dead zones %.1f deg apart%s", wrap.range[0], wrap.dir[0], sep, warn);
    }

    private void saveCalibration() {
        Properties p = new Properties();
        for (int i = 0; i < 2; i++) {
            p.setProperty("rawZero" + i, Double.toString(wrap.rawZero[i]));
            p.setProperty("dir" + i, Double.toString(wrap.dir[i]));
            p.setProperty("range" + i, Double.toString(wrap.range[i]));
        }
        try (OutputStream out = new FileOutputStream(AppUtil.getInstance().getSettingsFile(CAL_FILE))) {
            p.store(out, "Dual servo calibration");
        } catch (Exception e) {
            calStatus += "  (SAVE FAILED: " + e.getMessage() + ")";
        }
    }

    private void loadCalibration() {
        File f = AppUtil.getInstance().getSettingsFile(CAL_FILE);
        if (!f.exists()) return;
        Properties p = new Properties();
        try (InputStream in = new FileInputStream(f)) {
            p.load(in);
            for (int i = 0; i < 2; i++) {
                wrap.rawZero[i] = Double.parseDouble(p.getProperty("rawZero" + i));
                wrap.dir[i] = Double.parseDouble(p.getProperty("dir" + i));
                wrap.range[i] = Double.parseDouble(p.getProperty("range" + i));
            }
            calibrated = true;
            holdMount = true;
            calStatus = "loaded: " + describeCalibration() + " (valid only if the horns have not been moved since; press A after refitting them)";
        } catch (Exception e) {
            calibrated = false;
            calStatus = "saved file unreadable: press A";
        }
    }

    // ---- tests -------------------------------------------------------------------------------------------

    private void startSteps(double now) {
        String[] parts = TurretDualServoTuning.stepList.split(",");
        List<Double> list = new ArrayList<>();
        for (String s : parts) {
            try {
                list.add(Double.parseDouble(s.trim()));
            } catch (NumberFormatException ignored) {
            }
        }
        if (list.isEmpty()) list.add(0.0);
        steps = new double[list.size()];
        for (int i = 0; i < steps.length; i++) steps[i] = clampTurret(list.get(i));
        stepIndex = -1;
        stepResults.clear();
        wrap.reset();
        holdMount = false;
        mode = Mode.STEPS;
        modeStart = now;
        nextStep(now, actualTurret());
    }

    private void nextStep(double now, double actual) {
        stepIndex = (stepIndex + 1) % steps.length;
        targetTurret = steps[stepIndex];
        stepFrom = actual;
        stepStart = now;
        stepInSince = -1;
        stepPeak = actual;
        stepSettled = false;
    }

    private void stepSteps(double now, double actual) {
        double dir = Math.signum(targetTurret - stepFrom);
        if (dir != 0) stepPeak = dir > 0 ? Math.max(stepPeak, actual) : Math.min(stepPeak, actual);
        double err = targetTurret - actual;
        boolean inside = Math.abs(err) <= TurretDualServoTuning.stepTolDeg;
        if (!stepSettled) {
            if (!inside) stepInSince = -1;
            else if (stepInSince < 0) stepInSince = now;
            boolean timedOut = now - stepStart > TurretDualServoTuning.stepTimeoutSeconds;
            if ((stepInSince >= 0 && now - stepInSince >= TurretDualServoTuning.stepSettleSeconds) || timedOut) {
                stepSettled = true;
                double overshoot = dir == 0 ? 0 : dir * (stepPeak - targetTurret);
                stepResults.add(String.format(Locale.US, "%.0f->%.0f  %s %.2fs  overshoot %.1f  final err %.2f%s",
                        stepFrom, targetTurret, timedOut ? "TIMEOUT" : "settled", stepInSince >= 0 ? stepInSince - stepStart : now - stepStart,
                        Math.max(0, overshoot), err, encoderDead ? "  (encoder dead: not measured)" : ""));
                while (stepResults.size() > 6) stepResults.remove(0);
                stepStart = now;      // dwell timer
            }
        } else if (now - stepStart >= TurretDualServoTuning.stepDwellSeconds) {
            nextStep(now, actual);
        }
    }

    private void startTrack(double now, boolean over) {
        trackOver = over;
        wrap.reset();
        holdMount = false;
        mode = Mode.TRACK;
        modeStart = now;
        trackStart = now + 1.0;       // first second not scored
        trackSumSq = 0;
        trackMax = 0;
        trackN = 0;
        handoffs = 0;
        errAfterHandoff = 0;
        targetTurret = actualTurret();
    }

    private void stepTrack(double now, double actual) {
        double t = now - modeStart;
        double raw;
        if (TurretDualServoTuning.trackSpin) {
            raw = TurretDualServoTuning.trackCentreDeg + TurretDualServoTuning.spinDegPerSec * t;
        } else if (TurretDualServoTuning.trackToLimits) {
            // Constant-speed sweep from -A to +A and back, A = the travel limit (plus overrangeDeg for the over-limit test).
            double amp = Math.abs(TurretDualServoTuning.limitDeg) + (trackOver ? TurretDualServoTuning.overrangeDeg : 0);
            double x = (Math.max(1, TurretDualServoTuning.trackSpeedDegPerSec) * t) % (4 * amp);
            double tri = x < amp ? x : x < 3 * amp ? 2 * amp - x : x - 4 * amp;
            raw = TurretDualServoTuning.trackCentreDeg + tri;
        } else {
            raw = TurretDualServoTuning.trackCentreDeg
                    + TurretDualServoTuning.trackAmpDeg * Math.sin(2 * Math.PI * t / Math.max(0.2, TurretDualServoTuning.trackPeriodSeconds));
        }
        targetTurret = trackOver ? raw : clampTurret(raw);
        double err = targetTurret - actual;
        // While the encoder is dead the position is assumed, so that error is not a measurement.
        if (now >= trackStart && !encoderDead) {
            trackSumSq += err * err;
            trackMax = Math.max(trackMax, Math.abs(err));
            trackN++;
        }
        if (now - lastHandoffTime < 0.25) errAfterHandoff = Math.max(errAfterHandoff, Math.abs(err));
    }

    private double clampTurret(double deg) {
        if (TurretDualServoTuning.continuous) return deg;
        double lim = Math.abs(TurretDualServoTuning.limitDeg);
        return Math.max(-lim, Math.min(lim, deg));
    }

    // ---- set-position drive ------------------------------------------------------------------------------

    private void driveToward(double now) {
        // Encoder dead: no feedback to ramp against, so give the driving servo the target itself (clamped to its own
        // range) instead of a step ahead of the shaft.
        wrap.leash = encoderDead ? TurretDualServoTuning.deadLeashDeg : TurretDualServoTuning.leashDeg;
        plan = wrap.plan(actualRaw(), toRaw(targetTurret));
        carrotTurret = toTurret(plan.carrot);
        if (plan.count() == 0) {
            // Shaft in both dead zones: only possible if calibration says the zones overlap. Let go rather than guess.
            disableAll();
            return;
        }
        if (plan.switched) {
            handoffs++;
            lastHandoffTime = now;
        }
        setServos(plan.on[0], plan.position[0], plan.on[1], plan.position[1]);
        lastCarrotRaw = plan.carrot;      // the estimate chases this while the encoder is dead
    }

    // ---- display and log ---------------------------------------------------------------------------------

    private void showTelemetry(double now, double actual) {
        telemetry.addData("mode", mode == Mode.TRACK ? (trackOver ? "TRACK PAST LIMIT" : "TRACK to limits") : mode == Mode.IDLE
                ? (TurretDualServoTuning.idleHold ? ((holdMount || !calibrated) ? "IDLE: servos at the MOUNTING position (middle)" : "IDLE: holding where the turret is") : "IDLE: servos OFF") : mode.toString());
        telemetry.addData("calibration", calStatus);
        telemetry.addData("encoder raw / volts", "%.1f deg / %.3f V%s", encoder.getRawDegrees(), encoder.getVoltage(),
                encoderDead ? String.format(Locale.US, "   ENCODER OFF (a servo's PWM is off): position assumed, estimate %.0f chasing commanded %.0f (raw deg)", estRaw, lastCarrotRaw) : "");
        telemetry.addData("turret actual", "%.2f deg%s", actual, encoderDead ? " (assumed = commanded point)" : " (encoder)");
        if (mode == Mode.STEPS || mode == Mode.TRACK) {
            double err = targetTurret - actual;
            telemetry.addData("target / error", "%.2f / %.2f deg", targetTurret, err);
            telemetry.addData("IN POSITION (encoder gate)", encoderDead ? "unknown (encoder off)" : String.valueOf(Math.abs(err) <= TurretDualServoTuning.gateTolDeg));
            telemetry.addData("servo 1 / 2", "%s %.3f / %s %.3f", plan.on[0] ? "ON" : "off", plan.position[0], plan.on[1] ? "ON" : "off", plan.position[1]);
            telemetry.addData("commanded point (turret)", "%.2f deg", carrotTurret);
            telemetry.addData("servo on/off changes", handoffs);
        }
        if (mode == Mode.TRACK) {
            telemetry.addData("tracking err rms / max (encoder on only)", "%.2f / %.2f deg", trackN > 0 ? Math.sqrt(trackSumSq / trackN) : 0, trackMax);
            telemetry.addData("worst err within 0.25 s of a handoff", "%.2f deg", errAfterHandoff);
            if (TurretDualServoTuning.trackSpin && !TurretDualServoTuning.continuous) {
                telemetry.addLine("spin needs continuous = true, otherwise the target stops at the limit");
            }
        }
        if (mode == Mode.STEPS) {
            for (String s : stepResults) telemetry.addLine(s);
        }
        if (mode == Mode.CALIBRATE) {
            telemetry.addData("calibrating", "phase %d/4, base position %.3f, settling %.1f s", calPhase + 1, calBase(calPhase), now - calPhaseStart);
        }
        double ratio = encoder.getGearRatio();
        double lim = TurretDualServoTuning.limitDeg;
        telemetry.addData("turret travel limit", "+-%.0f deg turret = +-%.1f deg servo (%.2f servo turns each way, %.2f in total)%s",
                lim, lim * ratio, lim * ratio / 360.0, 2 * lim * ratio / 360.0, TurretDualServoTuning.continuous ? "  [continuous: limit ignored]" : "");
        telemetry.addData("each RB press", "+%.0f deg turret each side = +%.1f deg servo each side (%.1f deg servo across both sides)",
                TurretDualServoTuning.extendStepDeg, TurretDualServoTuning.extendStepDeg * ratio, 2 * TurretDualServoTuning.extendStepDeg * ratio);
        telemetry.addLine("BUTTONS  A: calibrate (small +-0.25 swing, NOT the limit) | X: set-position steps | Y: track -limit..+limit at constant speed | D-pad RIGHT: track PAST the limit");
        telemetry.addLine("B: stop test and hold here (mounting position if not calibrated) | D-pad UP: go to mounting position | LB: this is turret 0 | RB: widen limit | D-pad DOWN: limit back to 140");
        telemetry.update();
    }

    private void logLoop(double now, double actual) {
        if (mode == Mode.IDLE || logLines >= LOG_MAX_LINES) return;
        log.append(String.format(Locale.US, "%.3f,%s,%.3f,%.3f,%.3f,%.3f,%d,%.4f,%d,%.4f,%d,%d,%d\n",
                now, mode, targetTurret, carrotTurret, actual, targetTurret - actual,
                plan.on[0] ? 1 : 0, plan.position[0], plan.on[1] ? 1 : 0, plan.position[1], encoderDead ? 1 : 0, handoffs,
                !encoderDead && Math.abs(targetTurret - actual) <= TurretDualServoTuning.gateTolDeg ? 1 : 0));
        logLines++;
    }

    private void writeLog() {
        if (logLines == 0) return;
        try (Writer w = new FileWriter(AppUtil.getInstance().getSettingsFile(LOG_FILE))) {
            w.write(log.toString());
        } catch (Exception ignored) {
        }
    }
}

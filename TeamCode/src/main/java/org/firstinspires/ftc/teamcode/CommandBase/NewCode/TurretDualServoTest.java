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
 * Turret driven by the two Axon servos in SET-POSITION mode, handing the shaft from one to the other at each
 * servo's dead zone (see DualServoWrap): both servos run together, and one is switched off only while it is out
 * of range (or about to be) and the other is still in range. Separate from the normal turret code: it does not touch SetTurretAngle,
 * ShooterController or the saved tune. The Axon encoder (turretEncoder) still gives the real turret angle for
 * the in-position gate and all error numbers; the servos' own boards do the motion control.
 *
 * Before use:
 *  - Program BOTH servos in the Axon programmer: set-position mode, range ~355, lost signal = RELEASE. The servo
 *    that is switched off at the wrap-over must let go, or it fights the one still driving.
 *  - Point the turret straight forward, then INIT (encoder zeroes at START too; left bumper re-zeroes).
 *  - Mount the servos so their dead zones are ~15 deg apart (calibration prints the real value).
 *
 * Gamepad 1:  A calibrate (turret swings up to ~90 deg each way)  X set-position test  Y tracking test
 *             B stop (both servos off, turret free)  left bumper: this is turret 0.
 * The turret is free (both PWMs off) until a test is started. STOP also switches both off.
 */
@TeleOp(name = "Turret Dual Servo Test", group = "Tuning")
public class TurretDualServoTest extends OpMode {

    private static final String CAL_FILE = "turret_dual_servo.properties";
    private static final String LOG_FILE = "turret_dual_servo_log.csv";
    private static final int LOG_MAX_LINES = 40000;
    private static final double CAL_STEP_POS = 0.25;      // 0.5 -> 0.75
    private static final int CAL_SAMPLES = 12;

    private enum Mode {IDLE, CALIBRATE, STEPS, TRACK}

    private final ServoImplEx[] servos = new ServoImplEx[2];
    private final DualServoWrap wrap = new DualServoWrap();
    private AxonEncoder encoder;
    private List<LynxModule> hubs;
    private String wakeStatus = "";

    private Mode mode = Mode.IDLE;
    private boolean calibrated = false;
    private String calStatus = "none: press A";

    // Raw frame of the encoder at turret 0.
    private double r0;

    private boolean lastA, lastB, lastX, lastY, lastLB, lastUp;
    private double modeStart;
    private double targetTurret;
    private double carrotTurret;
    private DualServoWrap.Plan plan = new DualServoWrap.Plan();
    private int handoffs;
    private double lastHandoffTime = -10;
    private double errAfterHandoff;

    // Calibration state
    private int calServo, calPhase;
    private double calPhaseStart, calStillSince;
    private double calRaw1, calFirst, calSum;
    private int calSampleCount;
    private final double[] calZero = new double[2];
    private final double[] calDir = new double[2];
    private final double[] calRange = new double[2];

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
        wakeServoPower();
        loadCalibration();
        log.append("t,mode,target,carrot,actual,err,on1,pos1,on2,pos2,handoffs,gate\n");
        telemetry.addLine("Turret straight forward now. Both servos programmed: set-position, lost signal = release.");
        telemetry.addData("calibration", calStatus);
        telemetry.update();
    }

    /**
     * The Axon's analog encoder is powered from the servo port, and the hub's servo 5 V (shared by ports 4 and 5)
     * only comes on after a servo has been given a position. So give both servos one short position command, then
     * switch their PWM off again (the 5 V stays on, the servos let go). The pulse can nudge a servo toward
     * wakePosition for a moment. The reading before and after shows whether the encoder woke up.
     */
    private void wakeServoPower() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double before = encoder.getVoltage();
        for (ServoImplEx s : servos) {
            s.setPosition(TurretDualServoTuning.wakePosition);
            s.setPwmEnable();
        }
        try {
            Thread.sleep((long) (TurretDualServoTuning.wakeMillis));
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double after = encoder.getVoltage();
        for (ServoImplEx s : servos) s.setPwmDisable();
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double later = encoder.getVoltage();
        wakeStatus = String.format(Locale.US, "encoder %.3f V before, %.3f V with PWM on, %.3f V after PWM off -> %s",
                before, after, later, later > 0.05 ? "encoder powered with PWM off" : (after > 0.05 ? "encoder DIES when PWM is off" : "NO encoder signal even with PWM on"));
        encoder.zeroHere();
        r0 = encoder.getRawDegrees();
    }

    @Override
    public void start() {
        zeroHere();
    }

    private void zeroHere() {
        encoder.zeroHere();
        r0 = encoder.getRawDegrees();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double now = getRuntime();
        encoder.UpdatePosition();
        applyTuning();

        boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y, lb = gamepad1.left_bumper;
        if (b && !lastB) stopAll();
        if (lb && !lastLB && mode == Mode.IDLE) zeroHere();
        if (gamepad1.dpad_up && !lastUp && mode == Mode.IDLE) wakeServoPower();
        lastUp = gamepad1.dpad_up;
        if (a && !lastA && mode == Mode.IDLE) startCalibration(now);
        if (x && !lastX && mode == Mode.IDLE && requireCalibration()) startSteps(now);
        if (y && !lastY && mode == Mode.IDLE && requireCalibration()) startTrack(now);
        lastA = a;
        lastB = b;
        lastX = x;
        lastY = y;
        lastLB = lb;

        double actual = encoder.getTurretAngle();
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
            driveToward(now, actual);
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

    private double actualRaw() {
        return r0 + encoder.getTotalPosition();
    }

    private void applyTuning() {
        wrap.margin = TurretDualServoTuning.marginDeg;
        wrap.leash = TurretDualServoTuning.leashDeg;
        wrap.switchGain = TurretDualServoTuning.switchGainDeg;
    }

    // ---- servo power -------------------------------------------------------------------------------------

    /** Servos going off are switched off before any come on, so a handoff never has a moment of both fighting. */
    private void setServos(boolean on0, double pos0, boolean on1, double pos1) {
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

    /** One servo on, the other off (calibration). */
    private void drive(int servo, double position) {
        setServos(servo == 0, position, servo == 1, position);
    }

    private void disableAll() {
        setServos(false, 0, false, 0);
    }

    private void stopAll() {
        mode = Mode.IDLE;
        wrap.reset();
        if (!TurretDualServoTuning.idleHold) disableAll();
    }

    /**
     * Between tests: with idleHold the turret is held where it is (each servo in range commanded to its own present
     * position), which keeps the servos powered and so keeps the encoder alive. Without calibration there is no
     * mapping, so nothing is written.
     */
    private void idle() {
        if (!TurretDualServoTuning.idleHold || !calibrated) return;
        double q = actualRaw();
        DualServoWrap.Plan hold = wrap.plan(q, q);
        if (hold.count() == 0) return;
        setServos(hold.on[0], hold.position[0], hold.on[1], hold.position[1]);
    }

    private boolean requireCalibration() {
        if (!calibrated) calStatus = "NOT CALIBRATED: press A first";
        return calibrated;
    }

    // ---- calibration -------------------------------------------------------------------------------------

    private void startCalibration(double now) {
        mode = Mode.CALIBRATE;
        calServo = 0;
        calPhase = 0;
        calPhaseStart = now;
        calStillSince = -1;
        calSampleCount = 0;
        calStatus = "running";
        drive(0, 0.5);
    }

    private void stepCalibration(double now) {
        // Phase 0/2 settle at 0.5 / 0.75; phase 1/3 would be reached by the same code, so one counter does both.
        double position = calPhase == 0 ? 0.5 : 0.5 + CAL_STEP_POS;
        drive(calServo, position);

        boolean still = Math.abs(encoder.getVelocity()) < TurretDualServoTuning.calStillTurretDegPerSec;
        if (!still) calStillSince = -1;
        else if (calStillSince < 0) calStillSince = now;
        double elapsed = now - calPhaseStart;
        boolean settled = elapsed >= TurretDualServoTuning.calSettleMinSeconds && calStillSince >= 0 && now - calStillSince > 0.3;
        if (!settled && elapsed < TurretDualServoTuning.calSettleMaxSeconds) {
            calSampleCount = 0;
            return;
        }
        if (!settled) {
            failCalibration(String.format(Locale.US, "servo %d never came to rest (still moving at %.0f turret deg/s; turret blocked, the other servo is holding, or the servo is not in set-position mode). Raw encoder %.1f",
                    calServo + 1, encoder.getVelocity(), encoder.getRawDegrees()));
            return;
        }

        // Read the encoder's absolute angle directly (average of a few loops). The running total in AxonEncoder is
        // not used here: it drops or mis-signs a fast move of more than 90 shaft deg between two loops, which
        // shows up as a 0 or 360 deg 'move'.
        if (calSampleCount == 0) {
            calFirst = encoder.getRawDegrees();
            calSum = 0;
        } else {
            calSum += DualServoWrap.wrap180(encoder.getRawDegrees() - calFirst);
        }
        calSampleCount++;
        if (calSampleCount < CAL_SAMPLES) return;
        double raw = DualServoWrap.wrap360(calFirst + calSum / (CAL_SAMPLES - 1));
        calSampleCount = 0;
        if (calPhase == 0) {
            calRaw1 = raw;
            calPhase = 1;
            calPhaseStart = now;
            calStillSince = -1;
            return;
        }


        double diff = DualServoWrap.wrap180(raw - calRaw1);
        double range = Math.abs(diff) / CAL_STEP_POS;
        if (range < 250 || range > 365) {
            failCalibration(String.format(Locale.US, "servo %d: encoder read %.1f at position 0.50 and %.1f at 0.75 = %.1f deg moved (expected about %.0f). %s",
                    calServo + 1, calRaw1, raw, diff, 0.25 * 355,
                    Math.abs(diff) < 5 ? "The shaft did not move: servo not in set-position mode, no PWM, or the other servo is holding the turret."
                            : "It moved, but by the wrong amount: wrong PWM range, a hard stop, or the encoder is not on this servo's shaft."));
            return;
        }
        calDir[calServo] = diff > 0 ? 1 : -1;
        calRange[calServo] = range;
        calZero[calServo] = calRaw1 - calDir[calServo] * 0.5 * range;

        if (calServo == 0) {
            calServo = 1;
            calPhase = 0;
            calPhaseStart = now;
            calStillSince = -1;
            return;
        }

        for (int i = 0; i < 2; i++) {
            wrap.rawZero[i] = DualServoWrap.wrap360(calZero[i]);
            wrap.dir[i] = calDir[i];
            wrap.range[i] = calRange[i];
        }
        calibrated = true;
        mode = Mode.IDLE;
        wrap.reset();
        if (!TurretDualServoTuning.idleHold) disableAll();
        saveCalibration();
        calStatus = describeCalibration();
    }

    private void failCalibration(String why) {
        if (!TurretDualServoTuning.idleHold) disableAll();
        mode = Mode.IDLE;
        calStatus = "FAILED: " + why;
    }

    private String describeCalibration() {
        applyTuning();
        double sep = wrap.deadZoneSeparation();
        String warn = sep > wrap.requiredSeparation() ? "" : String.format(Locale.US, "  WARNING dead zones too close (need > %.1f)", wrap.requiredSeparation());
        return String.format(Locale.US, "range %.0f/%.0f deg, dir %+.0f/%+.0f, dead zones %.1f deg apart%s",
                wrap.range[0], wrap.range[1], wrap.dir[0], wrap.dir[1], sep, warn);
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
            calStatus = "loaded: " + describeCalibration() + " (the servo mounting must not have changed since)";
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
        mode = Mode.STEPS;
        modeStart = now;
        nextStep(now, encoder.getTurretAngle());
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
                stepResults.add(String.format(Locale.US, "%.0f->%.0f  %s %.2fs  overshoot %.1f  final err %.2f",
                        stepFrom, targetTurret, timedOut ? "TIMEOUT" : "settled", stepInSince >= 0 ? stepInSince - stepStart : now - stepStart,
                        Math.max(0, overshoot), err));
                while (stepResults.size() > 6) stepResults.remove(0);
                stepStart = now;      // dwell timer
            }
        } else if (now - stepStart >= TurretDualServoTuning.stepDwellSeconds) {
            nextStep(now, actual);
        }
    }

    private void startTrack(double now) {
        wrap.reset();
        mode = Mode.TRACK;
        modeStart = now;
        trackStart = now + 1.0;       // first second not scored
        trackSumSq = 0;
        trackMax = 0;
        trackN = 0;
        handoffs = 0;
        errAfterHandoff = 0;
        targetTurret = encoder.getTurretAngle();
    }

    private void stepTrack(double now, double actual) {
        double t = now - modeStart;
        double raw;
        if (TurretDualServoTuning.trackSpin) {
            raw = TurretDualServoTuning.trackCentreDeg + TurretDualServoTuning.spinDegPerSec * t;
        } else {
            raw = TurretDualServoTuning.trackCentreDeg
                    + TurretDualServoTuning.trackAmpDeg * Math.sin(2 * Math.PI * t / Math.max(0.2, TurretDualServoTuning.trackPeriodSeconds));
        }
        targetTurret = clampTurret(raw);
        double err = targetTurret - actual;
        if (now >= trackStart) {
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

    private void driveToward(double now, double actualTurret) {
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
    }

    // ---- display and log ---------------------------------------------------------------------------------

    private void showTelemetry(double now, double actual) {
        telemetry.addData("mode", mode);
        telemetry.addData("servo power-up", wakeStatus);
        telemetry.addData("encoder raw / volts", "%.1f deg / %.3f V", encoder.getRawDegrees(), encoder.getVoltage());
        telemetry.addData("calibration", calStatus);
        telemetry.addData("turret actual (encoder)", "%.2f deg  vel %.0f deg/s", actual, encoder.getVelocity());
        if (mode == Mode.STEPS || mode == Mode.TRACK) {
            double err = targetTurret - actual;
            telemetry.addData("target / error", "%.2f / %.2f deg", targetTurret, err);
            telemetry.addData("IN POSITION (encoder gate)", Math.abs(err) <= TurretDualServoTuning.gateTolDeg);
            telemetry.addData("servo 1 / 2", "%s %.3f / %s %.3f", plan.on[0] ? "ON" : "off", plan.position[0], plan.on[1] ? "ON" : "off", plan.position[1]);
            telemetry.addData("commanded point (turret)", "%.2f deg", carrotTurret);
            telemetry.addData("servo on/off changes", handoffs);
        }
        if (mode == Mode.TRACK) {
            telemetry.addData("tracking err rms / max", "%.2f / %.2f deg", trackN > 0 ? Math.sqrt(trackSumSq / trackN) : 0, trackMax);
            telemetry.addData("worst err within 0.25 s of a handoff", "%.2f deg", errAfterHandoff);
            if (TurretDualServoTuning.trackSpin && !TurretDualServoTuning.continuous) {
                telemetry.addLine("spin needs continuous = true, otherwise the target stops at the limit");
            }
        }
        if (mode == Mode.STEPS) {
            for (String s : stepResults) telemetry.addLine(s);
        }
        if (mode == Mode.CALIBRATE) {
            telemetry.addData("calibrating servo", (calServo + 1) + " phase " + (calPhase + 1) + "/2, commanding " + (calPhase == 0 ? 0.5 : 0.5 + CAL_STEP_POS));
            telemetry.addData("encoder raw / turret vel", "%.1f deg / %.1f deg/s", encoder.getRawDegrees(), encoder.getVelocity());
            telemetry.addData("servo PWM on (1 / 2)", "%s / %s", servos[0].isPwmEnabled(), servos[1].isPwmEnabled());
        }
        telemetry.addLine("A calibrate | X set-position steps | Y tracking | B stop (servos off) | LB turret 0");
        telemetry.update();
    }

    private void logLoop(double now, double actual) {
        if (mode == Mode.IDLE || logLines >= LOG_MAX_LINES) return;
        log.append(String.format(Locale.US, "%.3f,%s,%.3f,%.3f,%.3f,%.3f,%d,%.4f,%d,%.4f,%d,%d\n",
                now, mode, targetTurret, carrotTurret, actual, targetTurret - actual,
                plan.on[0] ? 1 : 0, plan.position[0], plan.on[1] ? 1 : 0, plan.position[1], handoffs, Math.abs(targetTurret - actual) <= TurretDualServoTuning.gateTolDeg ? 1 : 0));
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

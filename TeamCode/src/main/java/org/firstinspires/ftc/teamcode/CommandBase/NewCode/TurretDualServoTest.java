package org.firstinspires.ftc.teamcode.CommandBase.NewCode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.AxonEncoder;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.DualServoController;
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
 * Turret driven by the two Axon servos in SET-POSITION mode (see DualServoWrap / DualServoController): both servos
 * run together, and one is switched off only while it is out of range (or about to be) and the other is still in
 * range. Separate from the normal turret code: it does not touch SetTurretAngle, ShooterController or the saved tune.
 *
 * The Axon encoder (turretEncoder) is powered through its servo, so it goes dead while that servo's PWM is off.
 * While it is dead the turret position is taken to be the commanded point (no feedback); the encoder is trusted again
 * only after its readings agree with each other and with that assumed position. Two encoders would remove this.
 * The commanded point only ever moves in small steps (slewDegPerSec), never straight to the target.
 *
 * Setting up:
 *  - Program BOTH servos in the Axon programmer: set-position mode, range ~355, lost signal = RELEASE.
 *  - INIT drives both servos to the mounting position (servo 2 shifted by servo2OffsetDeg, default 120) and holds
 *    them there. Put the turret in its middle, fit both horns, then press A.
 *  - A: works out which servo carries the encoder, then swings both servos together (mid, +, -, mid), measures
 *    direction and range, works out where each servo's zero and dead zone sit, saves it, and makes the turret's
 *    middle angle 0.
 *
 * Gamepad 1:  A calibrate   X set-position steps   Y track -limit..+limit   D-pad right: track past the limit
 *             B stop the test and hold here   D-pad up: back to the mounting position   LB: this is turret 0
 *             RB widen the limit   D-pad down: limit back to 140
 * STOP switches both servos off.
 */
@TeleOp(name = "Turret Dual Servo Test", group = "Tuning")
public class TurretDualServoTest extends OpMode {

    private static final String CAL_FILE = "turret_dual_servo.properties";
    private static final String LOG_FILE = "turret_dual_servo_log.csv";
    private static final int LOG_MAX_LINES = 40000;
    private static final double CAL_SWING = 0.25;         // mid, mid+0.25, mid-0.25, mid
    private static final double ID_STEP = 0.10;           // one servo alone moves the shaft this much of its range
    private static final int CAL_SAMPLES = 12;
    private static final double LIMIT_DEFAULT = 140.0;

    private enum Mode {IDLE, CALIBRATE, STEPS, TRACK}

    // calibration phases
    private static final int P_MID0 = 0, P_ID1 = 1, P_MID1 = 2, P_ID2 = 3, P_MID2 = 4, P_PLUS = 5, P_MINUS = 6, P_BACK = 7;
    /**
     * Offset fit (needs the encoder's servo known): FIT_ITER times, hold both servos at the mounting point, then the
     * encoder's servo alone. Both together settle part way between the two servos' ideas of that point; the encoder's
     * servo alone settles exactly where the encoder says. Their difference is what the other servo's zero is out by.
     */
    private static final int P_FIT0 = 8, FIT_ITER = 6, P_COUNT_MAX = P_FIT0 + 2 * FIT_ITER;
    private static final double FIT_GAIN = 1.5;

    private final ServoImplEx[] servos = new ServoImplEx[2];
    private final DualServoController ctl = new DualServoController();
    private final DualServoWrap wrap = ctl.wrap;
    private AxonEncoder encoder;
    private List<LynxModule> hubs;

    private Mode mode = Mode.IDLE;
    private boolean calibrated = false;
    private String calStatus = "none: fit the horns at the mounting position, then press A";
    /** Idle drives the mounting position (true) or holds where the turret is (false, needs calibration). */
    private boolean holdMount = true;
    /** Which servo carries the encoder, found by calibration: 1, 2, 3 = both fine, 0 = unknown. */
    private int detectedCarrier = 0;
    private double calSlackDeg = Double.NaN;

    // Raw frame (shaft degrees, unwrapped, from the controller) at turret 0.
    private double r0;

    private double loopNow, lastLoopTime, loopDt = 0.03;
    private boolean lastA, lastB, lastX, lastY, lastLB, lastUp, lastRB, lastDown, lastRight;
    /** Tracking past the limit (D-pad right): the target is not clamped to limitDeg. */
    private boolean trackOver;
    private double modeStart;
    private double targetTurret;
    private double carrotTurret;
    private DualServoController.Out out = new DualServoController.Out();
    private int handoffs;
    private double lastHandoffTime = -10;
    private double errAfterHandoff;
    private double maxCommandStep;
    private final double[] lastPos = {Double.NaN, Double.NaN};

    // Calibration state
    private int calPhase;
    private double calPhaseStart, calStillSince, calVel, calPrevRaw;
    private double calFirst, calSum;
    private int calSampleCount;
    private final double[] calRaw = new double[P_COUNT_MAX];
    private int fitCarrier = -1;        // 0 or 1: the servo that carries the encoder, once known
    private double fitCorr, calDirV, calRangeV, calMidRaw;
    private int calCarrier;
    private String calNote = "";
    private int calPhaseCount = 8;
    /** Zero of each servo from calibration, before the manual trim. */
    private final double[] baseZero = {0, 0};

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
        applyTuning();
        // Any position command powers the servo port 5 V (and so the encoder). Mounting position, held from now on.
        loopNow = getRuntime();
        driveMount();
        ctl.start(loopNow, encoder.getRawDegrees());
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
        ctl.start(getRuntime(), encoder.getRawDegrees());
        zeroHere();
    }

    private void zeroHere() {
        r0 = ctl.actual();
    }

    // ---- mounting position -------------------------------------------------------------------------------

    private double mountPos(int servo) {
        double p = TurretDualServoTuning.midPosition;
        if (servo == 1) {
            p += TurretDualServoTuning.servo2OffsetDeg / TurretDualServoTuning.assumedRangeDeg;
        }
        return Math.max(0, Math.min(1, p));
    }

    private void driveMount() {
        setServos(true, mountPos(0), true, mountPos(1));
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double now = getRuntime();
        loopNow = now;
        loopDt = Math.max(0.001, Math.min(0.1, now - lastLoopTime));
        lastLoopTime = now;
        applyTuning();
        double reading = encoder.getRawDegrees();
        double volts = encoder.getVoltage();

        boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y, lb = gamepad1.left_bumper;
        boolean up = gamepad1.dpad_up;
        boolean rb = gamepad1.right_bumper, down = gamepad1.dpad_down, right = gamepad1.dpad_right;
        if (rb && !lastRB) {
            TurretDualServoTuning.limitDeg = Math.min(TurretDualServoTuning.limitMaxDeg,
                    TurretDualServoTuning.limitDeg + TurretDualServoTuning.extendStepDeg);
        }
        if (down && !lastDown) TurretDualServoTuning.limitDeg = LIMIT_DEFAULT;
        if (b && !lastB) stopAll();
        if (lb && !lastLB && mode == Mode.IDLE && !ctl.encoderDead()) zeroHere();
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
        lastRB = rb;
        lastDown = down;
        lastRight = right;

        switch (mode) {
            case CALIBRATE:
                ctl.observe(now, loopDt, reading, volts);
                stepCalibration(now, reading);
                break;
            case STEPS:
            case TRACK:
                runTest(now, reading, volts);
                break;
            default:
                idle(now, reading, volts);
                break;
        }

        double actual = actualTurret();
        showTelemetry(now, actual);
        logLoop(now, actual);
    }

    @Override
    public void stop() {
        disableAll();
        writeLog();
    }

    // ---- frames ------------------------------------------------------------------------------------------

    /** Turret degrees -> controller raw frame (shaft degrees, not wrapped). */
    private double toRaw(double turretDeg) {
        return r0 + AxonEncoder.TURRET_DIRECTION * turretDeg * encoder.getGearRatio();
    }

    private double toTurret(double raw) {
        return AxonEncoder.TURRET_DIRECTION * (raw - r0) / encoder.getGearRatio();
    }

    private double actualTurret() {
        return toTurret(ctl.actual());
    }

    private double turretVelocity() {
        return AxonEncoder.TURRET_DIRECTION * ctl.velocity() / encoder.getGearRatio();
    }

    private void applyTuning() {
        wrap.margin = TurretDualServoTuning.marginDeg;
        wrap.switchGain = TurretDualServoTuning.switchGainDeg;
        ctl.slewRate = TurretDualServoTuning.slewDegPerSec;
        ctl.leash = TurretDualServoTuning.leashDeg;
        ctl.recoverSeconds = TurretDualServoTuning.encoderRecoverSeconds;
        ctl.minVolts = TurretDualServoTuning.encoderMinVolts;
        ctl.confirmTol = TurretDualServoTuning.encoderConfirmTolDeg;
        ctl.confirmLoops = TurretDualServoTuning.encoderConfirmLoops;
        ctl.plausibleDeg = TurretDualServoTuning.encoderPlausibleDeg;
        ctl.encoderServo = TurretDualServoTuning.encoderServo >= 0 ? TurretDualServoTuning.encoderServo : detectedCarrier;
        if (calibrated) {
            wrap.rawZero[0] = DualServoWrap.wrap360(baseZero[0] + TurretDualServoTuning.zeroTrim1Deg);
            wrap.rawZero[1] = DualServoWrap.wrap360(baseZero[1] + TurretDualServoTuning.zeroTrim2Deg);
            double sep = wrap.deadZoneSeparation();
            double slack = sep - wrap.requiredSeparation();
            calSlackDeg = slack;
            wrap.reenter = Math.max(0, Math.min(TurretDualServoTuning.reenterMarginDeg, slack / 2.0 - 1.0));
        }
    }

    // ---- servo power -------------------------------------------------------------------------------------

    /** Servos going off are switched off before any come on, so a handoff never has a moment of both fighting. */
    private void setServos(boolean on0, double pos0, boolean on1, double pos1) {
        ctl.noteOutputs(loopNow, on0, on1);
        if (!on0 && servos[0].isPwmEnabled()) servos[0].setPwmDisable();
        if (!on1 && servos[1].isPwmEnabled()) servos[1].setPwmDisable();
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
     * Between tests: drive the mounting position until calibrated; after that hold where the turret is. With idleHold
     * off both servos are switched off instead, which also kills the encoder.
     */
    private void idle(double now, double reading, double volts) {
        if (!TurretDualServoTuning.idleHold) {
            ctl.observe(now, loopDt, reading, volts);
            disableAll();
            return;
        }
        if (holdMount || !calibrated) {
            ctl.observe(now, loopDt, reading, volts);
            driveMount();
            return;
        }
        out = ctl.step(now, loopDt, reading, volts, ctl.commanded());
        apply(out, now);
    }

    private boolean requireCalibration() {
        if (!calibrated) calStatus = "NOT CALIBRATED: press A first";
        return calibrated;
    }

    /** Send the servo commands and note how big each change was. */
    private void apply(DualServoController.Out o, double now) {
        carrotTurret = toTurret(o.carrot);
        if (o.switched) {
            handoffs++;
            lastHandoffTime = now;
        }
        for (int i = 0; i < 2; i++) {
            if (!o.on[i]) {
                lastPos[i] = Double.NaN;
                continue;
            }
            if (!Double.isNaN(lastPos[i])) {
                maxCommandStep = Math.max(maxCommandStep, Math.abs(o.position[i] - lastPos[i]) * wrap.range[i]);
            }
            lastPos[i] = o.position[i];
        }
        setServos(o.on[0], o.position[0], o.on[1], o.position[1]);
    }

    // ---- calibration -------------------------------------------------------------------------------------

    private void startCalibration(double now) {
        mode = Mode.CALIBRATE;
        calPhase = P_MID0;
        calPhaseCount = P_BACK + 1;
        fitCarrier = -1;
        fitCorr = 0;
        calPhaseStart = now;
        calStillSince = -1;
        calSampleCount = 0;
        calVel = 0;
        calPrevRaw = encoder.getRawDegrees();
        calStatus = "running";
    }

    private void calOutputs(double shift2) {
        double mid = TurretDualServoTuning.midPosition;
        if (calPhase >= P_FIT0) {
            int e = fitCarrier, o = 1 - fitCarrier;
            boolean both = (calPhase - P_FIT0) % 2 == 0;
            double[] pos = {mountPos(0), mountPos(1)};
            // the other servo's command is moved by the correction found so far, so it aims at the same shaft point
            pos[o] -= calDirV * fitCorr / calRangeV;
            boolean[] on = {true, true};
            if (!both) on[o] = false;
            setServos(on[0], pos[0], on[1], pos[1]);
            return;
        }
        switch (calPhase) {
            case P_ID1:
                setServos(true, mid + ID_STEP, false, 0);
                break;
            case P_ID2:
                setServos(false, 0, true, mid + ID_STEP + shift2);
                break;
            case P_PLUS:
                setServos(true, mid + CAL_SWING, true, mid + CAL_SWING + shift2);
                break;
            case P_MINUS:
                setServos(true, mid - CAL_SWING, true, mid - CAL_SWING + shift2);
                break;
            default:
                setServos(true, mid, true, mid + shift2);
                break;
        }
    }

    private String phaseName(int p) {
        if (p >= P_FIT0) {
            int it = (p - P_FIT0) / 2 + 1;
            return (p - P_FIT0) % 2 == 0 ? "offset fit " + it + ": both servos" : "offset fit " + it + ": encoder's servo alone";
        }
        switch (p) {
            case P_MID0: return "both at mid";
            case P_ID1: return "servo 1 alone (finding the encoder's servo)";
            case P_MID1: return "both at mid";
            case P_ID2: return "servo 2 alone (finding the encoder's servo)";
            case P_MID2: return "both at mid";
            case P_PLUS: return "both +0.25";
            case P_MINUS: return "both -0.25";
            default: return "both back at mid";
        }
    }

    private void stepCalibration(double now, double reading) {
        double shift2 = TurretDualServoTuning.servo2OffsetDeg / TurretDualServoTuning.assumedRangeDeg;
        calOutputs(shift2);

        // Turret speed from successive raw readings (the controller's own speed is off while the encoder is dead).
        double d = DualServoWrap.wrap180(reading - calPrevRaw);
        calPrevRaw = reading;
        calVel += 0.3 * (Math.abs(d) / loopDt / encoder.getGearRatio() - calVel);
        boolean still = calVel < TurretDualServoTuning.calStillTurretDegPerSec;
        if (!still) calStillSince = -1;
        else if (calStillSince < 0) calStillSince = now;
        double elapsed = now - calPhaseStart;
        boolean settled = elapsed >= TurretDualServoTuning.calSettleMinSeconds && calStillSince >= 0 && now - calStillSince > 0.15;
        if (!settled && elapsed < TurretDualServoTuning.calSettleMaxSeconds) {
            calSampleCount = 0;
            return;
        }
        // Out of time without a clean rest: take the reading anyway. Real faults (no movement, wrong direction, wild
        // range) are caught by the checks in evaluateSwing.

        // Absolute encoder angle averaged over a few loops.
        if (calSampleCount == 0) {
            calFirst = reading;
            calSum = 0;
        } else {
            calSum += DualServoWrap.wrap180(reading - calFirst);
        }
        calSampleCount++;
        if (calSampleCount < CAL_SAMPLES) return;
        calRaw[calPhase] = DualServoWrap.wrap360(calFirst + calSum / (CAL_SAMPLES - 1));
        calSampleCount = 0;

        int next = calPhase + 1;
        if (calPhase == P_BACK) {
            if (!evaluateSwing()) return;
            if (fitCarrier < 0) {
                finalizeCalibration(now, false);
                return;
            }
            next = P_FIT0;
            calPhaseCount = P_COUNT_MAX;
        } else if (calPhase >= P_FIT0 && (calPhase - P_FIT0) % 2 == 1) {
            double both = calRaw[calPhase - 1], alone = calRaw[calPhase];
            fitCorr += FIT_GAIN * DualServoWrap.wrap180(both - alone);
            fitCorr = Math.max(-90, Math.min(90, fitCorr));
            if (calPhase == P_COUNT_MAX - 1) {
                finalizeCalibration(now, true);
                return;
            }
        }
        calPhase = next;
        calPhaseStart = now;
        calStillSince = -1;
    }

    /** Checks the swing and works out direction, range and which servo carries the encoder. False = failed. */
    private boolean evaluateSwing() {
        // Which servo carries the encoder: the one whose lone move the encoder could see.
        boolean aliveA = Math.abs(DualServoWrap.wrap180(calRaw[P_ID1] - calRaw[P_MID0])) > 12;
        boolean aliveB = Math.abs(DualServoWrap.wrap180(calRaw[P_ID2] - calRaw[P_MID1])) > 12;
        calCarrier = aliveA && aliveB ? 3 : aliveA ? 1 : aliveB ? 2 : 0;

        double mid = calRaw[P_MID2];
        double plus = DualServoWrap.wrap180(calRaw[P_PLUS] - mid);
        double minus = DualServoWrap.wrap180(calRaw[P_MINUS] - mid);
        double back = DualServoWrap.wrap180(calRaw[P_BACK] - mid);
        String readings = String.format(Locale.US, "encoder: mid %.1f, +0.25 -> %+.1f, -0.25 -> %+.1f, back at mid %+.1f deg; encoder is on servo %s",
                mid, plus, minus, back, calCarrier == 3 ? "both/neither (never dies)" : calCarrier == 0 ? "UNKNOWN" : String.valueOf(calCarrier));
        calNote = readings;

        double expected = CAL_SWING * TurretDualServoTuning.assumedRangeDeg;
        if (Math.abs(plus) < 10 && Math.abs(minus) < 10) {
            failCalibration(readings + ". The shaft did not move: servos not in set-position mode, horns not fitted, or the encoder is not on a servo that is driven.");
            return false;
        }
        if (plus * minus >= 0) {
            failCalibration(readings + ". The two swings went the same way: the servos fight each other (one is reversed relative to the other) or a hard stop was hit.");
            return false;
        }
        double range = (Math.abs(plus) + Math.abs(minus)) / 2.0 / CAL_SWING;
        if (range < 150 || range > 365 || Math.abs(Math.abs(plus) - Math.abs(minus)) > 0.6 * expected || Math.abs(back) > 40) {
            failCalibration(String.format(Locale.US, "%s. Expected about +-%.0f deg each way and a return to mid (range %.0f; a real set-position servo is at most 360). Wrong PWM range, a hard stop, or slipping gears.", readings, expected, range));
            return false;
        }
        calDirV = plus > 0 ? 1 : -1;
        calRangeV = range;
        calMidRaw = mid;
        fitCarrier = calCarrier == 1 ? 0 : calCarrier == 2 ? 1 : -1;
        fitCorr = 0;
        return true;
    }

    private void finalizeCalibration(double now, boolean fitted) {
        double dir = calDirV, range = calRangeV;
        for (int i = 0; i < 2; i++) {
            wrap.dir[i] = dir;
            wrap.range[i] = range;
        }
        if (fitted) {
            // The encoder's servo alone was read last: that is exactly where its mounting position puts the shaft.
            double ref = calRaw[P_COUNT_MAX - 1];
            int o = 1 - fitCarrier;
            for (int i = 0; i < 2; i++) {
                baseZero[i] = DualServoWrap.wrap360(ref - dir * mountPos(i) * range + (i == o ? fitCorr : 0));
            }
            calNote += String.format(Locale.US, ". Servo %d's zero was out by %+.1f deg (horn offset error); corrected", o + 1, fitCorr);
        } else {
            // Not fitted: both servos were on for the swing, so the middle is a compromise if the horns are not exact.
            baseZero[0] = DualServoWrap.wrap360(calMidRaw - dir * TurretDualServoTuning.midPosition * range);
            baseZero[1] = DualServoWrap.wrap360(calMidRaw - dir * mountPos(1) * range);
            calNote += ". Servo 2's offset could NOT be measured (encoder's servo unknown), so a horn that is off by more than a few degrees will make the turret jump when control passes between the servos";
        }
        detectedCarrier = calCarrier;
        calibrated = true;
        mode = Mode.IDLE;
        wrap.reset();
        holdMount = false;
        applyTuning();
        saveCalibration();
        ctl.start(now, encoder.getRawDegrees());
        zeroHere();                       // the turret is at its middle: that is angle 0 from here
        calStatus = describeCalibration() + ". " + calNote;
    }

    private void failCalibration(String why) {
        mode = Mode.IDLE;
        holdMount = true;
        calStatus = "FAILED: " + why;
    }

    private String describeCalibration() {
        applyTuning();
        double sep = wrap.deadZoneSeparation();
        double slack = sep - wrap.requiredSeparation();
        String warn = slack - 2 * TurretDualServoTuning.offsetToleranceDeg >= 0 ? ""
                : String.format(Locale.US, "  WARNING only %.1f deg between the two dead zones' edges: a horn one tooth out (+-%.1f) can stall the turret. Use a servo 2 offset of 90..170.",
                slack, TurretDualServoTuning.offsetToleranceDeg);
        return String.format(Locale.US, "range %.0f deg, dir %+.0f, dead zones %.1f deg apart (%.1f deg clear between them)%s", wrap.range[0], wrap.dir[0], sep, slack, warn);
    }

    private void saveCalibration() {
        Properties p = new Properties();
        for (int i = 0; i < 2; i++) {
            p.setProperty("rawZero" + i, Double.toString(baseZero[i]));
            p.setProperty("dir" + i, Double.toString(wrap.dir[i]));
            p.setProperty("range" + i, Double.toString(wrap.range[i]));
        }
        p.setProperty("servo2OffsetDeg", Double.toString(TurretDualServoTuning.servo2OffsetDeg));
        p.setProperty("midPosition", Double.toString(TurretDualServoTuning.midPosition));
        p.setProperty("encoderServo", Integer.toString(detectedCarrier));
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
                calStatus = String.format(Locale.US, "saved calibration was made with servo 2 offset %.1f / mid %.3f, now %.1f / %.3f: refit the horns for the new mounting position and press A",
                        savedOffset, savedMid, TurretDualServoTuning.servo2OffsetDeg, TurretDualServoTuning.midPosition);
                return;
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
        trackOver = false;
        maxCommandStep = 0;
        handoffs = 0;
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
        boolean inside = Math.abs(err) <= TurretDualServoTuning.stepTolDeg && !ctl.encoderDead();
        if (!stepSettled) {
            if (!inside) stepInSince = -1;
            else if (stepInSince < 0) stepInSince = now;
            boolean timedOut = now - stepStart > TurretDualServoTuning.stepTimeoutSeconds;
            if ((stepInSince >= 0 && now - stepInSince >= TurretDualServoTuning.stepSettleSeconds) || timedOut) {
                stepSettled = true;
                double overshoot = dir == 0 ? 0 : dir * (stepPeak - targetTurret);
                stepResults.add(String.format(Locale.US, "%.0f->%.0f  %s %.2fs  overshoot %.1f  final err %.2f%s",
                        stepFrom, targetTurret, timedOut ? "TIMEOUT" : "settled", stepInSince >= 0 ? stepInSince - stepStart : now - stepStart,
                        Math.max(0, overshoot), err, ctl.encoderDead() ? "  (encoder dead: not measured)" : ""));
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
        maxCommandStep = 0;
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
        if (now >= trackStart && !ctl.encoderDead()) {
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

    /** One loop of the set-position or tracking test. */
    private void runTest(double now, double reading, double volts) {
        double actualBefore = toTurret(ctl.actual());
        if (mode == Mode.STEPS) stepSteps(now, actualBefore);
        else stepTrack(now, actualBefore);
        out = ctl.step(now, loopDt, reading, volts, toRaw(targetTurret));
        apply(out, now);
    }

    // ---- display and log ---------------------------------------------------------------------------------

    private void showTelemetry(double now, double actual) {
        boolean dead = ctl.encoderDead();
        telemetry.addData("mode", mode == Mode.TRACK ? (trackOver ? "TRACK PAST LIMIT" : "TRACK to limits") : mode == Mode.IDLE
                ? (TurretDualServoTuning.idleHold ? ((holdMount || !calibrated) ? "IDLE: servos at the MOUNTING position (middle)" : "IDLE: holding where the turret is") : "IDLE: servos OFF") : mode.toString());
        telemetry.addData("calibration", calStatus);
        telemetry.addData("encoder raw / volts", "%.1f deg / %.3f V%s", encoder.getRawDegrees(), encoder.getVoltage(),
                dead ? "   ENCODER OFF (a servo's PWM is off or it is re-syncing): position assumed = last commanded point" : "");
        telemetry.addData("turret actual", "%.2f deg%s", actual, dead ? " (assumed)" : " (encoder)");
        if (mode == Mode.STEPS || mode == Mode.TRACK) {
            double err = targetTurret - actual;
            telemetry.addData("target / error", "%.2f / %.2f deg", targetTurret, err);
            telemetry.addData("IN POSITION (encoder gate)", dead ? "unknown (encoder off)" : String.valueOf(Math.abs(err) <= TurretDualServoTuning.gateTolDeg));
            telemetry.addData("servo 1 / 2", "%s %.3f / %s %.3f%s", out.on[0] ? "ON" : "off", out.position[0], out.on[1] ? "ON" : "off", out.position[1],
                    out.fallback ? "   (both dead zones: moving to the nearest edge)" : "");
            telemetry.addData("commanded point (turret)", "%.2f deg", carrotTurret);
            telemetry.addData("servo on/off changes / biggest command step", "%d / %.1f shaft deg", handoffs, maxCommandStep);
        }
        telemetry.addData("encoder resyncs / refused / rate scale", "%d / %d / %.2f", ctl.resyncs(), ctl.refusals(), ctl.rateScale());
        telemetry.addData("last resync error", "%+.1f deg (the jump the assumed position hid; near 0 is good)", ctl.lastResyncErr());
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
            telemetry.addData("calibrating", "phase %d/%d: %s, settling %.1f s", calPhase + 1, calPhaseCount, phaseName(calPhase), now - calPhaseStart);
        }
        double ratio = encoder.getGearRatio();
        double lim = TurretDualServoTuning.limitDeg;
        telemetry.addData("turret travel limit", "+-%.0f deg turret = +-%.1f deg servo (%.2f servo turns each way, %.2f in total)%s",
                lim, lim * ratio, lim * ratio / 360.0, 2 * lim * ratio / 360.0, TurretDualServoTuning.continuous ? "  [continuous: limit ignored]" : "");
        telemetry.addData("each RB press", "+%.0f deg turret each side = +%.1f deg servo each side (%.1f deg servo across both sides)",
                TurretDualServoTuning.extendStepDeg, TurretDualServoTuning.extendStepDeg * ratio, 2 * TurretDualServoTuning.extendStepDeg * ratio);
        telemetry.addLine("BUTTONS  A: calibrate | X: set-position steps | Y: track -limit..+limit at constant speed | D-pad RIGHT: track PAST the limit");
        telemetry.addLine("B: stop test and hold here (mounting position if not calibrated) | D-pad UP: go to mounting position | LB: this is turret 0 | RB: widen limit | D-pad DOWN: limit back to 140");
        telemetry.update();
    }

    private void logLoop(double now, double actual) {
        if (mode == Mode.IDLE || mode == Mode.CALIBRATE || logLines >= LOG_MAX_LINES) return;
        boolean dead = ctl.encoderDead();
        log.append(String.format(Locale.US, "%.3f,%s,%.3f,%.3f,%.3f,%.3f,%d,%.4f,%d,%.4f,%d,%d,%d\n",
                now, mode, targetTurret, carrotTurret, actual, targetTurret - actual,
                out.on[0] ? 1 : 0, out.position[0], out.on[1] ? 1 : 0, out.position[1], dead ? 1 : 0, handoffs,
                !dead && Math.abs(targetTurret - actual) <= TurretDualServoTuning.gateTolDeg ? 1 : 0));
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

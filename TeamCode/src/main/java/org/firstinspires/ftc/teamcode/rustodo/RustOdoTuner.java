package org.firstinspires.ftc.teamcode.rustodo;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.CommandBase.LoopLog;
import org.firstinspires.ftc.teamcode.CommandBase.LoopTrack;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Properties;

/**
 * Three-wheel odometry (two parallel pods + one perpendicular pod) with the maths in Rust through JNI
 * (libodo3.so, source in native/odo3 at the root of this repo), plus a track-width tuner. Stand-alone:
 * plain LinearOpMode, not OpModeEX / the command base.
 *
 * Java reads the encoders through the SDK (one bulk read per loop) and passes the tick counts to Rust;
 * Rust only does maths. The native methods at the bottom are bound to this class name and package:
 * renaming or moving this file needs the same change in native/odo3/src/lib.rs.
 *
 * Frame: x forward, y left, heading counter-clockwise positive. Centimetres.
 *
 * DRIVE screen: sticks drive (left = move, right = turn), Y resets the pose, X opens the tuner.
 *   Encoder check: push the robot forward -> L and R go up; push it left -> B goes up; turn it
 *   anticlockwise -> R-L goes up. Flip LEFT_DIR / RIGHT_DIR / BACK_DIR (FTC Dashboard) if not.
 *
 * TUNER screen (track width + back-pod offset):
 *   1. Line the robot up with a wall or tile seam and mark the spot. Press A.
 *   2. The robot spins SPIN_TURNS turns (anticlockwise on odd runs, clockwise on even runs) and slows
 *      near the end using the current track-width guess. With a poor guess it stops short or long:
 *      finish with the right stick (slow) until it is back at exactly the start heading. Count the turns.
 *   3. Press B to record. Track width = (right - left distance) / (2 pi turns); back-pod offset =
 *      back distance / (2 pi turns), since a spin in place has no sideways motion.
 *   4. Do 3-6 runs, press D-pad up to apply the mean (also saved to /sdcard/FIRST/rust_odo3.txt and
 *      loaded next time). Do one more run: "measured" should now read SPIN_TURNS.00.
 *   D-pad left/right: turn count. D-pad down: clear runs. X: back to DRIVE (cancels a spin).
 */
@Config
@TeleOp(name = "Rust Odo + Track Width Tuner", group = "Odometry")
public class RustOdoTuner extends LinearOpMode {

    public static String LEFT_POD = "leftPod";
    public static String RIGHT_POD = "rightPod";
    public static String BACK_POD = "backPod";
    public static String LF = "LF", RF = "RF", LB = "LB", RB = "RB";
    /** +1 or -1 so the encoder check above passes. -1 matches the old ODO.java. */
    public static int LEFT_DIR = -1, RIGHT_DIR = -1, BACK_DIR = -1;

    /** goBILDA 4-bar odometry pod: 32 mm omni wheel, 2000 counts/rev = 19.894 ticks/mm. */
    public static double TICKS_PER_MM = 19.89436789;
    /** Starting guesses (old ODO.java); the tuner measures both. Overridden by the save file. */
    public static double TRACK_WIDTH_CM = 24.2;
    /** Back pod's distance forward of the rotation centre (negative = behind). */
    public static double PERP_OFFSET_CM = 9.4;

    public static int SPIN_TURNS = 5;
    public static double SPIN_POWER = 0.35;
    public static double SLOW_POWER = 0.12;
    public static double DRIVE_SPEED = 0.6;

    static final String SAVE_FILE = "/sdcard/FIRST/rust_odo3.txt";

    private enum Mode { DRIVE, TUNE_READY, TUNE_SPIN }

    private DcMotorEx leftPod, rightPod, backPod, lf, rf, lb, rb;
    private final List<double[]> runs = new ArrayList<>(); // {track, perp, dir}
    private String message = "";

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        try {
            System.loadLibrary("odo3");
        } catch (Throwable t) {
            telemetry.addLine("libodo3.so did not load: " + t);
            telemetry.update();
            waitForStart();
            return;
        }
        loadSaved();

        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        leftPod = hardwareMap.get(DcMotorEx.class, LEFT_POD);
        rightPod = hardwareMap.get(DcMotorEx.class, RIGHT_POD);
        backPod = hardwareMap.get(DcMotorEx.class, BACK_POD);
        lf = hardwareMap.get(DcMotorEx.class, LF);
        rf = hardwareMap.get(DcMotorEx.class, RF);
        lb = hardwareMap.get(DcMotorEx.class, LB);
        rb = hardwareMap.get(DcMotorEx.class, RB);
        for (DcMotorEx m : new DcMotorEx[]{lf, rf, lb, rb}) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        double tw = TRACK_WIDTH_CM, po = PERP_OFFSET_CM, tpm = TICKS_PER_MM;
        long h = nativeCreate(0.1 / tpm, tw, po);
        if (h == 0) {
            telemetry.addLine("Bad parameters: TICKS_PER_MM and TRACK_WIDTH_CM must be > 0");
            telemetry.update();
            waitForStart();
            return;
        }

        try {
            telemetry.addLine("Ready. Track " + fmt(tw) + " cm, back-pod offset " + fmt(po) + " cm");
            telemetry.update();
            waitForStart();

            LoopTrack lt = LoopTrack.start("RustOdoTuner");   // appends where the loop time goes to /sdcard/FIRST/logs/loop_log.csv
            Mode mode = Mode.DRIVE;
            int spinDir = 1;
            boolean auto = false;
            long lastNs = System.nanoTime();
            double loopMs = 0;

            while (opModeIsActive()) {
                lt.loop();
                for (LynxModule hub : hubs) hub.clearBulkCache();
                int l = LEFT_DIR * leftPod.getCurrentPosition();
                int r = RIGHT_DIR * rightPod.getCurrentPosition();
                int b = BACK_DIR * backPod.getCurrentPosition();

                // dashboard edits apply live
                if (tw != TRACK_WIDTH_CM || po != PERP_OFFSET_CM || tpm != TICKS_PER_MM) {
                    if (nativeSetParams(h, 0.1 / TICKS_PER_MM, TRACK_WIDTH_CM, PERP_OFFSET_CM) == 0) {
                        tw = TRACK_WIDTH_CM; po = PERP_OFFSET_CM; tpm = TICKS_PER_MM;
                    } else {
                        message = "Rejected bad parameters from the dashboard";
                        TRACK_WIDTH_CM = tw; PERP_OFFSET_CM = po; TICKS_PER_MM = tpm;
                    }
                }
                long t0 = System.nanoTime();
                if (nativeUpdate(h, l, r, b) != 0) message = "Rust update failed";
                double x = nativeX(h), y = nativeY(h), hd = nativeHeading(h);
                double updUs = (System.nanoTime() - t0) / 1e3;

                double v = 0, s = 0, pivot = 0; // team convention: pivot > 0 = clockwise
                switch (mode) {
                    case DRIVE:
                        v = -gamepad1.left_stick_y * DRIVE_SPEED;
                        s = gamepad1.left_stick_x * DRIVE_SPEED;
                        pivot = gamepad1.right_stick_x * DRIVE_SPEED;
                        if (gamepad1.yWasPressed()) nativeSetPose(h, 0, 0, 0);
                        if (gamepad1.xWasPressed()) { mode = Mode.TUNE_READY; message = ""; }
                        break;
                    case TUNE_READY:
                        if (gamepad1.dpadLeftWasPressed() && SPIN_TURNS > 1) SPIN_TURNS--;
                        if (gamepad1.dpadRightWasPressed()) SPIN_TURNS++;
                        if (gamepad1.dpadDownWasPressed()) { runs.clear(); message = "Runs cleared"; }
                        if (gamepad1.dpadUpWasPressed()) applyMean();
                        if (gamepad1.xWasPressed()) mode = Mode.DRIVE;
                        if (gamepad1.aWasPressed()) {
                            nativeTuneBegin(h);
                            spinDir = runs.size() % 2 == 0 ? 1 : -1;
                            auto = true;
                            mode = Mode.TUNE_SPIN;
                            message = "";
                        }
                        break;
                    case TUNE_SPIN: {
                        double done = nativeTuneTurns(h) * spinDir;
                        double stick = gamepad1.right_stick_x;
                        if (Math.abs(stick) > 0.05) auto = false;
                        if (auto) {
                            double left = SPIN_TURNS - done;
                            double p = left > 0.25 ? SPIN_POWER : left > 0.03 ? SLOW_POWER : 0;
                            if (p == 0) auto = false;
                            pivot = -spinDir * p;
                        } else {
                            pivot = stick * 0.25;
                        }
                        if (gamepad1.xWasPressed()) { mode = Mode.TUNE_READY; message = "Run cancelled"; }
                        if (gamepad1.bWasPressed()) {
                            pivot = 0;
                            double t = nativeTuneTrackWidth(h, SPIN_TURNS);
                            double p = nativeTunePerpOffset(h, SPIN_TURNS);
                            if (Double.isNaN(t) || Double.isNaN(p)) {
                                message = "No rotation measured: check the pods are plugged in";
                            } else {
                                runs.add(new double[]{t, p, spinDir});
                                message = String.format(Locale.US, "Run %d: track %.3f, offset %.3f (measured %.3f turns with the old track)",
                                        runs.size(), t, p, done);
                            }
                            mode = Mode.TUNE_READY;
                        }
                        break;
                    }
                }
                drive(v, s, pivot);

                long now = System.nanoTime();
                loopMs = 0.9 * loopMs + 0.1 * (now - lastNs) / 1e6;
                lastNs = now;

                telemetry.addData("Mode", mode);
                if (!message.isEmpty()) telemetry.addLine(message);
                telemetry.addData("Pose", "x %.2f  y %.2f cm  heading %.2f deg", x, y, wrapDeg(Math.toDegrees(hd)));
                telemetry.addData("Ticks", "L %d  R %d  B %d  R-L %d", l, r, b, r - l);
                telemetry.addData("Params", "track %.3f cm, back offset %.3f cm, %.4f ticks/mm", tw, po, tpm);
                telemetry.addData("Loop", "%.2f ms, Rust update %.1f us", loopMs, updUs);
                if (mode == Mode.DRIVE) {
                    telemetry.addLine("Y reset pose | X tuner. Check: forward L,R up; left B up; anticlockwise R-L up");
                } else if (mode == Mode.TUNE_READY) {
                    telemetry.addLine("Line up at the mark, A = spin " + SPIN_TURNS + " turns "
                            + (runs.size() % 2 == 0 ? "anticlockwise" : "clockwise"));
                    telemetry.addLine("D-pad L/R turns, up = apply mean + save, down = clear, X = drive");
                    showRuns();
                } else {
                    telemetry.addData("Measured", "%.3f of %d turns (%s)", nativeTuneTurns(h) * spinDir, SPIN_TURNS,
                            auto ? "auto" : "right stick to finish");
                    telemetry.addLine("Stop at exactly the start heading, then B = record, X = cancel");
                }
                telemetry.update();
            }
        } finally {
            drive(0, 0, 0);
            LoopLog.end();
            nativeFree(h);
        }
    }

    /** Same mixing as DriveBase.drivePowers(vertical, strafe, pivot). */
    private void drive(double v, double s, double pivot) {
        double turn = -pivot;
        double d = Math.max(1.0, Math.abs(v) + Math.abs(s) + Math.abs(turn));
        lf.setPower((v + s + turn) / d);
        rf.setPower((v - s - turn) / d);
        lb.setPower((v - s + turn) / d);
        rb.setPower((v + s - turn) / d);
    }

    private void showRuns() {
        if (runs.isEmpty()) return;
        double[] t = stats(0), p = stats(1);
        telemetry.addData("Runs", "%d  track %.3f +- %.3f cm  offset %.3f +- %.3f cm", runs.size(), t[0], t[1], p[0], p[1]);
        for (int i = Math.max(0, runs.size() - 6); i < runs.size(); i++) {
            double[] run = runs.get(i);
            telemetry.addLine(String.format(Locale.US, "  %d %s  track %.3f  offset %.3f", i + 1,
                    run[2] > 0 ? "ACW" : "CW ", run[0], run[1]));
        }
    }

    /** {mean, sample standard deviation} of column c of the runs. */
    private double[] stats(int c) {
        double m = 0;
        for (double[] run : runs) m += run[c];
        m /= runs.size();
        double v = 0;
        for (double[] run : runs) v += (run[c] - m) * (run[c] - m);
        return new double[]{m, runs.size() > 1 ? Math.sqrt(v / (runs.size() - 1)) : 0};
    }

    private void applyMean() {
        if (runs.isEmpty()) { message = "No runs to apply"; return; }
        TRACK_WIDTH_CM = stats(0)[0];
        PERP_OFFSET_CM = stats(1)[0];
        runs.clear();
        Properties pr = new Properties();
        pr.setProperty("track_width_cm", Double.toString(TRACK_WIDTH_CM));
        pr.setProperty("perp_offset_cm", Double.toString(PERP_OFFSET_CM));
        try (OutputStream o = new FileOutputStream(SAVE_FILE)) {
            pr.store(o, "RustOdoTuner");
            message = "Applied and saved: track " + fmt(TRACK_WIDTH_CM) + ", offset " + fmt(PERP_OFFSET_CM) + ". Do a check run.";
        } catch (Exception e) {
            message = "Applied, but saving failed: " + e.getMessage();
        }
    }

    private void loadSaved() {
        File f = new File(SAVE_FILE);
        if (!f.exists()) return;
        Properties pr = new Properties();
        try (InputStream in = new FileInputStream(f)) {
            pr.load(in);
            double t = Double.parseDouble(pr.getProperty("track_width_cm", "NaN"));
            double p = Double.parseDouble(pr.getProperty("perp_offset_cm", "NaN"));
            if (t > 0 && !Double.isInfinite(t) && !Double.isNaN(p) && !Double.isInfinite(p)) {
                TRACK_WIDTH_CM = t;
                PERP_OFFSET_CM = p;
                message = "Loaded " + SAVE_FILE;
            }
        } catch (Exception e) {
            message = "Could not read " + SAVE_FILE + ": " + e.getMessage();
        }
    }

    private static double wrapDeg(double d) {
        d %= 360;
        if (d > 180) d -= 360;
        if (d <= -180) d += 360;
        return d;
    }

    private static String fmt(double d) {
        return String.format(Locale.US, "%.3f", d);
    }

    // ---- libodo3.so (native/odo3/src/lib.rs). Every entry is panic-guarded; errors come back as values.
    /** 0 if the parameters are invalid. */
    private static native long nativeCreate(double cmPerTick, double trackCm, double perpOffsetCm);
    /** 0 ok, -1 invalid (old parameters kept). */
    private static native int nativeSetParams(long h, double cmPerTick, double trackCm, double perpOffsetCm);
    /** Ticks after the direction signs. 0 ok, -1 error. */
    private static native int nativeUpdate(long h, int left, int right, int back);
    private static native double nativeX(long h);
    private static native double nativeY(long h);
    /** Radians, anticlockwise positive, not wrapped. */
    private static native double nativeHeading(long h);
    private static native void nativeSetPose(long h, double x, double y, double headingRad);
    private static native void nativeTuneBegin(long h);
    /** Turns since nativeTuneBegin with the current track width, anticlockwise positive. */
    private static native double nativeTuneTurns(long h);
    /** Track width that makes the spin since nativeTuneBegin exactly `turns` turns; NaN if no rotation. */
    private static native double nativeTuneTrackWidth(long h, double turns);
    /** Back-pod forward offset from the same spin; NaN if no rotation. */
    private static native double nativeTunePerpOffset(long h, double turns);
    private static native void nativeFree(long h);
}

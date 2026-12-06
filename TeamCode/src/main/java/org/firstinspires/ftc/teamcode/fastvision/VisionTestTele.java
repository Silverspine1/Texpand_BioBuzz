package org.firstinspires.ftc.teamcode.fastvision;

import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.CommandBase.LoopLog;
import org.firstinspires.ftc.teamcode.CommandBase.LoopTrack;
import org.firstinspires.ftc.teamcode.rustodo.RustOdoTuner;
import org.opencv.android.Utils;
import org.opencv.core.Mat;

import java.io.File;
import java.io.FileInputStream;
import java.io.InputStream;
import java.util.List;
import java.util.Locale;
import java.util.Properties;

/**
 * VISION TEST - ball detection, robot detection and AprilTag localisation on the real cameras (or on the simulated feed), with
 * the telemetry that belongs to what is selected. Fast Rust vision (libfastvision.so) running on 1-3 cores.
 *
 * Everything you can change is in FTC Dashboard > Configuration > VisionConfig (edits apply live):
 *   MODE 0 ALL / 1 BALLS / 2 ROBOTS / 3 APRILTAGS, CORES 1-3, CAMERAS 0 BACK only / 1 FRONT only / 2 BOTH, EXTRA_TELEMETRY,
 *   FEED (real cameras / simulated replay), the ball colour (H, S, V), the robot floor tolerance, exposure and gain.
 * Dashboard (http://192.168.43.1:8080/dash) also shows the camera image with what the vision sees and a field view.
 *
 * gamepad1
 *   D-pad up / down     MODE            D-pad left / right   CORES
 *   left / right bumper CAMERAS         A   extra telemetry on / off
 *   B   real cameras <-> simulated feed X   sample the ball colour: put a ball in the centre of the picture, press X
 *   Y   reset the pose to the START pose (odometry and AprilTag correction)
 *   left stick + right stick  drive (needs the drive + odometry motors in the hardware config; RustOdoTuner's names)
 *
 * Pose: the three-wheel odometry (pods and track width as in RustOdoTuner, saved values from its tuner are loaded) gives the
 * vision a pose prior. Without odometry (USE_ODOMETRY off or no pods) the vision runs without field limits and without
 * AprilTags.
 */
@TeleOp(name = "Vision Test (cameras)", group = "Vision")
public class VisionTestTele extends LinearOpMode {
    private static final String[] CAM = {"BACK", "FRONT"};
    private static final String[] MODES = {"ALL", "BALLS", "ROBOTS", "APRILTAGS"};
    private static final String[] CAMS = {"BACK only", "FRONT only", "BOTH"};

    private FastVisionRunner runner;
    private LiveCameras live;
    private SimReplay sim;

    // odometry + drive
    private final Odo3 odo = new Odo3();
    private DcMotorEx leftPod, rightPod, backPod, lf, rf, lb, rb;
    private List<LynxModule> hubs;
    private boolean hasOdo, hasDrive;
    private String hardwareNote = "";

    private String message = "";
    private int appliedFeed = -1, appliedCameras = -1, appliedCores = -1;
    private int appliedFlags = -1;
    private int[] appliedParams = {-1, -1, -1, -1, -1};
    private boolean appliedTipR, appliedTipB;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        FtcDashboard dash = FtcDashboard.getInstance();
        try {
            runner = new FastVisionRunner(VisionConfig.CAPTURE_WIDTH, VisionConfig.CAPTURE_HEIGHT);
        } catch (Throwable t) {
            telemetry.addLine("libfastvision.so did not load / start: " + t);
            telemetry.update();
            waitForStart();
            return;
        }
        live = new LiveCameras(runner);
        sim = new SimReplay(runner);
        loadOdoSaved();
        setupHardware();

        telemetry.addLine("Vision Test ready. Dashboard > Configuration > VisionConfig. Press START.");
        telemetry.addLine(hardwareNote);
        telemetry.update();
        waitForStart();

        resetPose();
        long lastTelemetry = 0, lastImage = 0;
        LoopTrack lt = LoopTrack.start("VisionTestTele");   // appends to /sdcard/FIRST/logs/loop_log.csv
        try {
            while (opModeIsActive()) {
                lt.loop();
                gamepadInput();
                clampConfig();
                applySelection();
                double[] pose = updatePose();
                applyVisionSettings();
                live.update();
                drive();

                long now = System.nanoTime();
                if (now - lastImage > 200_000_000L) {
                    lastImage = now;
                    sendDashboard(dash, pose);
                }
                if (now - lastTelemetry > 100_000_000L) {
                    lastTelemetry = now;
                    showTelemetry(pose);
                }
                sleep(2);
            }
        } finally {
            LoopLog.end();
            if (sim != null) sim.stop();
            if (live != null) live.stop();
            if (runner != null) runner.close();
            setDrive(0, 0, 0);
        }
    }

    // ------------------------------------------------------------------ hardware / pose
    private void setupHardware() {
        try {
            hubs = hardwareMap.getAll(LynxModule.class);
            for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            leftPod = hardwareMap.get(DcMotorEx.class, RustOdoTuner.LEFT_POD);
            rightPod = hardwareMap.get(DcMotorEx.class, RustOdoTuner.RIGHT_POD);
            backPod = hardwareMap.get(DcMotorEx.class, RustOdoTuner.BACK_POD);
            hasOdo = true;
        } catch (Exception e) {
            hasOdo = false;
            hardwareNote = "No odometry pods found (" + RustOdoTuner.LEFT_POD + "/" + RustOdoTuner.RIGHT_POD + "/" + RustOdoTuner.BACK_POD
                    + "): vision runs without a pose prior.";
        }
        try {
            lf = hardwareMap.get(DcMotorEx.class, RustOdoTuner.LF);
            rf = hardwareMap.get(DcMotorEx.class, RustOdoTuner.RF);
            lb = hardwareMap.get(DcMotorEx.class, RustOdoTuner.LB);
            rb = hardwareMap.get(DcMotorEx.class, RustOdoTuner.RB);
            for (DcMotorEx m : new DcMotorEx[]{lf, rf, lb, rb}) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            hasDrive = true;
        } catch (Exception e) {
            hasDrive = false;
        }
    }

    private void loadOdoSaved() {
        File f = new File("/sdcard/FIRST/rust_odo3.txt");
        if (!f.exists()) return;
        Properties pr = new Properties();
        try (InputStream in = new FileInputStream(f)) {
            pr.load(in);
            double t = Double.parseDouble(pr.getProperty("track_width_cm", "NaN"));
            double p = Double.parseDouble(pr.getProperty("perp_offset_cm", "NaN"));
            if (t > 0 && !Double.isInfinite(t) && !Double.isNaN(p) && !Double.isInfinite(p)) {
                RustOdoTuner.TRACK_WIDTH_CM = t;
                RustOdoTuner.PERP_OFFSET_CM = p;
            }
        } catch (Exception ignored) {
        }
    }

    private boolean hasPrior() {
        return VisionConfig.FEED == 1 || (VisionConfig.USE_ODOMETRY && hasOdo);
    }

    private void resetPose() {
        odo.reset();
        runner.resetLocalizer(VisionConfig.START_X_IN, VisionConfig.START_Y_IN, Math.toRadians(VisionConfig.START_HEADING_DEG));
        if (VisionConfig.FEED == 1) sim.frame = 0;
    }

    /** Field pose [x in, y in, heading rad] that the vision gets as its odometry prior (also pushes it to the runner). */
    private double[] updatePose() {
        if (VisionConfig.FEED == 1) {
            SimReplay.Row r = sim.current();
            if (r == null) return new double[]{0, 0, 0};
            if (sim.wrapped) {
                sim.wrapped = false;
                runner.resetLocalizer(r.odX, r.odY, r.odTh);
            }
            return new double[]{r.odX, r.odY, r.odTh};
        }
        double h0 = Math.toRadians(VisionConfig.START_HEADING_DEG);
        if (hasOdo) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            // same signs as RustOdoTuner (LEFT_DIR etc.)
            int l = RustOdoTuner.LEFT_DIR * leftPod.getCurrentPosition();
            int r = RustOdoTuner.RIGHT_DIR * rightPod.getCurrentPosition();
            int b = RustOdoTuner.BACK_DIR * backPod.getCurrentPosition();
            odo.update(l, r, b, 0.1 / RustOdoTuner.TICKS_PER_MM, RustOdoTuner.TRACK_WIDTH_CM, RustOdoTuner.PERP_OFFSET_CM);
        }
        double xin = odo.x / 2.54, yin = odo.y / 2.54;
        double fx = VisionConfig.START_X_IN + Math.cos(h0) * xin - Math.sin(h0) * yin;
        double fy = VisionConfig.START_Y_IN + Math.sin(h0) * xin + Math.cos(h0) * yin;
        double[] p = {fx, fy, h0 + odo.h};
        runner.setOdometry(p[0], p[1], p[2]);
        return p;
    }

    private void drive() {
        if (!hasDrive || VisionConfig.FEED == 1) return;
        setDrive(-gamepad1.left_stick_y * 0.6, gamepad1.left_stick_x * 0.6, gamepad1.right_stick_x * 0.6);
    }

    /** Same mixing as RustOdoTuner / DriveBase.drivePowers(vertical, strafe, pivot). */
    private void setDrive(double v, double s, double pivot) {
        if (!hasDrive) return;
        double turn = -pivot;
        double d = Math.max(1.0, Math.abs(v) + Math.abs(s) + Math.abs(turn));
        lf.setPower((v + s + turn) / d);
        rf.setPower((v - s - turn) / d);
        lb.setPower((v - s + turn) / d);
        rb.setPower((v + s - turn) / d);
    }

    // ------------------------------------------------------------------ controls
    private void gamepadInput() {
        if (gamepad1.dpadUpWasPressed()) VisionConfig.MODE = (VisionConfig.MODE + 1) % 4;
        if (gamepad1.dpadDownWasPressed()) VisionConfig.MODE = (VisionConfig.MODE + 3) % 4;
        if (gamepad1.dpadRightWasPressed()) VisionConfig.CORES = Math.min(3, VisionConfig.CORES + 1);
        if (gamepad1.dpadLeftWasPressed()) VisionConfig.CORES = Math.max(1, VisionConfig.CORES - 1);
        if (gamepad1.rightBumperWasPressed()) VisionConfig.CAMERAS = (VisionConfig.CAMERAS + 1) % 3;
        if (gamepad1.leftBumperWasPressed()) VisionConfig.CAMERAS = (VisionConfig.CAMERAS + 2) % 3;
        if (gamepad1.aWasPressed()) VisionConfig.EXTRA_TELEMETRY = !VisionConfig.EXTRA_TELEMETRY;
        if (gamepad1.bWasPressed()) VisionConfig.FEED = 1 - VisionConfig.FEED;
        if (gamepad1.yWasPressed()) resetPose();
        if (gamepad1.xWasPressed()) {
            int cam = VisionConfig.CAMERAS == 1 ? 1 : 0;
            double[] s = runner.centreHsv(cam);
            if (s == null) {
                message = "X: no frame yet to sample";
            } else {
                VisionConfig.BALL_H_LOW = (int) Math.max(0, s[0] - 12);
                VisionConfig.BALL_H_HIGH = (int) Math.min(179, s[0] + 12);
                VisionConfig.BALL_S_MIN = (int) Math.max(0, s[1] - 70);
                VisionConfig.BALL_V_MIN = (int) Math.max(0, s[2] - 90);
                message = String.format(Locale.US, "X: sampled HSV %.0f/%.0f/%.0f -> H %d-%d, S>=%d, V>=%d (check: a ball must be circled)",
                        s[0], s[1], s[2], VisionConfig.BALL_H_LOW, VisionConfig.BALL_H_HIGH, VisionConfig.BALL_S_MIN, VisionConfig.BALL_V_MIN);
            }
        }
    }

    private void clampConfig() {
        VisionConfig.MODE = Math.max(0, Math.min(3, VisionConfig.MODE));
        VisionConfig.CORES = Math.max(1, Math.min(3, VisionConfig.CORES));
        VisionConfig.CAMERAS = Math.max(0, Math.min(2, VisionConfig.CAMERAS));
        VisionConfig.FEED = Math.max(0, Math.min(1, VisionConfig.FEED));
    }

    /** Feed, camera selection and core count changes. */
    private void applySelection() {
        boolean back = VisionConfig.CAMERAS != 1, front = VisionConfig.CAMERAS != 0;
        if (VisionConfig.FEED != appliedFeed || VisionConfig.CAMERAS != appliedCameras) {
            runner.setActiveCameras(back, front);
            if (VisionConfig.FEED == 0) {
                sim.stop();
                live.start(hardwareMap, back, front);
            } else {
                live.stop();
                if (sim.rows.isEmpty() && !sim.load()) {
                    message = sim.error;
                    VisionConfig.FEED = 0;
                    return;
                }
                sim.setCameras(back, front);
                sim.start();
            }
            appliedFeed = VisionConfig.FEED;
            appliedCameras = VisionConfig.CAMERAS;
            if (VisionConfig.FEED == 1) message = "simulated feed (8 frames/s): " + SimReplay.DIR;
            appliedFlags = -1;
        }
        if (VisionConfig.CORES != appliedCores) {
            runner.setCores(VisionConfig.CORES);
            appliedCores = VisionConfig.CORES;
        }
    }

    /** Stage switches, tag state and the tunables, pushed to Rust only when they change. */
    private void applyVisionSettings() {
        int flags = 0;
        switch (VisionConfig.MODE) {
            case 0: flags = FastVision.BALLS | FastVision.ROBOTS | FastVision.TAGS; break;
            case 1: flags = FastVision.BALLS; break;
            case 2: flags = FastVision.ROBOTS; break;
            default: flags = FastVision.TAGS; break;
        }
        if (!hasPrior()) flags |= FastVision.NO_PRIOR;
        boolean tr = false, tb = false;
        if (VisionConfig.FEED == 1 && sim.current() != null) {
            tr = sim.current().tippedRed;
            tb = sim.current().tippedBlue;
        }
        if (flags != appliedFlags || tr != appliedTipR || tb != appliedTipB) {
            runner.configure(flags, tr, tb);
            appliedFlags = flags;
            appliedTipR = tr;
            appliedTipB = tb;
        }
        int[] p = {VisionConfig.BALL_H_LOW, VisionConfig.BALL_H_HIGH, VisionConfig.BALL_S_MIN, VisionConfig.BALL_V_MIN, VisionConfig.ROBOT_FLOOR_TOLERANCE};
        for (int i = 0; i < p.length; i++) {
            if (p[i] != appliedParams[i]) {
                runner.setParam(i, p[i]);
                appliedParams[i] = p[i];
            }
        }
    }

    // ------------------------------------------------------------------ telemetry
    private boolean showBalls() { return VisionConfig.MODE == 0 || VisionConfig.MODE == 1; }
    private boolean showRobots() { return VisionConfig.MODE == 0 || VisionConfig.MODE == 2; }
    private boolean showTags() { return VisionConfig.MODE == 0 || VisionConfig.MODE == 3; }

    private void showTelemetry(double[] pose) {
        boolean back = VisionConfig.CAMERAS != 1, front = VisionConfig.CAMERAS != 0;
        telemetry.addLine(String.format(Locale.US, "VISION TEST   mode %s   cameras %s   %d core%s   feed %s   pose prior %s",
                MODES[VisionConfig.MODE], CAMS[VisionConfig.CAMERAS], VisionConfig.CORES, VisionConfig.CORES == 1 ? "" : "s",
                VisionConfig.FEED == 0 ? "REAL" : "SIM", hasPrior() ? "ON" : "OFF"));
        if (!message.isEmpty()) telemetry.addLine(message);
        int limit = VisionConfig.MODE == 0 ? 5 : 12;
        for (int cam = 0; cam < 2; cam++) {
            if ((cam == 0 && !back) || (cam == 1 && !front)) continue;
            FastVisionRunner.CamStats st = runner.stats[cam];
            telemetry.addLine("----- " + CAM[cam] + " camera -----");
            // PROCESSING speed first: ms the vision needs for one frame and the frame rate that would allow; then what is really processed live
            double procMs = st.computeMs;
            telemetry.addData(CAM[cam] + " PROCESSING", "%.1f ms/frame = up to %.0f fps (%d core%s: the two jobs of a frame run in parallel)   live %.1f fps processed (camera delivers %.1f)",
                    procMs, procMs > 0 ? 1000.0 / procMs : 0, VisionConfig.CORES, VisionConfig.CORES == 1 ? "" : "s", st.visionFps.get(), st.cameraFps.get());
            if (VisionConfig.FEED == 0) {
                // DIAGNOSIS of a dark picture: brightness of the frame AS THE CAMERA DELIVERS IT, and what the camera says its controls are
                telemetry.addData(CAM[cam] + " CAMERA", "frame %dx%d %dch, mean brightness %.0f / 255   |   %s   |   %s", st.frameCols, st.frameRows, st.frameChannels,
                        st.meanLuma, live.readback[cam].isEmpty() ? "controls not read yet" : live.readback[cam], live.ranges[cam]);
            }
            FastVision.Result r = runner.latest(cam);
            if (r == null) {
                telemetry.addData(CAM[cam] + " status", VisionConfig.FEED == 0 ? "waiting for frames: " + live.status[cam] : "waiting for the simulated feed");
                continue;
            }
            if (showBalls()) {
                telemetry.addData(CAM[cam] + " BALLS", "%d", r.nBalls);
                for (int i = 0; i < Math.min(limit, r.nBalls); i++) {
                    double[] b = r.balls[i];
                    telemetry.addLine(String.format(Locale.US, "   #%d field (%.1f, %.1f) in   %.0f in from the camera%s", i + 1, b[4], b[5], b[3],
                            b[6] > 1 ? "   (touching group of " + (int) b[6] + ")" : ""));
                }
            }
            if (showRobots()) {
                telemetry.addData(CAM[cam] + " ROBOTS", "%d", r.nRobots);
                for (int i = 0; i < Math.min(limit, r.nRobots); i++) {
                    double[] b = r.robots[i];
                    String al = b[5] > 0 ? "red" : b[5] < 0 ? "blue" : "?";
                    telemetry.addLine(String.format(Locale.US, "   #%d field (%.1f, %.1f) in  heading %.0f deg  %.0f in away  plate %s", i + 1, b[0], b[1],
                            Math.toDegrees(b[2]), b[3], al));
                }
            }
            if (showTags()) {
                if (!hasPrior()) {
                    telemetry.addData(CAM[cam] + " APRILTAGS", "need a pose prior (odometry): off");
                } else {
                    StringBuilder ids = new StringBuilder();
                    for (int i = 0; i < r.nTags; i++) ids.append((int) r.tags[i][0]).append(r.tags[i][2] != 0 ? "" : "?").append(' ');
                    telemetry.addData(CAM[cam] + " APRILTAGS", "%d seen   ids %s", r.nTags, r.nTags == 0 ? "-" : ids.toString().trim());
                    if (r.poseValid) {
                        telemetry.addLine(String.format(Locale.US, "   tag fix: x %.1f  y %.1f in  heading %.1f deg   (%d tags, %.2f px rms)",
                                r.poseX, r.poseY, Math.toDegrees(r.poseTh), r.poseTags, r.poseRmsPx));
                    }
                }
            }
            if (VisionConfig.EXTRA_TELEMETRY) {
                telemetry.addLine(String.format(Locale.US, "   time ms: total %.1f | balls %.1f robots %.1f tags %.1f | cells read %.0f of %.0f",
                        r.totalUs / 1000, r.ballsUs / 1000, r.robotsUs / 1000, r.tagsUs / 1000, r.activeCells, r.gridCells));
                StringBuilder p = new StringBuilder("   profile us:");
                for (int k = 0; k < 18; k++) if (r.prof[k] >= 20) p.append(String.format(Locale.US, " %s %.0f,", FastVision.PROF_NAMES[k], r.prof[k]));
                telemetry.addLine(p.toString());
                telemetry.addLine(String.format(Locale.US, "   frames dropped %d   bad size %d   errors %d (last %d)   latency %.0f ms   camera: %s   (%s; %s)",
                        st.dropped, st.badSize, st.errors, st.lastError, st.latencyMs, VisionConfig.FEED == 0 ? live.status[cam] : "sim",
                        VisionConfig.EXPOSURE_AUTO ? "auto exposure" : "manual exposure", VisionConfig.FEED == 0 ? live.ranges[cam] : ""));
            }
        }
        if (showTags() && hasPrior()) {
            FastVision.Result r0 = runner.latest(back ? 0 : 1);
            if (r0 != null) {
                telemetry.addLine(String.format(Locale.US, "POSE odometry (%.1f, %.1f, %.0f deg)  ->  corrected (%.1f, %.1f, %.0f deg)  tag fixes %.0f  sigma %.1f in",
                        pose[0], pose[1], Math.toDegrees(pose[2]), r0.estX, r0.estY, Math.toDegrees(r0.estTh), r0.fixes, r0.estSigma));
            }
        }
        if (VisionConfig.EXTRA_TELEMETRY) {
            telemetry.addLine(String.format(Locale.US, "workers busy %.0f %%   hint: D-pad up/down mode, left/right cores, bumpers cameras, A extra, B feed, X sample ball colour, Y reset pose",
                    runner.utilisation() * 100));
        }
        telemetry.update();
    }

    // ------------------------------------------------------------------ Dashboard image + field view
    private void sendDashboard(FtcDashboard dash, double[] pose) {
        boolean back = VisionConfig.CAMERAS != 1, front = VisionConfig.CAMERAS != 0;
        int ncam = (back ? 1 : 0) + (front ? 1 : 0);
        Bitmap out = Bitmap.createBitmap(640 * ncam, 480, Bitmap.Config.ARGB_8888);
        Canvas c = new Canvas(out);
        Paint p = new Paint();
        p.setAntiAlias(true);
        p.setStyle(Paint.Style.STROKE);
        p.setStrokeWidth(2);
        p.setTextSize(14);
        int slot = 0;
        boolean any = false;
        for (int cam = 0; cam < 2; cam++) {
            if ((cam == 0 && !back) || (cam == 1 && !front)) continue;
            int ox = 640 * slot++;
            Mat d = runner.displayCopy(cam);
            FastVision.Result r = runner.latest(cam);
            if (d != null) {
                Bitmap bmp = Bitmap.createBitmap(d.cols(), d.rows(), Bitmap.Config.ARGB_8888);
                Utils.matToBitmap(d, bmp);
                d.release();
                c.drawBitmap(bmp, ox, 0, null);
                bmp.recycle();
                any = true;
            }
            p.setColor(Color.WHITE);
            p.setStyle(Paint.Style.FILL);
            double pm = runner.stats[cam].computeMs;
            c.drawText(String.format(Locale.US, "%s  processing %.1f ms = up to %.0f fps   (live %.1f fps)", CAM[cam], pm, pm > 0 ? 1000.0 / pm : 0,
                    runner.stats[cam].visionFps.get()), ox + 6, 16, p);
            p.setStyle(Paint.Style.STROKE);
            if (r != null) drawOverlay(c, p, r, ox);
        }
        if (any) dash.sendImage(out);
        TelemetryPacket pk = new TelemetryPacket();
        com.acmerobotics.dashboard.canvas.Canvas f = pk.fieldOverlay();
        f.setStroke("#ffaa00");
        box(f, pose[0], pose[1], pose[2], 8.95, 6.55);
        for (int cam = 0; cam < 2; cam++) {
            if ((cam == 0 && !back) || (cam == 1 && !front)) continue;
            FastVision.Result r = runner.latest(cam);
            if (r == null) continue;
            if (showBalls()) {
                f.setFill("#00ffff");
                for (int i = 0; i < r.nBalls; i++) f.fillCircle(r.balls[i][4], r.balls[i][5], 1.5);
            }
            if (showRobots()) {
                for (int i = 0; i < r.nRobots; i++) {
                    double[] b = r.robots[i];
                    f.setStroke(b[5] > 0 ? "#ff4444" : b[5] < 0 ? "#5588ff" : "#ff00ff");
                    box(f, b[0], b[1], b[2], 9, 9);
                }
            }
            if (showTags() && hasPrior()) {
                if (r.poseValid) {
                    f.setStroke(cam == 0 ? "#00cc88" : "#66ff66");
                    box(f, r.poseX, r.poseY, r.poseTh, 8.95, 6.55);
                }
                f.setStroke("#44ff44");
                box(f, r.estX, r.estY, r.estTh, 8.95, 6.55);
            }
        }
        dash.sendTelemetryPacket(pk);
    }

    private void drawOverlay(Canvas c, Paint p, FastVision.Result r, int ox) {
        if (showBalls()) {
            p.setColor(Color.CYAN);
            for (int i = 0; i < r.nBalls; i++) {
                double[] b = r.balls[i];
                c.drawCircle(ox + (float) b[0] / 2, (float) b[1] / 2, (float) Math.max(3, b[2] / 2) + 2, p);
            }
        }
        if (showRobots()) {
            int[][] e = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
            for (int i = 0; i < r.nRobots; i++) {
                double[] b = r.robots[i];
                p.setColor(b[5] > 0 ? Color.RED : b[5] < 0 ? Color.rgb(80, 130, 255) : Color.MAGENTA);
                for (int[] ed : e) {
                    double ax = b[7 + 2 * ed[0]], ay = b[8 + 2 * ed[0]], bx = b[7 + 2 * ed[1]], by = b[8 + 2 * ed[1]];
                    if (!Double.isNaN(ax) && !Double.isNaN(bx)) c.drawLine(ox + (float) ax / 2, (float) ay / 2, ox + (float) bx / 2, (float) by / 2, p);
                }
            }
        }
        if (showTags() && hasPrior()) {
            for (int i = 0; i < r.nTags; i++) {
                double[] t = r.tags[i];
                p.setColor(t[2] != 0 ? Color.GREEN : Color.rgb(255, 150, 0));
                for (int k = 0; k < 4; k++) {
                    int k2 = (k + 1) % 4;
                    c.drawLine(ox + (float) t[3 + 2 * k] / 2, (float) t[4 + 2 * k] / 2, ox + (float) t[3 + 2 * k2] / 2, (float) t[4 + 2 * k2] / 2, p);
                }
                p.setStyle(Paint.Style.FILL);
                c.drawText("" + (int) t[0], ox + (float) t[11] / 2 + 8, (float) t[12] / 2 - 8, p);
                p.setStyle(Paint.Style.STROKE);
            }
        }
    }

    private static void box(com.acmerobotics.dashboard.canvas.Canvas g, double x, double y, double th, double hx, double hy) {
        double c = Math.cos(th), s = Math.sin(th);
        double[] xs = new double[4], ys = new double[4];
        double[][] q = {{hx, hy}, {hx, -hy}, {-hx, -hy}, {-hx, hy}};
        for (int i = 0; i < 4; i++) {
            xs[i] = x + c * q[i][0] - s * q[i][1];
            ys[i] = y + s * q[i][0] + c * q[i][1];
        }
        g.strokePolygon(xs, ys);
        g.strokeLine(x, y, x + c * hx, y + s * hx);
    }
}

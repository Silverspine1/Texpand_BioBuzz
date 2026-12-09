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
import org.opencv.imgcodecs.Imgcodecs;
import org.opencv.imgproc.Imgproc;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.PrintWriter;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.Properties;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * VISION TEST - ball detection, robot detection and AprilTag localisation on the real cameras (or on the simulated feed), with
 * the telemetry that belongs to what is selected. Fast Rust vision (libfastvision.so) running on 1-3 cores.
 *
 * Everything you can change is in FTC Dashboard > Configuration > VisionConfig (edits apply live):
 *   MODE 0 ALL / 1 BALLS / 2 ROBOTS / 3 APRILTAGS, CORES 1-3, CAMERAS 0 BACK only / 1 FRONT only / 2 BOTH, EXTRA_TELEMETRY,
 *   FEED (real cameras / simulated replay), PARTIAL_FIELD (your 4 x 6 mat field) or the full field, the ball colour (H, S, V),
 *   the robot floor tolerance, exposure and gain, TAG_MODE, LIGHTING_LABEL.
 * Dashboard (http://192.168.43.1:8080/dash) shows the camera image with what the vision sees (robot mask in PURPLE, balls YELLOW,
 * tag candidates outlined) and a field view.
 *
 * gamepad1
 *   D-pad up / down     MODE            D-pad left / right   CORES
 *   left / right bumper CAMERAS         A   extra telemetry on / off
 *   B   real cameras <-> simulated feed X   sample the ball colour: put a ball in the centre of the picture, press X
 *   Y   reset the pose to the START pose (odometry and AprilTag correction)
 *   BACK  SAVE IMAGES of the selected cameras to /sdcard/FIRST/vision_shots/ (raw PNG + the picture with the detections drawn +
 *         a text note with the settings and results; the file names carry LIGHTING_LABEL: repeat in different lighting)
 *   left stick + right stick  drive (needs the drive + odometry motors in the hardware config; RustOdoTuner's names)
 *
 * Pose: with USE_ODOMETRY the three-wheel odometry (pods and track width as in RustOdoTuner) gives the vision a pose prior and the
 * AprilTags correct it. WITHOUT odometry, or when the pose is lost, the AprilTags are searched in the whole picture and the robot
 * localises from them alone (it needs to see tags; two or more are best).
 */
@TeleOp(name = "Vision Test (cameras)", group = "Vision")
public class VisionTestTele extends LinearOpMode {
    private static final String[] CAM = {"BACK", "FRONT"};
    private static final String[] MODES = {"ALL", "BALLS", "ROBOTS", "APRILTAGS"};
    private static final String[] CAMS = {"BACK only", "FRONT only", "BOTH"};
    private static final String SHOTS_DIR = "/sdcard/FIRST/vision_shots/";

    private FastVisionRunner runner;
    private LiveCameras live;
    private SimReplay sim;

    // odometry + drive
    private final Odo3 odo = new Odo3();
    private DcMotorEx leftPod, rightPod, backPod, lf, rf, lb, rb;
    private List<LynxModule> hubs;
    private boolean hasOdo, hasDrive;
    private String hardwareNote = "";

    // odometry history (team frame) and the timestamped tag reset: here only its gate is shown (Competition TeleOp applies it)
    private final PoseHistory history = new PoseHistory();
    private final VisionReset visionReset = new VisionReset(history);

    private String message = "";
    private int appliedFeed = -1, appliedCameras = -1, appliedCores = -1;
    private int appliedFlags = -1;
    private int[] appliedParams = {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1};
    private static final int[] PARAM_IDS = {0, 1, 2, 3, 4, 5, FastVision.P_BALL_ADAPTIVE, FastVision.P_BALL_NEST_PCT, FastVision.P_BALL_FILL_PCT, FastVision.P_BALL_V_FLOOR};
    private boolean appliedTipR, appliedTipB;
    private Boolean appliedGoalBlue = null;
    private double[] appliedField = {Double.NaN, 0, 0, 0};
    private final ExecutorService saver = Executors.newSingleThreadExecutor();
    private boolean[] savePending = new boolean[2];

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
        runner.setPriorProvider(n -> {
            double[] t = history.at(n);
            return t == null ? null : TeamFrame.poseToRust(t[0], t[1], t[2]);
        });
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
                pollSaved(pose);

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
            saver.shutdown();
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
                    + "): the robot localises from the AprilTags alone.";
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

    /** True when odometry gives the vision a pose; false = the AprilTags alone localise the robot. */
    private boolean usePrior() {
        return VisionConfig.FEED == 1 || (VisionConfig.USE_ODOMETRY && hasOdo);
    }

    /** The field that exists [x0, x1, y0, y1] in the Rust frame (inches, centre origin: what the vision wants; shown to you in team cm). */
    private static double[] fieldBounds() {
        return VisionRig.fieldBounds();   // the wall line is a team Y (cm); team Y runs along the Rust x axis
    }

    /** "field X 0..359 cm, Y 119..359 cm" for a Rust field rectangle. */
    private static String fieldText(double[] fb) {
        double[] lo = TeamFrame.pointToTeam(fb[0], fb[2]), hi = TeamFrame.pointToTeam(fb[1], fb[3]);
        return String.format(Locale.US, "X %.0f..%.0f cm, Y %.0f..%.0f cm", Math.min(lo[0], hi[0]), Math.max(lo[0], hi[0]), Math.min(lo[1], hi[1]), Math.max(lo[1], hi[1]));
    }

    /** The start pose in the Rust frame {x in, y in, theta rad}. */
    private static double[] startRust() {
        return TeamFrame.poseToRust(VisionConfig.START_X_CM, VisionConfig.START_Y_CM, VisionConfig.START_HEADING_DEG);
    }

    private void resetPose() {
        odo.reset();
        double[] sp = startRust();
        runner.resetLocalizer(sp[0], sp[1], sp[2]);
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
        double[] sp = startRust();
        double h0 = sp[2];
        if (hasOdo) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            // same signs as RustOdoTuner (LEFT_DIR etc.)
            int l = RustOdoTuner.LEFT_DIR * leftPod.getCurrentPosition();
            int r = RustOdoTuner.RIGHT_DIR * rightPod.getCurrentPosition();
            int b = RustOdoTuner.BACK_DIR * backPod.getCurrentPosition();
            odo.update(l, r, b, 0.1 / RustOdoTuner.TICKS_PER_MM, RustOdoTuner.TRACK_WIDTH_CM, RustOdoTuner.PERP_OFFSET_CM);
        }
        double xin = odo.x / 2.54, yin = odo.y / 2.54;
        double fx = sp[0] + Math.cos(h0) * xin - Math.sin(h0) * yin;
        double fy = sp[1] + Math.sin(h0) * xin + Math.cos(h0) * yin;
        double[] p = {fx, fy, h0 + odo.h};
        runner.setOdometry(p[0], p[1], p[2]);
        double[] tm = TeamFrame.poseToTeam(p[0], p[1], p[2]);
        history.record(System.nanoTime(), tm[0], tm[1], tm[2]);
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
        if (gamepad1.backWasPressed() || VisionConfig.SAVE_IMAGES_NOW) {
            VisionConfig.SAVE_IMAGES_NOW = false;
            boolean back = VisionConfig.CAMERAS != 1, front = VisionConfig.CAMERAS != 0;
            if (back) { runner.requestSave(0); savePending[0] = true; }
            if (front) { runner.requestSave(1); savePending[1] = true; }
            message = "saving images of the selected cameras ...";
        }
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
        VisionConfig.TAG_MODE = Math.max(0, Math.min(2, VisionConfig.TAG_MODE));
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

    /** Stage switches, tag state, field and the tunables, pushed to Rust only when they change. */
    private void applyVisionSettings() {
        int flags;
        switch (VisionConfig.MODE) {
            case 0: flags = FastVision.BALLS | FastVision.ROBOTS | FastVision.TAGS; break;
            case 1: flags = FastVision.BALLS; break;
            case 2: flags = FastVision.ROBOTS; break;
            default: flags = FastVision.TAGS; break;
        }
        if (!usePrior()) flags |= FastVision.NO_ODOM;
        if (VisionConfig.GOAL) flags |= FastVision.GOAL;
        boolean tr = false, tb = false;
        if (VisionConfig.FEED == 1 && sim.current() != null) {
            tr = sim.current().tippedRed;
            tb = sim.current().tippedBlue;
        }
        if (appliedGoalBlue == null || appliedGoalBlue != VisionConfig.GOAL_BLUE) {
            runner.setParam(FastVision.P_GOAL_BLUE, VisionConfig.GOAL_BLUE ? 1 : 0);
            runner.goalReset(VisionConfig.GOAL_BLUE ? 1 : -1);
            appliedGoalBlue = VisionConfig.GOAL_BLUE;
        }
        if (flags != appliedFlags || tr != appliedTipR || tb != appliedTipB) {
            runner.configure(flags, tr, tb);
            appliedFlags = flags;
            appliedTipR = tr;
            appliedTipB = tb;
        }
        int[] p = {VisionConfig.BALL_H_LOW, VisionConfig.BALL_H_HIGH, VisionConfig.BALL_S_MIN, VisionConfig.BALL_V_MIN,
                VisionConfig.ROBOT_FLOOR_TOLERANCE, usePrior() ? VisionConfig.TAG_MODE : 1,
                VisionConfig.BALL_ADAPTIVE ? 1 : 0, VisionConfig.BALL_NEST_MIN_PCT, VisionConfig.BALL_FILL_MIN_PCT, VisionConfig.BALL_V_FLOOR};
        for (int i = 0; i < p.length; i++) {
            if (p[i] != appliedParams[i]) {
                runner.setParam(PARAM_IDS[i], p[i]);
                appliedParams[i] = p[i];
            }
        }
        double[] f = fieldBounds();
        if (f[0] != appliedField[0] || f[1] != appliedField[1] || f[2] != appliedField[2] || f[3] != appliedField[3]) {
            runner.setField(f[0], f[1], f[2], f[3]);
            appliedField = f;
        }
    }

    // ------------------------------------------------------------------ telemetry
    private boolean showBalls() { return VisionConfig.MODE == 0 || VisionConfig.MODE == 1; }
    private boolean showRobots() { return VisionConfig.MODE == 0 || VisionConfig.MODE == 2; }
    private boolean showTags() { return VisionConfig.MODE == 0 || VisionConfig.MODE == 3; }

    /** "47 cm FORWARD, 16 cm to the LEFT" relative to the camera (forward = the way the camera looks along the floor). Input in inches. */
    private static String rel(double fwd, double left) {
        return String.format(Locale.US, "%.0f cm %s, %.0f cm %s", Math.abs(fwd) * 2.54, fwd >= 0 ? "FORWARD" : "BEHIND", Math.abs(left) * 2.54, left >= 0 ? "to the LEFT" : "to the RIGHT");
    }

    private void showTelemetry(double[] pose) {
        boolean back = VisionConfig.CAMERAS != 1, front = VisionConfig.CAMERAS != 0;
        double[] fb = fieldBounds();
        telemetry.addLine(String.format(Locale.US, "VISION TEST   mode %s   cameras %s   %d core%s   feed %s   field %s",
                MODES[VisionConfig.MODE], CAMS[VisionConfig.CAMERAS], VisionConfig.CORES, VisionConfig.CORES == 1 ? "" : "s",
                VisionConfig.FEED == 0 ? "REAL" : "SIM", (VisionConfig.PARTIAL_FIELD ? "PARTIAL " : "FULL ") + fieldText(fb)));
        telemetry.addLine("all positions: TEAM frame, cm, (0, 0) = the red audience-left corner, +X to the back wall, +Y toward blue, heading 0 = facing the back wall");
        telemetry.addLine(usePrior() ? "pose source: ODOMETRY, corrected by the AprilTags (TAG_MODE " + VisionConfig.TAG_MODE + ")"
                : "pose source: APRILTAGS ONLY (no odometry): the tags are searched in the whole picture");
        if (!message.isEmpty()) telemetry.addLine(message);
        int limit = VisionConfig.MODE == 0 ? 5 : 12;
        FastVision.Result any = null;
        for (int cam = 0; cam < 2; cam++) {
            if ((cam == 0 && !back) || (cam == 1 && !front)) continue;
            FastVisionRunner.CamStats st = runner.stats[cam];
            telemetry.addLine("=============== " + CAM[cam] + " camera ===============");
            double procMs = st.computeMs;
            telemetry.addData(CAM[cam] + " PROCESSING", "%.1f ms/frame = up to %.0f fps   (live %.1f fps processed, camera delivers %.1f)",
                    procMs, procMs > 0 ? 1000.0 / procMs : 0, st.visionFps.get(), st.cameraFps.get());
            if (VisionConfig.FEED == 0) {
                telemetry.addData(CAM[cam] + " CAMERA", "frame %dx%d %dch, mean brightness %.0f / 255   |   %s   |   %s", st.frameCols, st.frameRows, st.frameChannels,
                        st.meanLuma, live.readback[cam].isEmpty() ? "controls not read yet" : live.readback[cam], live.ranges[cam]);
            }
            FastVision.Result r = runner.latest(cam);
            if (r == null) {
                telemetry.addData(CAM[cam] + " status", VisionConfig.FEED == 0 ? "waiting for frames: " + live.status[cam] : "waiting for the simulated feed");
                continue;
            }
            any = r;
            if (showBalls()) {
                telemetry.addData(CAM[cam] + " BALLS", "%d seen", r.nBalls);
                for (int i = 0; i < Math.min(limit, r.nBalls); i++) {
                    double[] b = r.balls[i], rl = r.ballRel[i];
                    telemetry.addLine(String.format(Locale.US, "   ball %d: %s of the camera   (%.0f cm away)%s%s", i + 1, rel(rl[0], rl[1]), Math.hypot(rl[0], rl[1]) * 2.54,
                            r.priorValid ? "   field " + TeamFrame.pointText(b[4], b[5]) : "",
                            b[6] > 1 ? "   group of " + (int) b[6] : ""));
                }
            }
            if (showRobots()) {
                telemetry.addData(CAM[cam] + " ROBOTS", "%d seen   (the nearest edge on the floor is measured; the centre is that + half a robot)", r.nRobots);
                for (int i = 0; i < Math.min(limit, r.nRobots); i++) {
                    double[] b = r.robots[i], rl = r.robotRel[i];
                    String al = b[5] > 0 ? "RED plate" : b[5] < 0 ? "BLUE plate" : "plate colour unknown";
                    telemetry.addLine(String.format(Locale.US, "   robot %d: centre %s of the camera   (%.0f cm away, %.0f cm wide, %s)%s", i + 1,
                            rel(rl[0], rl[1]), rl[2] * 2.54, b[4] * 2.54, al,
                            r.priorValid ? "   field " + TeamFrame.poseText(b[0], b[1], b[2]) : ""));
                }
                if (!r.priorValid) telemetry.addLine("   (no field position yet: the pose is unknown until an AprilTag fix)");
            }
            if (showTags()) tagTelemetry(cam, r);
            if (VisionConfig.GOAL && r.goalRan) {
                String why = r.goalReason >= 0 && r.goalReason < FastVision.GOAL_REASONS.length ? FastVision.GOAL_REASONS[r.goalReason] : "?";
                telemetry.addData(CAM[cam] + " GOAL", r.goalValid
                        ? String.format(Locale.US, "angle %.1f deg (fit %.2f, contrast %.2f, %d cells, %.0f %% visible, %.1f ms)", r.goalDeg, r.goalCost, r.goalContrast, (int) r.goalCells, 100 * r.goalVisible, r.goalUs / 1000.0)
                        : String.format(Locale.US, "no angle: %s (%d cells, %.1f ms)", why, (int) r.goalCells, r.goalUs / 1000.0));
                telemetry.addLine(String.format(Locale.US, "      goal filter: angle %.1f, rate %.0f deg/s, side %+d, TIPs %d", r.goalFiltDeg, r.goalRateDps, r.goalSide, r.goalTips));
            }
            if (VisionConfig.EXTRA_TELEMETRY) {
                telemetry.addLine(String.format(Locale.US, "   time ms: total %.1f | balls %.1f robots %.1f tags %.1f (whole-picture search %.1f) | cells read %.0f of %.0f",
                        r.totalUs / 1000, r.ballsUs / 1000, r.robotsUs / 1000, r.tagsUs / 1000, r.globalSearchUs / 1000, r.activeCells, r.gridCells));
                StringBuilder p = new StringBuilder("   profile us:");
                for (int k = 0; k < 24; k++) if (k != 18 && k != 19 && k != 20 && k != 21 && k != 22 && r.prof[k] >= 20) p.append(String.format(Locale.US, " %s %.0f,", FastVision.PROF_NAMES[k], r.prof[k]));
                telemetry.addLine(p.toString());
                telemetry.addLine(String.format(Locale.US, "   frames dropped %d   bad size %d   errors %d (last %d)   latency %.0f ms   camera: %s   (%s)",
                        st.dropped, st.badSize, st.errors, st.lastError, st.latencyMs, VisionConfig.FEED == 0 ? live.status[cam] : "sim",
                        VisionConfig.EXPOSURE_AUTO ? "auto exposure" : "manual exposure"));
            }
        }
        if (showTags() && any != null) {
            telemetry.addLine("=============== ROBOT POSITION ===============");
            telemetry.addLine("best estimate (field): " + TeamFrame.poseText(any.estX, any.estY, any.estTh)
                    + (any.estValid ? "" : "   (NOT VALID YET: no tag fix)") + String.format(Locale.US, "   tag fixes so far %.0f", any.fixes));
            if (usePrior()) telemetry.addLine("odometry alone: " + TeamFrame.poseText(pose[0], pose[1], pose[2]));
            telemetry.addLine("timestamped RESET (Competition TeleOp, left stick up): " + visionReset.gateText(any, System.nanoTime())
                    + (any.frameFromCamera ? "" : "   [frame time estimated: no camera capture time]"));
        }
        if (VisionConfig.EXTRA_TELEMETRY) {
            telemetry.addLine(String.format(Locale.US, "workers busy %.0f %%   hint: D-pad up/down mode, left/right cores, bumpers cameras, A extra, B feed, X sample ball colour, Y reset pose, BACK save images",
                    runner.utilisation() * 100));
        }
        telemetry.update();
    }

    private void tagTelemetry(int cam, FastVision.Result r) {
        String how = r.tagMethod == 2 ? "SEARCHED in the whole picture" : r.tagMethod == 1 ? "PREDICTED from the pose" : "no tag found";
        telemetry.addData(CAM[cam] + " APRILTAGS", "%d read   (%s;  %d blobs examined, %d looked like tags)", r.nTags, how, r.blobs, r.nCands);
        for (int i = 0; i < r.nTags; i++) {
            double[] t = r.tags[i], tp = r.tagPose[i];
            String alone = tp[4] != 0 ? "alone it puts the robot at " + TeamFrame.poseText(tp[0], tp[1], tp[2]) + String.format(Locale.US, ", %.1f px off", tp[3]) : "pose not computed";
            telemetry.addLine(String.format(Locale.US, "   tag %d  (bit errors %d)  %s  -  %s", (int) t[0], (int) t[1], t[2] != 0 ? "USED" : "NOT used (disagrees with the others)", alone));
        }
        if (r.poseValid) {
            telemetry.addLine("   >> FIELD POSITION from these tags: " + TeamFrame.poseText(r.poseX, r.poseY, r.poseTh)
                    + String.format(Locale.US, "   (%d tags, %.2f px rms)", r.poseTags, r.poseRmsPx));
            telemetry.addLine("      HIVE state seen: red " + ((r.tippedBits & 1) != 0 ? "TIPPED" : "start") + ", blue " + ((r.tippedBits & 2) != 0 ? "TIPPED" : "start"));
        } else if (r.nTags > 0) {
            telemetry.addLine("   tags were read but they do not agree on a position (or only one tag: ambiguous)");
        } else if (r.nCands > 0) {
            int dark = 0;
            for (int i = 0; i < r.nCands; i++) if (r.cands[i][0] == 1) dark++;
            telemetry.addLine("   " + dark + " square blobs looked like tags but no code was found in them (too small, blurred, glare, or not a tag)");
        }
    }

    // ------------------------------------------------------------------ Dashboard image + field view
    private static final int PURPLE = Color.argb(120, 190, 0, 220), BLUE = Color.argb(110, 60, 90, 255), YELLOW = Color.argb(170, 255, 230, 0), FLOOR = Color.argb(45, 0, 200, 0);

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
            if (r != null) drawOverlay(c, p, r, cam, ox, 0.5f);
            legend(c, p, ox, 470);
        }
        if (any) dash.sendImage(out);
        TelemetryPacket pk = new TelemetryPacket();
        com.acmerobotics.dashboard.canvas.Canvas f = pk.fieldOverlay();
        fieldView(f, pose, back, front);
        dash.sendTelemetryPacket(pk);
    }

    private void legend(Canvas c, Paint p, int ox, int y) {
        p.setStyle(Paint.Style.FILL);
        p.setTextSize(12);
        p.setColor(Color.argb(255, 215, 90, 245));
        c.drawText("PURPLE = not floor (robot)", ox + 6, y, p);
        p.setColor(Color.argb(255, 120, 150, 255));
        c.drawText("BLUE = HIVE", ox + 170, y, p);
        p.setColor(Color.YELLOW);
        c.drawText("YELLOW = ball", ox + 250, y, p);
        p.setColor(Color.GREEN);
        c.drawText("green quad = tag", ox + 340, y, p);
        p.setColor(Color.rgb(255, 200, 0));
        c.drawText("yellow quad = candidate", ox + 440, y, p);
        p.setTextSize(14);
        p.setStyle(Paint.Style.STROKE);
    }

    /** Draws the detections of one frame: `sc` = display pixels per source pixel (0.5 for the 640 x 480 view, 1.0 for a saved full-size picture). */
    private void drawOverlay(Canvas c, Paint p, FastVision.Result r, int cam, int ox, float sc) {
        if (VisionConfig.GOAL && r.goalRan && r.goalValid) {
            p.setColor(Color.CYAN);
            for (int k = 0; k < 2; k++) {
                for (int j = 0; j < 12; j++) {
                    int a = 24 * k + 2 * j, b = 24 * k + 2 * ((j + 1) % 12);
                    if (Double.isNaN(r.goalOutline[b])) b = 24 * k;
                    if (Double.isNaN(r.goalOutline[a]) || Double.isNaN(r.goalOutline[b])) break;
                    c.drawLine(ox + (float) r.goalOutline[a] * sc, (float) r.goalOutline[a + 1] * sc, ox + (float) r.goalOutline[b] * sc, (float) r.goalOutline[b + 1] * sc, p);
                }
            }
        }
        if (showRobots() && VisionConfig.SHOW_ROBOT_MASK) {
            double[] cells = runner.debugCells(cam, VisionConfig.SHOW_FLOOR_CELLS);
            if (cells.length > 1) {
                float half = (float) (cells[0] * sc * 0.5);
                p.setStyle(Paint.Style.FILL);
                for (int i = 1; i + 2 < cells.length; i += 3) {
                    int cls = (int) cells[i + 2];
                    p.setColor(cls == 2 ? PURPLE : cls == 3 ? BLUE : cls == 4 ? YELLOW : FLOOR);
                    float x = ox + (float) cells[i] * sc, y = (float) cells[i + 1] * sc;
                    c.drawRect(x - half, y - half, x + half, y + half, p);
                }
                p.setStyle(Paint.Style.STROKE);
            }
        }
        if (showBalls()) {
            p.setColor(Color.CYAN);
            for (int i = 0; i < r.nBalls; i++) {
                double[] b = r.balls[i], rl = r.ballRel[i];
                float x = ox + (float) b[0] * sc, y = (float) b[1] * sc;
                c.drawCircle(x, y, (float) Math.max(3, b[2] * sc) + 2, p);
                p.setStyle(Paint.Style.FILL);
                c.drawText(String.format(Locale.US, "F%.0f %s%.0f cm", rl[0] * 2.54, rl[1] >= 0 ? "L" : "R", Math.abs(rl[1]) * 2.54), x + 8, y - 8, p);
                p.setStyle(Paint.Style.STROKE);
            }
        }
        if (showRobots()) {
            int[][] e = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
            for (int i = 0; i < r.nRobots; i++) {
                double[] b = r.robots[i], rl = r.robotRel[i];
                p.setColor(b[5] > 0 ? Color.RED : b[5] < 0 ? Color.rgb(80, 130, 255) : Color.MAGENTA);
                for (int[] ed : e) {
                    double ax = b[7 + 2 * ed[0]], ay = b[8 + 2 * ed[0]], bx = b[7 + 2 * ed[1]], by = b[8 + 2 * ed[1]];
                    if (!Double.isNaN(ax) && !Double.isNaN(bx)) c.drawLine(ox + (float) ax * sc, (float) ay * sc, ox + (float) bx * sc, (float) by * sc, p);
                }
                double tx = b[7 + 8], ty = b[8 + 8];
                if (!Double.isNaN(tx)) {
                    p.setStyle(Paint.Style.FILL);
                    c.drawText(String.format(Locale.US, "robot F%.0f %s%.0f cm", rl[0] * 2.54, rl[1] >= 0 ? "L" : "R", Math.abs(rl[1]) * 2.54), ox + (float) tx * sc, (float) ty * sc - 6, p);
                    p.setStyle(Paint.Style.STROKE);
                }
            }
        }
        if (showTags() && VisionConfig.SHOW_TAG_DEBUG) {
            if (r.nCands > 0) {
                for (int i = 0; i < r.nCands; i++) {
                    double[] k = r.cands[i];
                    int st = (int) k[0];
                    p.setColor(st == 2 ? Color.GREEN : st == 3 ? Color.rgb(255, 128, 0) : Color.rgb(255, 200, 0));
                    for (int j = 0; j < 4; j++) {
                        int j2 = (j + 1) % 4;
                        c.drawLine(ox + (float) k[3 + 2 * j] * sc, (float) k[4 + 2 * j] * sc, ox + (float) k[3 + 2 * j2] * sc, (float) k[4 + 2 * j2] * sc, p);
                    }
                    p.setStyle(Paint.Style.FILL);
                    c.drawText(st == 1 ? "?" : "id " + (int) k[1] + " h" + (int) k[2] + (st == 3 ? " x" : ""), ox + (float) k[3] * sc + 4, (float) k[4] * sc - 4, p);
                    p.setStyle(Paint.Style.STROKE);
                }
            }
            if (r.tagMethod == 1) {
                for (int i = 0; i < r.nTags; i++) {
                    double[] t = r.tags[i];
                    p.setColor(t[2] != 0 ? Color.GREEN : Color.rgb(255, 150, 0));
                    for (int k = 0; k < 4; k++) {
                        int k2 = (k + 1) % 4;
                        c.drawLine(ox + (float) t[3 + 2 * k] * sc, (float) t[4 + 2 * k] * sc, ox + (float) t[3 + 2 * k2] * sc, (float) t[4 + 2 * k2] * sc, p);
                    }
                    p.setStyle(Paint.Style.FILL);
                    c.drawText("id " + (int) t[0] + " h" + (int) t[1], ox + (float) t[11] * sc + 8, (float) t[12] * sc - 8, p);
                    p.setStyle(Paint.Style.STROKE);
                }
            }
        }
    }

    private void fieldView(com.acmerobotics.dashboard.canvas.Canvas f, double[] pose, boolean back, boolean front) {
        // the picture is the Dashboard's own field canvas (inches, centre origin, drawn as seen from the audience: back wall up, blue to the
        // right); every NUMBER we show is the team frame in cm. Shapes below are in the vision's internal frame.
        // the field that exists, the truss and the tag positions (start state)
        double[] fb = fieldBounds();
        f.setStroke("#888888");
        f.strokePolygon(new double[]{fb[0], fb[1], fb[1], fb[0]}, new double[]{fb[2], fb[2], fb[3], fb[3]});
        f.setStroke("#335577");
        f.strokePolygon(new double[]{-24.7, 24.7, 24.7, -24.7}, new double[]{-19.5, -19.5, 19.5, 19.5});
        f.setFill("#2255aa");
        double[][] clusters = {{-12.74, -12.89}, {-12.74, 11.39}, {12.76, -11.39}, {12.76, 12.89}};
        double[] dx = {-6.45, -2.15, 2.15, 6.45};
        for (double[] cl : clusters) for (double d : dx) f.fillRect(cl[0] + d - 1.0, cl[1] - 0.6, 2.0, 1.2);
        if (usePrior()) {
            f.setStroke("#ffaa00");
            box(f, pose[0], pose[1], pose[2], 8.95, 6.55);
        }
        for (int cam = 0; cam < 2; cam++) {
            if ((cam == 0 && !back) || (cam == 1 && !front)) continue;
            FastVision.Result r = runner.latest(cam);
            if (r == null) continue;
            if (showBalls() && r.priorValid) {
                f.setFill("#00ffff");
                for (int i = 0; i < r.nBalls; i++) f.fillCircle(r.balls[i][4], r.balls[i][5], 1.5);
            }
            if (showRobots() && r.priorValid) {
                for (int i = 0; i < r.nRobots; i++) {
                    double[] b = r.robots[i];
                    f.setStroke(b[5] > 0 ? "#ff4444" : b[5] < 0 ? "#5588ff" : "#ff00ff");
                    box(f, b[0], b[1], b[2], 9, 9);
                }
            }
            if (showTags()) {
                if (r.poseValid) {
                    f.setStroke(cam == 0 ? "#00cc88" : "#66ff66");
                    box(f, r.poseX, r.poseY, r.poseTh, 8.95, 6.55);
                }
                if (r.estValid) {
                    f.setStroke("#44ff44");
                    box(f, r.estX, r.estY, r.estTh, 8.95, 6.55);
                }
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

    // ------------------------------------------------------------------ saved images (BACK button)
    private void pollSaved(double[] pose) {
        for (int cam = 0; cam < 2; cam++) {
            if (!savePending[cam]) continue;
            FastVisionRunner.Saved s = runner.takeSaved(cam);
            if (s == null) continue;
            savePending[cam] = false;
            final int fcam = cam;
            final String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            final String label = VisionConfig.LIGHTING_LABEL.replaceAll("[^A-Za-z0-9_-]", "");
            final double[] cells = runner.debugCells(cam, VisionConfig.SHOW_FLOOR_CELLS);
            final String note = shotNote(cam, s.result, pose);
            saver.submit(() -> writeShot(fcam, s, stamp, label, cells, note));
        }
    }

    private String shotNote(int cam, FastVision.Result r, double[] pose) {
        FastVisionRunner.CamStats st = runner.stats[cam];
        StringBuilder sb = new StringBuilder();
        sb.append("camera ").append(CAM[cam]).append("  lighting label: ").append(VisionConfig.LIGHTING_LABEL).append('\n');
        sb.append("time ").append(new Date()).append("   mode ").append(MODES[VisionConfig.MODE]).append("   feed ").append(VisionConfig.FEED == 0 ? "real" : "sim").append('\n');
        sb.append(String.format(Locale.US, "frame %dx%d, mean brightness %.0f/255\n", st.frameCols, st.frameRows, st.meanLuma));
        sb.append(VisionConfig.EXPOSURE_AUTO ? "exposure AUTO" : String.format(Locale.US, "exposure MANUAL %.0f ms, gain %.0f", VisionConfig.EXPOSURE_MS, VisionConfig.GAIN)).append("   ")
                .append(live.readback[cam]).append("   ").append(live.ranges[cam]).append('\n');
        sb.append(String.format(Locale.US, "ball colour H %d-%d, S>=%d, V>=%d; robot floor tolerance %d\n", VisionConfig.BALL_H_LOW, VisionConfig.BALL_H_HIGH,
                VisionConfig.BALL_S_MIN, VisionConfig.BALL_V_MIN, VisionConfig.ROBOT_FLOOR_TOLERANCE));
        double[] fb = fieldBounds();
        sb.append("all positions: team frame, cm, (0, 0) = the red audience-left corner, +X to the back wall, +Y toward blue\n");
        sb.append(String.format(Locale.US, "field %s %s; pose source %s; odometry pose %s\n",
                VisionConfig.PARTIAL_FIELD ? "PARTIAL" : "FULL", fieldText(fb), usePrior() ? "odometry+tags" : "tags only", TeamFrame.poseText(pose[0], pose[1], pose[2])));
        if (r != null) {
            sb.append(String.format(Locale.US, "processing %.1f ms; pose prior valid %s\n", r.totalUs / 1000, r.priorValid));
            for (int i = 0; i < r.nBalls; i++) sb.append(String.format(Locale.US, "ball %d: forward %.0f cm, left %.0f cm (field %s)\n", i + 1, r.ballRel[i][0] * 2.54, r.ballRel[i][1] * 2.54, TeamFrame.pointText(r.balls[i][4], r.balls[i][5])));
            for (int i = 0; i < r.nRobots; i++) sb.append(String.format(Locale.US, "robot %d: forward %.0f cm, left %.0f cm, width %.0f cm, plate %s\n", i + 1, r.robotRel[i][0] * 2.54, r.robotRel[i][1] * 2.54, r.robots[i][4] * 2.54, r.robots[i][5] > 0 ? "red" : r.robots[i][5] < 0 ? "blue" : "?"));
            sb.append(String.format(Locale.US, "tags: %d read (%s), %d blobs examined, %d candidates\n", r.nTags, r.tagMethod == 2 ? "searched" : r.tagMethod == 1 ? "predicted" : "none", r.blobs, r.nCands));
            for (int i = 0; i < r.nTags; i++) sb.append(String.format(Locale.US, "  tag %d ham %d %s alone-pose %s %.1f px\n", (int) r.tags[i][0], (int) r.tags[i][1], r.tags[i][2] != 0 ? "used" : "not used",
                    TeamFrame.poseText(r.tagPose[i][0], r.tagPose[i][1], r.tagPose[i][2]), r.tagPose[i][3]));
            if (r.poseValid) sb.append(String.format(Locale.US, "robot field pose from tags: %s, %d tags, %.2f px rms\n", TeamFrame.poseText(r.poseX, r.poseY, r.poseTh), r.poseTags, r.poseRmsPx));
        }
        return sb.toString();
    }

    /** Background thread: raw PNG, the picture with the detections drawn, and the note. */
    private void writeShot(int cam, FastVisionRunner.Saved s, String stamp, String label, double[] cells, String note) {
        try {
            new File(SHOTS_DIR).mkdirs();
            String base = SHOTS_DIR + stamp + "_" + CAM[cam] + "_" + label;
            Mat bgr = new Mat();
            Imgproc.cvtColor(s.frame, bgr, s.frame.channels() == 4 ? Imgproc.COLOR_RGBA2BGR : Imgproc.COLOR_RGB2BGR);
            Imgcodecs.imwrite(base + "_raw.png", bgr);
            bgr.release();
            Bitmap bmp = Bitmap.createBitmap(s.frame.cols(), s.frame.rows(), Bitmap.Config.ARGB_8888);
            Mat rgba = new Mat();
            if (s.frame.channels() == 3) Imgproc.cvtColor(s.frame, rgba, Imgproc.COLOR_RGB2RGBA); else s.frame.copyTo(rgba);
            Utils.matToBitmap(rgba, bmp);
            rgba.release();
            Canvas c = new Canvas(bmp);
            Paint p = new Paint();
            p.setAntiAlias(true);
            p.setStyle(Paint.Style.STROKE);
            p.setStrokeWidth(3);
            p.setTextSize(24);
            drawOverlayFromCells(c, p, s.result, cells);
            try (FileOutputStream o = new FileOutputStream(base + "_overlay.jpg")) {
                bmp.compress(Bitmap.CompressFormat.JPEG, 92, o);
            }
            bmp.recycle();
            try (PrintWriter w = new PrintWriter(new FileOutputStream(base + "_note.txt"))) {
                w.print(note);
            }
            s.frame.release();
            message = "saved " + base + "_raw.png / _overlay.jpg / _note.txt  (adb pull /sdcard/FIRST/vision_shots)";
        } catch (Exception e) {
            message = "SAVE FAILED: " + e;
        }
    }

    /** Same drawing at full size, from the cells taken when the button was pressed (the live debug cells may be a frame later). */
    private void drawOverlayFromCells(Canvas c, Paint p, FastVision.Result r, double[] cells) {
        if (r == null) return;
        if (cells.length > 1 && showRobots() && VisionConfig.SHOW_ROBOT_MASK) {
            float half = (float) (cells[0] * 0.5);
            p.setStyle(Paint.Style.FILL);
            for (int i = 1; i + 2 < cells.length; i += 3) {
                int cls = (int) cells[i + 2];
                p.setColor(cls == 2 ? PURPLE : cls == 3 ? BLUE : cls == 4 ? YELLOW : FLOOR);
                c.drawRect((float) cells[i] - half, (float) cells[i + 1] - half, (float) cells[i] + half, (float) cells[i + 1] + half, p);
            }
            p.setStyle(Paint.Style.STROKE);
        }
        // detections without the mask (it was drawn above): reuse drawOverlay with a dummy camera index and an empty mask
        boolean mask = VisionConfig.SHOW_ROBOT_MASK;
        VisionConfig.SHOW_ROBOT_MASK = false;
        try {
            drawOverlay(c, p, r, 0, 0, 1.0f);
        } finally {
            VisionConfig.SHOW_ROBOT_MASK = mask;
        }
    }
}

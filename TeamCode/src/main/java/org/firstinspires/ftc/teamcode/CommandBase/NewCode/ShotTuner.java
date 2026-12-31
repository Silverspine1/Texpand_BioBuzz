package org.firstinspires.ftc.teamcode.CommandBase.NewCode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Intake.intakeHardware_doubleBot;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.ReducedShotController;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.ShotCampaign;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.ShotCsv;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.ShotFrame;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.ShotHold;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.ShooterController.TurretDebugMode;
import org.firstinspires.ftc.teamcode.CommandBase.OpModeEX;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * SHOT TUNER - runs the REDUCED shot controller on the real robot, holds the feed until the fire gate says FIRE, and
 * logs every shot as one line of the field-tune CSV (docs/SHOT_CONTROL_README.md in the sim repo: pull the file, run
 * {@code python -m ftc_optimizer.under_shooter.field_tune fit}). Works from the two gamepads alone; everything also
 * shows on the FTC Dashboard (Configuration > ShotControlTuning, plus a telemetry copy).
 *
 * <p>Starts with the reduced controller ON, targeting ON and MOVEMENT PROTECTION ON. Power the robot with the turret
 * pointing straight forward (the encoder zeroes at INIT) and put the model files on the hub first
 * ({@code ReducedShotModel}). HARDWARE / OpMode glue is compile-checked only; the pure parts are in
 * {@code ShotHold}, {@code ShotCsv}, {@code ShotCampaign}, {@code FireGate} (tools/shot_java_parity/ShotTunerTest.java).
 *
 * <pre>
 * gamepad1 (driver)
 *   right stick / triggers   drive and turn (as Test_tele)       right bumper   intake
 *   LEFT BUMPER              FEED / FIRE. With protection ON it is HELD until the gate says FIRE (or the window of
 *                            ShotControlTuning.gateWindowS runs out and the solve is feasible). One press = one shot row.
 *   B                        MOVEMENT PROTECTION ON / OFF (the settle gate); also the tick box gateProtect on the Dashboard
 *   A (hold)                 manual OVERRIDE: feed now, whatever the gate says
 *   Y / X                    campaign: skip this step / go back one step
 *   D-pad up                 targeting on / off          right stick button   set the start pose (ShooterTuning)
 * gamepad2 (operator): label the shot you just took
 *   A HIT   B SHORT   X LONG   LEFT BUMPER LEFT   RIGHT BUMPER RIGHT   (the row is written when you label it)
 * gamepad1 DISTANCE TUNING (up to 5 points, saved to tune_points_*.csv; the D-pad is for this, no goal trim any more):
 *   LEFT STICK BUTTON  capture the distance and start   D-pad up/dn  hood +-0.25 deg   right/left  rpm +-25   (LEFT TRIGGER = coarse)
 *   Y  SAVE the point   BACK  cancel   X  delete the last saved point (not while tuning)
 *   RIGHT STICK BUTTON       goal side: AUTO (the cell on the robot's side of the hive) -> audience cell -> FAR cell -> AUTO
 *                            (ShotControlTuning.goalSideAuto / goalForceFarCell; also in INIT; START saves it)
 *   START                    save ShotControlTuning to /sdcard/FIRST/settings/shot_control.properties
 *   left stick button        reload the built-in model
 * </pre>
 */
@Config
@TeleOp(name = "Shot Tuner", group = "Tuning")
public class ShotTuner extends OpModeEX {

    /** Folder of the shot logs on the Control Hub (adb pull /sdcard/FIRST/shot_logs). */
    public static String LOG_DIR = "/sdcard/FIRST/shot_logs";
    /** Walk the 4-stand campaign (docs/UNDER_SHOOTER_TUNING.md section 6); false = free shooting, no position ids. */
    public static boolean CAMPAIGN_ON = false;

    private final ShotHold hold = new ShotHold();
    private final ShotCampaign campaign = new ShotCampaign();
    private Telemetry dash;

    private ShotCsv.Shot pending;
    private int shotCount = 0;
    private int lastLabel = ShotCsv.NONE;
    private String status = "";
    private String logPath = "";
    private FileWriter logWriter;
    private String logStatus = "log not opened";
    private boolean overrideNow;
    private boolean flyTest = false, flyTestPrevTargeting = false;
    private boolean initAllianceLatch = false, initSideLatch = false;
    private final ShotFrame sideFrame = new ShotFrame();

    /** Which cell the next solve will aim at, from the CURRENT odometry pose (the solve has not run yet in INIT). */
    private String goalSideLine(ReducedShotController r, boolean live) {
        String cell;
        if (live) {
            cell = r.goalFarCell ? "FAR / scoring-side cell" : "audience-side cell";
        } else if (ShotControlTuning.goalSideAuto) {
            sideFrame.toTeam(false, odometry.X(), odometry.Y(), odometry.Heading(), 0, 0, 0, 0, 0);
            double mid = 0.5 * ShotFrame.W_IN;
            cell = sideFrame.x > mid + ShotControlTuning.goalSideHysteresisIn ? "FAR / scoring-side cell"
                    : sideFrame.x < mid - ShotControlTuning.goalSideHysteresisIn ? "audience-side cell" : "on the hive line (keeps the last cell)";
        } else {
            cell = ShotControlTuning.goalForceFarCell ? "FAR / scoring-side cell" : "audience-side cell";
        }
        return "aiming at the " + cell + "   [" + ShotControlTuning.goalSideMode() + "; gamepad2 RIGHT STICK BUTTON cycles it]";
    }

    /** INIT loop: keeps odometry running so the start pose is written and shown BEFORE you press PLAY (nothing else runs). */
    @Override
    public void init_loop() {
        odometry.execute();
        telemetry.addLine("=== SHOT TUNER: INIT (not started) ===");
        telemetry.addLine("Check the pose below equals your start pose, the model is loaded, then press PLAY.");
        if (gamepad2.right_bumper && !initAllianceLatch) ShotControlTuning.blueAlliance = !ShotControlTuning.blueAlliance;
        initAllianceLatch = gamepad2.right_bumper;
        if (gamepad2.right_stick_button && !initSideLatch) ShotControlTuning.cycleGoalSide();
        initSideLatch = gamepad2.right_stick_button;
        put("GOAL SIDE", goalSideLine(shooterController.reduced, false));
        put("ALLIANCE", (ShotControlTuning.blueAlliance ? "BLUE" : "RED") + "  (picks the close goal cell and the field-centric drive direction; gamepad2 RIGHT BUMPER switches it here in INIT)");
        put("pose", f("X %.1f  Y %.1f cm   heading %.1f deg   pinpoint %s%s", odometry.X(), odometry.Y(), odometry.Heading(),
                odometry.pinpointStatus(), odometry.isPosePending() ? "   !!! start pose NOT written yet" : ""));
        put("assigned start pose", f("%.1f, %.1f cm @ %.1f deg  (ShooterTuning startXcm / startYcm / startHeadingDeg)",
                ShooterTuning.startXcm, ShooterTuning.startYcm, ShooterTuning.startHeadingDeg));
        put("model", shooterController.reducedStatus);
        put("SETTINGS", ShotControlTuning.settingsLine());
        put("battery", f("%.2f V", shooterController.batteryVolts));
        put("log", logStatus);
        ShotDebug.goalBlock(shooterController, this::put);
        dash.update();
    }

    @Override
    public void initEX() {
        dash = FtcDashboard.getInstance().getTelemetry();
        ShotControlTuning.gateProtect = true;      // protection always starts ON
        if (!shooterController.reduced.hasModel()) shooterController.loadReducedModel();
        shooterController.targeting = true;
        shooterController.turretDebugMode = TurretDebugMode.OFF;
        if (AutoHandoff.available()) ShotControlTuning.blueAlliance = AutoHandoff.startPoseIsBlue();   // starts from the start pose, not the auto's
        odometry.setPose(ShooterTuning.startXcm, ShooterTuning.startYcm, ShooterTuning.startHeadingDeg);
        openLog();
        say("Shot Tuner ready. " + shooterController.reducedStatus);
    }

    @Override
    public void loopEX() {
        final ReducedShotController r = shooterController.reduced;
        final double now = shooterController.reducedSeconds();
        IntakeHardware.shooterRPM = shooterController.RPM;


        // ---- flywheel scale / direction test: gamepad2 RIGHT TRIGGER = that much power, targeting off while held ----
        double trig = gamepad2.right_trigger;
        if (trig > 0.05) {
            if (!flyTest) {
                flyTest = true;
                flyTestPrevTargeting = shooterController.targeting;
            }
            shooterController.targeting = false;
            shooterController.manualFlywheelPower = trig;
        } else if (flyTest) {
            flyTest = false;
            shooterController.manualFlywheelPower = 0.0;
            shooterController.targeting = flyTestPrevTargeting;
        }

        // ---- driver ----
        // stick UP = away from the driver across the field (field-centric, always on)
        driveBase.driveFieldCentric(-gamepad1.right_stick_y, gamepad1.right_stick_x, (gamepad1.left_trigger/2 - gamepad1.right_trigger/2),
                odometry.Heading(), ShotControlTuning.blueAlliance, ShotControlTuning.fieldDriveOffsetDeg);
        IntakeHardware.Vertical = driveBase.vertical;
        if (!lastGamepad1.right_stick_button && currentGamepad1.right_stick_button) {
            odometry.setPose(ShooterTuning.startXcm, ShooterTuning.startYcm, ShooterTuning.startHeadingDeg);
            status = "pose set";
        }
        if (CAMPAIGN_ON) {
            if (!lastGamepad1.y && currentGamepad1.y) campaign.skip();
            if (!lastGamepad1.x && currentGamepad1.x) campaign.back();
        }
        boolean slip = CAMPAIGN_ON && campaign.isSlip();
        shooterController.forceRpm = slip ? ShotCampaign.SLIP_RPM : 0.0;
        shooterController.forceHoodDeg = slip ? ShotCampaign.SLIP_HOOD_DEG : Double.NaN;

        // ---- feed: the gate's decision held against the driver's trigger ----
        boolean applicable = ShotControlTuning.gateHoldsFire && shooterController.reducedActive && r.hasModel();
        boolean feed = hold.update(now, gamepad1.left_bumper, overrideNow, applicable, r.gateState);
        if (hold.consumeRequestOpened()) shooterController.requestReducedShot();
        if (feed) {
            IntakeHardware.State = intakeHardware_doubleBot.intakeState.transfering;
        } else if (gamepad1.right_bumper) {
            IntakeHardware.State = intakeHardware_doubleBot.intakeState.intaking;
        } else {
            IntakeHardware.State = intakeHardware_doubleBot.intakeState.off;
        }
        if (hold.feedStarted) onShotStarted(r);

        // ---- operator: label, trims, files ----
        if (!lastGamepad2.a && currentGamepad2.a) label(ShotCsv.HIT);
        if (!lastGamepad2.b && currentGamepad2.b) label(ShotCsv.SHORT);
        if (!lastGamepad2.x && currentGamepad2.x) label(ShotCsv.LONG);
        if (!lastGamepad2.left_bumper && currentGamepad2.left_bumper) label(ShotCsv.LEFT);
        if (!lastGamepad2.right_bumper && currentGamepad2.right_bumper) label(ShotCsv.RIGHT);
        tuneButtons(r);
        if (!lastGamepad2.left_stick_button && currentGamepad2.left_stick_button) {
            shooterController.loadReducedModel();
            status = "reloaded: " + shooterController.reducedStatus;
        }
        if (!lastGamepad2.right_stick_button && currentGamepad2.right_stick_button) {
            status = "goal side: " + ShotControlTuning.cycleGoalSide() + "  (gamepad2 START saves)";
        }
        if (!lastGamepad1.start && currentGamepad1.start) status = ShotControlTuning.saveAll();
        if (!lastGamepad1.b && currentGamepad1.b) {
            IntakeHardware.Flower = true;
        }

        if (!lastGamepad1.a && currentGamepad1.a) {
            IntakeHardware.Flower = false;
        }


        telemetryBlock(r, now, applicable);
        dash.update();
    }

    @Override
    public void stop() {
        if (pending != null) writePending();           // an unlabelled last shot is still a row
        shooterController.forceRpm = 0.0;
        shooterController.forceHoodDeg = Double.NaN;
        closeLog();
        super.stop();
    }

    // ------------------------------------------------------------------ shots and the log

    private void onShotStarted(ReducedShotController r) {
        if (pending != null) writePending();            // the previous shot was never labelled
        shooterController.notifyReducedShot();
        ShotCsv.Shot s = new ShotCsv.Shot();
        shotCount++;
        s.shotId = "tune-" + shotCount;
        s.positionId = CAMPAIGN_ON ? campaign.positionId() : "";
        s.rpmCmd = shooterController.forceRpm > 0.0 ? shooterController.forceRpm : r.rpmCmd;
        s.hoodDeg = Double.isNaN(shooterController.forceHoodDeg) ? r.hoodDeg : shooterController.forceHoodDeg;
        s.rangeIn = r.result.d;                         // turret axis -> aim point (field_tune subtracts the 4 in wheel offset)
        s.rpmActual = shooterController.RPM;
        s.batteryV = shooterController.batteryVolts > 0.0 ? shooterController.batteryVolts : Double.NaN;
        s.timeS = getRuntime();
        s.alliance = ShotControlTuning.blueAlliance ? "blue" : "red";
        s.xIn = r.teamX;
        s.yIn = r.teamY;
        s.headingDeg = r.teamHeading;
        s.vxIps = r.teamVx;
        s.vyIps = r.teamVy;
        s.omegaDps = odometry.getHeadingVelocityDeg();
        s.turretCmd = r.turretJavaDeg;
        s.turretDeg = shooterController.getTurretAimDeg();
        s.turretRateDps = shooterController.encoder.getVelocity();
        s.pClaim = r.feasible ? r.pMake : 0.0;
        s.gateState = ReducedShotController.GATE_TEXT[r.gateState];
        s.override = hold.state == ShotHold.OVERRIDE;
        // rpm in the row is the REAL wheel rpm; the model rpm = rpm / rpmScale (field_tune needs that)
        s.note = f("rpmScale=%.3f angleOffsetDeg=%.2f goalcell=%s%s velComp=%.2f accelComp=%.2f", ShotControlTuning.rpmScale,
                ShotControlTuning.angleOffsetDeg, r.goalFarCell ? "far" : "audience", ShotControlTuning.goalSideAuto ? "(auto)" : "(fixed)",
                ShotControlTuning.velocityCompScale, ShotControlTuning.accelCompScale);
        s.note += tuning ? f(" TUNING captured=%.1fin hood=%.3f rpm=%.0f servo=%.4f", tuneRange, tuneHood, tuneRpm, shooterController.hoodServoPos)
                : f(" notTuning hoodServo=%.4f", shooterController.hoodServoPos);
        s.protect = ShotControlTuning.gateProtect;
        s.estRelDeg = r.gateEstRelDeg;
        s.hoodCmd = r.hoodDeg;
        s.burstIndex = r.shotIndex;
        pending = s;
        status = "shot " + shotCount + " taken: label it (gamepad2 A HIT / B SHORT / X LONG / LB LEFT / RB RIGHT)";
    }

    private void label(int label) {
        if (pending == null) {
            status = "nothing to label yet (fire a shot first)";
            return;
        }
        pending.label = label;
        lastLabel = label;
        if (tuning) tuneLabel = label;
        writePending();
        if (CAMPAIGN_ON) campaign.shotLabelled();
        status = "shot " + shotCount + " = " + ShotCsv.LABEL[label];
    }

    private void writePending() {
        ShotCsv.Shot s = pending;
        pending = null;
        if (logWriter == null) {
            logStatus = "NOT LOGGED (no file): " + ShotCsv.line(s);
            return;
        }
        try {
            logWriter.write(ShotCsv.line(s));
            logWriter.write("\n");
            logWriter.flush();
            logStatus = "logged " + s.shotId + " to " + logPath;
        } catch (IOException e) {
            logStatus = "LOG WRITE FAILED: " + e.getMessage();
        }
    }

    private void openLog() {
        try {
            File dir = new File(LOG_DIR);
            if (!dir.exists() && !dir.mkdirs()) throw new IOException("cannot create " + dir);
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            File f = new File(dir, "shot_tune_" + stamp + ".csv");
            logWriter = new FileWriter(f, false);
            logWriter.write(ShotCsv.HEADER + "\n");
            logWriter.flush();
            logPath = f.getPath();
            logStatus = "logging to " + logPath;
        } catch (IOException e) {
            logWriter = null;
            logStatus = "LOG NOT OPENED: " + e.getMessage();
        }
    }

    private void closeLog() {
        try {
            if (logWriter != null) logWriter.close();
        } catch (IOException ignored) {
        }
        logWriter = null;
    }

    // ------------------------------------------------------------------ telemetry (driver station + dashboard)

    private void say(String text) {
        telemetry.addLine(text);
        dash.addLine(text);
    }

    private void put(String caption, String value) {
        telemetry.addData(caption, value);
        dash.addData(caption, value);
    }

    private static String f(String fmt, Object... a) {
        return String.format(Locale.US, fmt, a);
    }

    private void telemetryBlock(ReducedShotController r, double now, boolean applicable) {
        String feedText = hold.state == ShotHold.HOLDING
                ? f("HELD %.2f s: gate says %s", hold.heldBackS(now), ReducedShotController.GATE_TEXT[r.gateState])
                : ShotHold.TEXT[hold.state] + (applicable ? "" : "  [gate not holding: controller off / no model / gateHoldsFire off]");
        ShotDebug.compact(odometry, shooterController, feedText, status, this::put);
        put("shots / last label", shotCount + " / " + ShotCsv.LABEL[lastLabel]
                + (pending != null ? "   (shot " + shotCount + " WAITING FOR A LABEL)" : "   (label: A hit, B short, X long, LB left, RB right)"));
        put("drive", "FIELD-CENTRIC");
        put("GOAL SIDE", goalSideLine(r, true));
        if (flyTest) say(">>> FLYWHEEL TEST: gamepad2 right trigger held = manual power, targeting OFF. Read the rpm, then release. <<<");
        if (CAMPAIGN_ON) {
            put("CAMPAIGN", campaign.instruction());
        }
        put("log", logStatus);
        put("TUNE POINTS", tuneLine(r));
        ShotDebug.goalBlock(shooterController, this::put);
    }

    // ------------------------------------------------------------------ distance tuning (real-world map for the ballistics)

    /**
     * Up to five (distance, hood, rpm) points that WORK on the real robot, saved to {@code tune_points_<time>.csv} next to the shot
     * logs, to be fitted against the ballistics model. gamepad1: LEFT STICK BUTTON = capture the distance to the goal and start tuning
     * (hood and wheel start at the solver's values and are held there); D-pad up / down = hood +- 0.25 deg, right / left = rpm +- 25
     * (LEFT TRIGGER held = coarse: 1 deg / 100 rpm); fire and label shots as usual; Y = SAVE the point; BACK = cancel;
     * X = delete the last saved point.
     */
    private static final int MAX_TUNE_POINTS = 5;
    private static final String TUNE_HEADER = "point,range_in,range_at_save_in,hood_deg,hood_servo,rpm_real,rpm_model,rpm_actual,rpm_scale,"
            + "battery_v,x_in,y_in,heading_deg,alliance,goal_cell,aim_x_in,aim_y_in,goal_inset_cm,goal_trim_x_cm,goal_trim_y_cm,"
            + "solver_hood_deg,solver_rpm_real,shots_taken,last_label,time_s";
    private final java.util.ArrayList<String> tuneRows = new java.util.ArrayList<>();
    private boolean tuning;
    private double tuneRange, tuneHood, tuneRpm, tuneSolverHood, tuneSolverRpm;
    private int tuneShots0, tuneLabel = ShotCsv.NONE;
    private String tunePath = "", tuneStatus = "press gamepad1 LEFT STICK BUTTON at a distance to start";
    private String tuneStamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());

    private void tuneButtons(ReducedShotController r) {
        final com.qualcomm.robotcore.hardware.Gamepad c = currentGamepad1, l = lastGamepad1;
        if (!l.left_stick_button && c.left_stick_button) {
            if (!r.hasModel() || !shooterController.reducedActive || !(r.result.d > 0.0)) {
                tuneStatus = "cannot capture: targeting / model not running";
            } else {
                tuning = true;
                tuneRange = r.result.d;
                tuneSolverHood = r.hoodDeg;
                tuneSolverRpm = r.rpmCmd;
                tuneHood = tuneSolverHood;
                tuneRpm = tuneSolverRpm;
                tuneShots0 = shotCount;
                tuneLabel = ShotCsv.NONE;
                tuneStatus = f("captured %.1f in: adjust hood / rpm, shoot, then Y saves", tuneRange);
            }
        }
        if (tuning) {
            final boolean coarse = c.left_trigger > 0.5;
            if (c.dpad_up && !l.dpad_up) tuneHood += coarse ? 1.0 : 0.25;
            if (c.dpad_down && !l.dpad_down) tuneHood -= coarse ? 1.0 : 0.25;
            if (c.dpad_right && !l.dpad_right) tuneRpm += coarse ? 100.0 : 25.0;
            if (c.dpad_left && !l.dpad_left) tuneRpm -= coarse ? 100.0 : 25.0;
            tuneHood = Math.max(ShotControlTuning.hoodMinDeg, Math.min(ShotControlTuning.hoodMaxDeg, tuneHood));
            double rpmTop = r.rpmMaxEff > 0.0 ? r.rpmMaxEff : 6000.0;
            tuneRpm = Math.max(500.0, Math.min(rpmTop, tuneRpm));
            shooterController.forceRpm = tuneRpm;
            shooterController.forceHoodDeg = tuneHood;
            if (!l.back && c.back) {
                tuning = false;
                tuneStatus = "tuning cancelled (nothing saved)";
            } else if (!l.y && c.y) {
                saveTunePoint(r);
            }
        } else if (!l.x && c.x && !CAMPAIGN_ON && !tuneRows.isEmpty()) {
            tuneRows.remove(tuneRows.size() - 1);
            writeTunePoints();
            tuneStatus = "deleted the last point; " + tuneRows.size() + " saved";
        }
    }

    private void saveTunePoint(ReducedShotController r) {
        if (tuneRows.size() >= MAX_TUNE_POINTS) {
            tuneStatus = "already " + MAX_TUNE_POINTS + " points: delete one first (X, while not tuning)";
            return;
        }
        int idx = tuneRows.size() + 1;
        double rpmModel = tuneRpm / (ShotControlTuning.rpmScale > 0.05 ? ShotControlTuning.rpmScale : 1.0);
        String row = f("%d,%.2f,%.2f,%.3f,%.4f,%.0f,%.1f,%.0f,%.3f,%.2f,%.2f,%.2f,%.1f,%s,%s,%.2f,%.2f,%.1f,%.1f,%.1f,%.3f,%.0f,%d,%s,%.1f",
                idx, tuneRange, r.result.d, tuneHood, shooterController.hoodServoPos, tuneRpm, rpmModel, shooterController.RPM,
                ShotControlTuning.rpmScale, shooterController.batteryVolts, r.teamX, r.teamY, r.teamHeading,
                ShotControlTuning.blueAlliance ? "blue" : "red", r.goalFarCell ? "far" : "audience",
                r.goalXcm / ShotFrame.CM_PER_IN, r.goalYcm / ShotFrame.CM_PER_IN, ShotControlTuning.goalInsetCm,
                ShotControlTuning.goalTrimXcm, ShotControlTuning.goalTrimYcm, tuneSolverHood, tuneSolverRpm,
                shotCount - tuneShots0, ShotCsv.LABEL[tuneLabel], getRuntime());
        tuneRows.add(row);
        boolean ok = writeTunePoints();
        tuning = false;
        tuneStatus = f("point %d saved (%.1f in, hood %.2f, rpm %.0f)%s", idx, tuneRange, tuneHood, tuneRpm, ok ? "" : "  !!! FILE WRITE FAILED")
                + (Math.abs(r.result.d - tuneRange) > 2.0 ? "  WARNING: the robot moved " + f("%.1f", r.result.d - tuneRange) + " in since capture" : "");
    }

    /** Rewrites the whole file (at most five rows) so a crash never leaves half a point. */
    private boolean writeTunePoints() {
        try {
            File dir = new File(LOG_DIR);
            if (!dir.exists() && !dir.mkdirs()) throw new IOException("cannot create " + dir);
            File fl = new File(dir, "tune_points_" + tuneStamp + ".csv");
            try (FileWriter w = new FileWriter(fl, false)) {
                w.write(TUNE_HEADER + "\n");
                for (String s : tuneRows) w.write(s + "\n");
            }
            tunePath = fl.getPath();
            return true;
        } catch (IOException e) {
            tunePath = "WRITE FAILED: " + e.getMessage();
            return false;
        }
    }

    private String tuneLine(ReducedShotController r) {
        String head = tuning
                ? f("TUNING at %.1f in (now %.1f): hood %.2f deg (solver %.2f), rpm %.0f (solver %.0f), rpm now %.0f | D-pad up/dn hood, r/l rpm, LT coarse | Y SAVE, BACK cancel",
                tuneRange, r.result.d, tuneHood, tuneSolverHood, tuneRpm, tuneSolverRpm, shooterController.RPM)
                : "not tuning (gamepad1 LEFT STICK BUTTON captures the distance)";
        return f("%d/%d saved | %s | %s | %s", tuneRows.size(), MAX_TUNE_POINTS, head, tuneStatus, tunePath);
    }
}

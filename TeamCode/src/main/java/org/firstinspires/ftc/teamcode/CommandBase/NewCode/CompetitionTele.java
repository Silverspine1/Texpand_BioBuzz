package org.firstinspires.ftc.teamcode.CommandBase.NewCode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Drivebase.FieldDrive;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Drivebase.ObstacleAvoidance;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Pathing.PathingUtility.RobotPower;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Intake.intakeHardware_doubleBot;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.ReducedShotController;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.ShooterController.TurretDebugMode;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.ShotHold;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.vision.VisionSubsystem;
import org.firstinspires.ftc.teamcode.CommandBase.OpModeEX;
import org.firstinspires.ftc.teamcode.fastvision.FastVision;
import org.firstinspires.ftc.teamcode.fastvision.TeamFrame;
import org.firstinspires.ftc.teamcode.fastvision.VisionConfig;
import org.firstinspires.ftc.teamcode.fastvision.VisionRig;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * COMPETITION TELEOP. The driver's OpMode: Shot Tuner's shooter / intake / feed logic (same models, same fire gate, same ShotHold), the
 * same start pose, plus the vision: ball chasing from the camera and a timestamped AprilTag pose reset. It does not change any subsystem's
 * logic; everything goes through the subsystems' own interfaces.
 *
 * All positions are the TEAM frame: cm, origin = the red audience-left corner, +X to the back wall, +Y toward blue, heading 0 = facing the
 * back wall, growing toward +Y.
 *
 * <pre>
 * gamepad1
 *   triggers                    turn (left = +, right = -, as Shot Tuner)
 *   RIGHT STICK                 field-centric drive (stick UP = away from the driver across the field)
 *   LEFT STICK up past 50 %     RESET the pose from the AprilTags (latency compensated: the tag fix is the pose at the moment the frame was
 *                               exposed, then moved on by what odometry has moved since; skipped for blurred / weak / old / used frames)
 *   LEFT STICK BUTTON (hold)    automatic ball collection: the planner (VisionSubsystem: best path, ball memory of 3 s) drives, the intake runs.
 *                               Release = stops, the driver drives again
 *   X                           obstacle avoidance on / off (also switches ON by itself after a successful tag reset): while driving by hand it
 *                               limits the speed at which you can approach the walls, flowers and truss (contact still possible, slowly) and slides you
 *                               sideways around the truss legs. Not active while the ball chaser drives. Settings: ObstacleAvoidanceTuning
 *   RIGHT BUMPER                intake                     LEFT BUMPER   shoot (held until the fire gate says FIRE, as Shot Tuner)
 *   Y                           targeting start / stop     B             flower / descorer up-down
 *   A                           one-shot flower jiggle (only while the flower is down)
 *   D-pad UP / DOWN             shooter rpm up / down (ShotControlTuning.rpmScale +- CompetitionTuning.RPM_SCALE_STEP)
 *   D-pad RIGHT / LEFT          hood angle up / down (ShotControlTuning.hoodTrimDeg +- CompetitionTuning.HOOD_STEP_DEG)
 *   START                       save the shot tune (rpm scale, hood trim, ...) to the hub
 * gamepad2 (INIT only)          X = carry on from the auto's final pose and alliance / use the saved start pose (see AutoHandoff),
 *                               RIGHT BUMPER alliance red / blue, RIGHT STICK BUTTON goal side (as Shot Tuner)
 * </pre>
 * The camera is the one mounted on the FRONT of the robot (optimizer mount BACK = robot x +214 mm); the chaser leads with the front intake
 * (CompetitionTuning.COLLECT_FRONT_INTAKE). Vision settings: VisionConfig; chaser: VisionSubsystem; this OpMode: CompetitionTuning (Dashboard).
 */
@TeleOp(name = "TeleOp", group = "Competition")
public class CompetitionTele extends OpModeEX {
    /** Sensor count at which the hopper is considered full during competition teleop. */
    private static final double INTAKE_FULL_COUNT = 4.0;
    /** Above this count, call the existing transfer/eject sequence for the extra ball. */
    private static final double INTAKE_EJECT_COUNT = 5.0;
    private static final int INTAKE_FULL_RUMBLE_MS = 500;

    private final ShotHold hold = new ShotHold();
    private VisionRig rig;
    private String visionError = "";
    private long lastFedFrame = Long.MIN_VALUE;
    private boolean collectHeld;
    private boolean intakeWasFull;
    private boolean initAllianceLatch, initSideLatch, initPoseLatch;
    /** An auto ran just before this program / its final pose is the one in use. */
    private boolean autoOffered, fromAuto;
    private String status = "";
    private boolean resetDoneThisHold;
    private final FieldDrive fieldDrive = new FieldDrive();
    private final ObstacleAvoidance avoid = new ObstacleAvoidance();
    private boolean avoidOn;
    private String resetStatus = "hold the LEFT STICK up to reset the pose from the tags";

    private static String f(String fmt, Object... a) {
        return String.format(Locale.US, fmt, a);
    }

    private void put(String caption, String value) {
        telemetry.addData(caption, value);
    }

    // ------------------------------------------------------------------ INIT
    @Override
    public void init_loop() {
        odometry.execute();
        if (rig != null) rig.update(odometry.X(), odometry.Y(), odometry.Heading());
        telemetry.addLine("=== COMPETITION TELEOP: INIT (not started) ===");
        if (gamepad2.right_bumper && !initAllianceLatch) ShotControlTuning.blueAlliance = !ShotControlTuning.blueAlliance;
        initAllianceLatch = gamepad2.right_bumper;
        if (gamepad2.right_stick_button && !initSideLatch) ShotControlTuning.cycleGoalSide();
        initSideLatch = gamepad2.right_stick_button;
        put("ALLIANCE", (ShotControlTuning.blueAlliance ? "BLUE" : "RED") + "  (gamepad2 RIGHT BUMPER switches it here)");
        if (autoOffered && gamepad2.x && !initPoseLatch) {
            fromAuto = !fromAuto;
            applyInitPose();
        }
        initPoseLatch = gamepad2.x;
        put("STARTING FROM", fromAuto ? "WHERE THE AUTO FINISHED  (robot moved since? gamepad2 X = use the start pose)"
                : "the saved START POSE" + (autoOffered ? "  (gamepad2 X = where the auto finished)" : "  (no auto to carry on from)"));
        if (!fromAuto && AutoHandoff.startPoseIsBlue() != ShotControlTuning.blueAlliance) {
            put("!!! CHECK ALLIANCE", "the start pose is in the " + (AutoHandoff.startPoseIsBlue() ? "BLUE" : "RED") + " half but the alliance is "
                    + (ShotControlTuning.blueAlliance ? "BLUE" : "RED"));
        }
        put("turret", shooterController.turretStatus());
        put("pose (team frame)", f("X %.0f cm, Y %.0f cm, heading %.0f deg   pinpoint %s%s", odometry.X(), odometry.Y(), odometry.Heading(),
                odometry.pinpointStatus(), odometry.isPosePending() ? "   !!! start pose NOT written yet" : ""));
        put("start pose", f("X %.0f, Y %.0f cm, heading %.0f deg  (ShooterTuning)", ShooterTuning.startXcm, ShooterTuning.startYcm, ShooterTuning.startHeadingDeg));
        put("model", shooterController.reducedStatus);
        put("vision", visionError.isEmpty() ? (rig == null ? "off" : rig.status) : visionError);
        put("battery", f("%.2f V", shooterController.batteryVolts));
    }

    @Override
    public void initEX() {
        ShotControlTuning.gateProtect = true;      // protection always starts ON, as Shot Tuner
        if (!shooterController.reduced.hasModel()) shooterController.loadReducedModel();
        shooterController.targeting = false;       // Y starts it
        shooterController.turretDebugMode = TurretDebugMode.OFF;
        autoOffered = fromAuto = AutoHandoff.available();
        applyInitPose();
        try {
            rig = new VisionRig();
            rig.start(hardwareMap);
            // the chaser's planner, map and follower, fed by the fastvision balls instead of the old camera
            vision.enableExternal(
                    v -> v.intakeForwardCm = Math.abs(v.intakeForwardCm) * (CompetitionTuning.COLLECT_FRONT_INTAKE ? 1.0 : -1.0),
                    CompetitionTele::cameraSees);
        } catch (Throwable t) {
            rig = null;
            visionError = "vision NOT running (" + t + ")";
        }
        telemetry.addLine("Competition TeleOp ready. " + shooterController.reducedStatus);
    }

    private void applyInitPose() {
        if (fromAuto) {
            AutoHandoff.applyPose(odometry);
        } else {
            if (autoOffered) ShotControlTuning.blueAlliance = AutoHandoff.startPoseIsBlue();
            odometry.setPose(ShooterTuning.startXcm, ShooterTuning.startYcm, ShooterTuning.startHeadingDeg);
        }
    }

    /** Is the floor point (team frame) inside the camera's view from this pose? (for balls the map expected to see but did not) */
    private static boolean cameraSees(double x, double y, double[] pose) {
        double hd = Math.toRadians(pose[2]), c = Math.cos(hd), s = Math.sin(hd);
        double dx = x - pose[0], dy = y - pose[1];
        double ls = VisionSubsystem.LATERAL_SIGN >= 0 ? 1.0 : -1.0;
        double xr = c * dx + s * dy, yr = ls * (-s * dx + c * dy);          // robot frame: x forward, y left
        double bx = xr - CompetitionTuning.CAM_FORWARD_CM, by = yr - CompetitionTuning.CAM_LEFT_CM;
        double rng = Math.hypot(bx, by);
        if (rng < CompetitionTuning.VIEW_MIN_CM || rng > CompetitionTuning.VIEW_MAX_CM) return false;
        double bearing = TeamFrame.wrap180(Math.toDegrees(Math.atan2(by, bx)) - CompetitionTuning.CAM_YAW_DEG);
        return Math.abs(bearing) <= CompetitionTuning.CAM_HALF_FOV_DEG;
    }

    // ------------------------------------------------------------------ PLAY
    @Override
    public void loopEX() {
        final ReducedShotController r = shooterController.reduced;
        final double now = shooterController.reducedSeconds();
        IntakeHardware.shooterRPM = shooterController.RPM;

        // ---- vision: record the odometry, feed the ball map, tag reset ----
        FastVision.Result vr = null;
        if (rig != null) {
            boolean held = gamepad1.left_stick_y < -CompetitionTuning.RESET_STICK;
            if (!held) resetDoneThisHold = false;
            boolean pending = held && !resetDoneThisHold;
            rig.update(odometry.X(), odometry.Y(), odometry.Heading(), pending);
            vr = rig.latest();
            feedBalls(vr);
            if (pending) {
                resetStatus = rig.reset.apply(vr, (x, y, h) -> odometry.setPose(x, y, h), System.nanoTime());
                if (rig.reset.lastApplied) {
                    resetDoneThisHold = true;
                    if (ObstacleAvoidanceTuning.ON_AFTER_RESET) avoidOn = true;
                    rig.resetLocalizer(odometry.X(), odometry.Y(), odometry.Heading());
                    gamepad1.rumble(500);
                }
            } else if (!held) {
                resetStatus = rig.reset.gateText(vr, System.nanoTime());
            }
        }

        if (!lastGamepad1.x && currentGamepad1.x) {
            avoidOn = !avoidOn;
            status = "obstacle avoidance " + (avoidOn ? "ON" : "OFF");
        }

        // ---- ball collection: hold the left stick button ----
        // Count is updated by the intake subsystem before this teleop loop runs.
        // Once four balls are detected, stop both automatic and manual collection.
        // Shooting is handled separately below and is still allowed when full.
        boolean intakeFull = IntakeHardware.Count >= INTAKE_FULL_COUNT;
        boolean intakeOverCapacity = IntakeHardware.Count >= INTAKE_EJECT_COUNT;
        boolean fullTransition = intakeFull && !intakeWasFull;
        intakeWasFull = intakeFull;
        boolean wantCollect = gamepad1.left_stick_button && rig != null && !intakeFull;
        if (wantCollect && !collectHeld) vision.startCollect();
        if (!wantCollect && collectHeld) vision.stopCollect();
        collectHeld = wantCollect;
        boolean collecting = vision.isCollecting();

        // ---- drive: the chaser while collecting, else the driver (as Shot Tuner) ----
        if (collecting) {
            RobotPower p = vision.getDrivePower();
            if (p != null) driveBase.drivePowers(p);
            else driveBase.drivePowers(0, 0, 0);
            IntakeHardware.Vertical = CompetitionTuning.COLLECT_FRONT_INTAKE ? 1 : -1;
        } else {
            double turnCmd = gamepad1.left_trigger / 2 - gamepad1.right_trigger / 2;
            if (avoidOn) {
                // the driver's command in the field frame, filtered against the walls / flowers / truss, then back to robot vertical / strafe
                fieldDrive.solve(-gamepad1.right_stick_y, gamepad1.right_stick_x, odometry.Heading(), ShotControlTuning.blueAlliance,
                        ShotControlTuning.fieldDriveOffsetDeg);
                ObstacleAvoidanceTuning.copyTo(avoid);
                avoid.apply(fieldDrive.fieldX, fieldDrive.fieldY, odometry.X(), odometry.Y(), odometry.Heading());
                driveBase.drivePowers(avoid.vertical, avoid.strafe, turnCmd);
            } else {
                driveBase.driveFieldCentric(-gamepad1.right_stick_y, gamepad1.right_stick_x, turnCmd,
                        odometry.Heading(), ShotControlTuning.blueAlliance, ShotControlTuning.fieldDriveOffsetDeg);
            }
            IntakeHardware.Vertical = driveBase.vertical;
        }

        // ---- shoot / intake: the same feed hold as Shot Tuner ----
        boolean applicable = ShotControlTuning.gateHoldsFire && shooterController.reducedActive && r.hasModel();
        boolean feed = hold.update(now, gamepad1.left_bumper, false, applicable, r.gateState);
        if (hold.consumeRequestOpened()) shooterController.requestReducedShot();

        // Rumble as soon as the fourth ball is detected. The right-bumper check is
        // a backup in case the driver was already holding the bumper at that point.
        if (fullTransition || (gamepad1.right_bumper && !lastGamepad1.right_bumper && intakeFull)) {
            // gamepad1 is the SDK-owned driver controller. currentGamepad1 is only
            // a copied input snapshot and must not be used to send rumble commands.
            // Use the explicit two-motor SDK call for PS5/PS4 compatibility.
            gamepad1.rumble(1.0, 1.0, INTAKE_FULL_RUMBLE_MS);
            status = "intake blocked: 4 balls detected";
        }
        if (feed) {
            IntakeHardware.State = intakeHardware_doubleBot.intakeState.transfering;
        } else if ((gamepad1.right_bumper || collecting)
                && (!intakeFull || (intakeOverCapacity && IntakeHardware.shooterRPM > 100))) {
            // Original hold-to-run control: intake only runs while the driver holds
            // right bumper (or the vision collector is active). The overflow pulse
            // is allowed only within that same active intake request.
            IntakeHardware.State = intakeHardware_doubleBot.intakeState.intaking;
        } else {
            IntakeHardware.State = intakeHardware_doubleBot.intakeState.off;
        }
        if (hold.feedStarted) shooterController.notifyReducedShot();

        // ---- shooter settings ----
        if (!lastGamepad1.y && currentGamepad1.y) {
            shooterController.targeting = !shooterController.targeting;
            status = "targeting " + (shooterController.targeting ? "ON" : "OFF");
        }
        if (!lastGamepad1.dpad_up && currentGamepad1.dpad_up) {
            ShotControlTuning.rpmScale = clamp(ShotControlTuning.rpmScale + CompetitionTuning.RPM_SCALE_STEP, CompetitionTuning.RPM_SCALE_MIN, CompetitionTuning.RPM_SCALE_MAX);
            status = f("shooter rpm x%.3f", ShotControlTuning.rpmScale);
        }
        if (!lastGamepad1.dpad_down && currentGamepad1.dpad_down) {
            ShotControlTuning.rpmScale = clamp(ShotControlTuning.rpmScale - CompetitionTuning.RPM_SCALE_STEP, CompetitionTuning.RPM_SCALE_MIN, CompetitionTuning.RPM_SCALE_MAX);
            status = f("shooter rpm x%.3f", ShotControlTuning.rpmScale);
        }
        if (!lastGamepad1.dpad_right && currentGamepad1.dpad_right) {
            ShotControlTuning.hoodTrimDeg = clamp(ShotControlTuning.hoodTrimDeg + CompetitionTuning.HOOD_STEP_DEG, -CompetitionTuning.HOOD_TRIM_MAX_DEG, CompetitionTuning.HOOD_TRIM_MAX_DEG);
            status = f("hood trim %+.2f deg", ShotControlTuning.hoodTrimDeg);
        }
        if (!lastGamepad1.dpad_left && currentGamepad1.dpad_left) {
            ShotControlTuning.hoodTrimDeg = clamp(ShotControlTuning.hoodTrimDeg - CompetitionTuning.HOOD_STEP_DEG, -CompetitionTuning.HOOD_TRIM_MAX_DEG, CompetitionTuning.HOOD_TRIM_MAX_DEG);
            status = f("hood trim %+.2f deg", ShotControlTuning.hoodTrimDeg);
        }
        if (!lastGamepad1.b && currentGamepad1.b) {
            IntakeHardware.Flower = !IntakeHardware.Flower;
            status = "flower " + (IntakeHardware.Flower ? "UP" : "DOWN");
        }
        if (!lastGamepad1.a && currentGamepad1.a) {
            IntakeHardware.requestFlowerJiggle();
            status = IntakeHardware.Flower ? "flower jiggle" : "flower is up";
        }
        if (!lastGamepad1.start && currentGamepad1.start) status = ShotControlTuning.saveAll();

        telemetryBlock(r, now, applicable, collecting);
        telemetry.addData("Balls he got", IntakeHardware.Count);
        telemetry.addData("INTAKE", intakeOverCapacity ? "EJECTING EXCESS BALL" : intakeFull ? "BLOCKED - 4 BALL LIMIT" : "available");
        telemetry.addData("driver rumble", gamepad1.isRumbling() ? "ACTIVE" : "off");
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    /** One vision frame of balls into the chaser's map (team frame cm, with the range from the camera for the measurement sigma). */
    private void feedBalls(FastVision.Result r) {
        if (r == null || r.frameNanos == lastFedFrame) return;
        lastFedFrame = r.frameNanos;
        if (!r.priorValid) return;
        List<double[]> pts = new ArrayList<>();
        for (int i = 0; i < r.nBalls; i++) {
            double[] b = r.balls[i], rl = r.ballRel[i];
            if (b == null || rl == null) continue;
            double[] t = TeamFrame.pointToTeam(b[4], b[5]);
            pts.add(new double[]{t[0], t[1], Math.hypot(rl[0], rl[1]) * TeamFrame.CM_PER_IN});
        }
        vision.feedExternal(r.frameNanos * 1e-9, pts, rig.runner.stats[0].visionFps.get(), r.totalUs / 1000.0);
    }

    @Override
    public void stop() {
        if (rig != null) {
            try {
                rig.stop();
            } catch (Throwable ignored) {
            }
        }
        shooterController.forceRpm = 0.0;
        shooterController.forceHoodDeg = Double.NaN;
        super.stop();
    }

    // ------------------------------------------------------------------ telemetry
    private void telemetryBlock(ReducedShotController r, double now, boolean applicable, boolean collecting) {
        String feedText = hold.state == ShotHold.HOLDING
                ? f("HELD %.2f s: gate says %s", hold.heldBackS(now), ReducedShotController.GATE_TEXT[r.gateState])
                : ShotHold.TEXT[hold.state] + (applicable ? "" : "  [gate not holding: targeting off / no model]");
        ShotDebug.compact(odometry, shooterController, feedText, status, this::put);
        put("POSE (team frame)", f("X %.0f cm, Y %.0f cm, heading %.0f deg", odometry.X(), odometry.Y(), odometry.Heading()));
        put("TARGETING", (shooterController.targeting ? "ON" : "OFF") + "  (Y)   rpm x" + f("%.3f", ShotControlTuning.rpmScale)
                + " (D-pad up/down)   hood trim " + f("%+.2f deg", ShotControlTuning.hoodTrimDeg) + " (D-pad right/left)   flower " + (IntakeHardware.Flower ? "UP" : "DOWN") + " (B)");
        put("OBSTACLE AVOIDANCE", avoidOn
                ? (avoid.limited ? "ON (X): LIMITING by " + avoid.limitedBy : "ON (X)") + f("   nearest %s %.0f cm", avoid.nearestName, avoid.nearestGapCm)
                : "OFF  (X, or a tag reset, switches it on)");
        put("VISION", visionError.isEmpty() ? (rig == null ? "off" : rig.status) : visionError);
        put("TAG RESET", resetStatus);
        if (rig != null) put("reset blocked by", rig.reset.blockedSummary());
        put("COLLECT", collecting ? "CHASING   " + vision.ballsTaken() + " taken" : vision.state() == VisionSubsystem.State.DONE ? "done: " + vision.doneReason + " (release the stick button)" : "hold LEFT STICK BUTTON");
        if (vision.map() != null) put("BALL MAP", vision.map().size() + " st remembered");
        put("battery", f("%.2f V", shooterController.batteryVolts));
    }
}

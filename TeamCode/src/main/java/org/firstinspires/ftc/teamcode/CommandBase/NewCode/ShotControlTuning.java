package org.firstinspires.ftc.teamcode.CommandBase.NewCode;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.IOException;
import java.util.Properties;

/**
 * Under-shooter shot control (REDUCED targeter, docs/SHOT_ALGO_DESIGN.md sections 7 and 11 in the sim repo).
 * The only shot command source (the old Shotplanner is deleted).
 * Edit live in FTC Dashboard; gamepad2 START in Test_tele saves to {@code /sdcard/FIRST/settings/shot_control.properties}.
 *
 * <p>Model: ONE file, {@code robot_model_red_audience_r15.json}, built into the app (TeamCode/src/main/assets/). Nothing on the
 * hub overrides it (no /sdcard model, no field-tune export); to change the model replace that asset and rebuild.
 */
@Config
public class ShotControlTuning {

    private static final String FILE_NAME = "shot_control.properties";

    /** Master switch for the new rpm / hood / turret command source. false = old behaviour, unchanged. */
    /** Alliance (the Java pose is one fixed field frame; blue is rotated 180 deg into its team frame). */
    /** Flywheel motor direction. false = FORWARD (positive power spins the wheel to shoot). The earlier hard-coded REVERSE
     *  (commit 'reverse', old shooter) ran the under-shooter wheel backwards on the first robot test (2026-11-01). Flip it
     *  on the Dashboard if the wheel spins the wrong way; Shot Tuner shows a BACKWARDS warning. */
    public static boolean shooterMotorReversed = true;
    /** Second flywheel motor ("shooterMotor2", same belt, same power). false = same direction as shooterMotor (what Deez does: both
     *  FORWARD). true = the opposite direction to shooterMotor. */
    public static boolean shooterMotor2Opposite = false;
    /** false = the second motor is NOT used at all (not even looked up in the hub config): a one-motor fallback / a way to test whether
     *  the second motor (extra current, or a config problem) is behind a robot restart. */
    public static boolean useSecondMotor = true;
    /** GENTLE EXTRA SPIN-DOWN: shooterMotor uses ZeroPowerBehavior BRAKE, shooterMotor2 FLOAT. When the wheel is above its target the
     *  controller outputs power 0 and only ONE motor brakes (no reverse power), so the wheel slows a little faster than coasting.
     *  false = both motors float (pure coast). */
    public static boolean shooterBrakeOnZero = true;
    public static boolean blueAlliance = true;

    // Wheel ceiling per battery (R4): rpm_max = min(model rpm_max, fraction x no-load rpm x V / 12). States that need
    // more become infeasible (claim 0) instead of leaving low. No-load 7000 = goBILDA bare motor tested 5800 rpm x 29/24 belt: MEASURE.
    public static boolean rpmMaxFromBattery = true;
    public static double wheelNoLoadRpmAt12V = 7000;
    public static double rpmMaxNoLoadFraction = 0.98;

    // Turret axis: true = ShooterTuning.turretAxisForwardMeters / turretAxisSidewaysMeters (offset from the
    // odometry point), false = the model file's pivot constants.
    public static boolean pivotFromShooterTuning = true;
    // The model adds turret_lead_s x bearing rate on top of SetTurretAngle's own latency lead (tuned that way in sim).
    public static boolean useModelTurretLead = true;
    // Solve period [ms]: the turret was tuned with a 50 ms command period (old planner); the solve itself is ~us.
    public static double solvePeriodMs = 50;

    // ===================== THE GOAL (gamepad2 in Shot Tuner and Test_tele, START saves) =====================
    // The goal is the CLOSE (audience-side) cell of your alliance, as a global point in the odometry X / Y frame (origin = the red
    // audience-left corner, +X = audience wall -> back wall, +Y = to the right seen from the audience = toward blue). The field is
    // mirror symmetric across the red-blue axis, so the close cell is red 138.5 / 147.1 cm and blue 138.5 / 211.9 cm. The alliance
    // switch (gamepad2 RIGHT BUMPER) picks which one. Before 2026-11-02 blue was the 180 deg ROTATION of red = the FAR cell, 220.5 / 211.9:
    // 31 in too deep. The trim below is added to that cell (both axes in global cm); the Dashboard and the display show the sum.
    // Both cells of the hive sit this much CLOSER TOGETHER than the model's aim point (each moved toward the hive centre line along
    // X, i.e. toward the turret pivot's side of the hive). Measured 2026-12-07: the robot hit only when the goal was moved 8 cm
    // inward, +8 trim on one side and -8 on the other. Applied to both cells and both alliances. Keep goalTrimXcm at 0 with this.
    public static double goalInsetCm = 8.0;
    public static double goalTrimXcm = 8.0;    // the 2026-12-31 regos tune (r15) was shot with inset 8 AND trim 8: change one and the ranges shift
    public static double goalTrimYcm = 0.0;
    // gamepad2 D-pad: UP / DOWN = goal X +- step (away from / toward the audience wall), RIGHT / LEFT = goal Y +- step (toward blue /
    // toward red). LEFT TRIGGER held = the coarse step. BACK = trim back to 0.
    public static double goalStepCm = 1.0;
    public static double goalStepCoarseCm = 5.0;

    // ===================== WHICH CELL (teleop) =====================
    // The hive has two cells: the AUDIENCE-side cell (red 138.5 cm in X) and the FAR / scoring-side cell (220.5 cm in X); the hive centre line
    // is X = 179.5 cm. goalSideAuto = true: no hive state is read - the shot aims at the cell on the SIDE OF THE HIVE the robot is on
    // (X below the centre line = audience cell, above = far cell; goalSideHysteresisIn of hysteresis so it does not flicker on the line).
    // false: the audience cell, or the far cell when goalForceFarCell. The goal trim above applies to whichever cell is aimed at.
    public static boolean goalSideAuto = true;
    public static boolean goalForceFarCell = false;
    public static double goalSideHysteresisIn = 4.0;

    /** What the cell switch is set to, for the displays. */
    public static String goalSideMode() {
        return goalSideAuto ? "AUTO (the cell on the robot's side of the hive)"
                : goalForceFarCell ? "FIXED: FAR / scoring-side cell" : "FIXED: audience-side cell";
    }

    /** Cycles AUTO -> audience cell -> FAR cell -> AUTO (Shot Tuner: gamepad2 right stick button). Returns the new mode as text. */
    public static String cycleGoalSide() {
        if (goalSideAuto) {
            goalSideAuto = false;
            goalForceFarCell = false;
        } else if (!goalForceFarCell) {
            goalForceFarCell = true;
        } else {
            goalSideAuto = true;
            goalForceFarCell = false;
        }
        return goalSideMode();
    }

    // ===================== SHOOTING WHILE MOVING: how much of the robot's motion is compensated (Dashboard) =====================
    // Multiples of what the solve sees: 1.0 = full compensation (the model as built), 0 = none. velocityCompScale scales the chassis
    // VELOCITY (the rpm / hood / turret correction for driving toward, away from and across the goal), accelCompScale the ACCELERATION
    // (after the accelMaxIps2 clamp). Field report (r10): driving fast TOWARD the goal the wheel spun down too far, driving AWAY it spun up
    // too far -> try velocityCompScale 0.7 .. 0.9 and look at the rpm / the landing. The fire gate keeps the real velocity.
    public static double velocityCompScale = 0.9;
    public static double accelCompScale = 0.9;

    // ===================== DRIVE COMMAND -> SHOT (Test_tele) =====================
    // YAW GOVERNOR: while the feed button is held the rotation stick is limited so the turret command rate stays inside the budget
    // (the turret moves 300 deg/s at most). It only ever REDUCES the driver's rotation. Sim: 64 -> 78 % per-ball make rate on a mixed set
    // of moves, turning scenarios 87 % vs 89 % standing still. yawGovernorBudgetDps = how much of the turret's rate it may use (210 = 70 %).
    public static boolean yawGovernorEnabled = true;
    public static double yawGovernorBudgetDps = 210.0;
    // STICK LEAD for the turret: > 0 solves the turret angle a second time with the acceleration the translation sticks ask for
    // ((stick velocity - velocity) / driveTauS) x this gain. OFF by default: in the sim it is worth +3 points when driving in straight
    // lines and loses ~10 on jinking moves, so test it on the field before using it.
    public static double driveIntentGain = 0.0;

    // Dashboard only (no buttons any more). rpmScale: real wheel rpm = model rpm x rpmScale (1.0 = the contact sim as built).
    // angleOffsetDeg: the real exit angle minus the model's [deg]. Both were tuned on the wrong goal position before 2026-11-02, so
    // an older saved file does not restore them (settings version 3).
    public static double rpmScale = 0.945;   // the r15 model (regos shooter, tuned 2026-12-31) is built for this value
    public static double angleOffsetDeg = 0.0;
    // Turret angle gain: the commanded turret angle is multiplied by this (1.0 = off); only for a turret that turns less than its encoder says.
    public static double turretScale = 1.0;

    // Field-centric drive is always on: stick UP = away from the driver across the field, whatever the robot's heading.
    // fieldDriveOffsetDeg rotates that stick frame (0 = driver stands at his own alliance wall; + = toward increasing heading).
    public static double fieldDriveOffsetDeg = 0.0;
    // ==========================================================================================================================
    // Turret aim trim (not a model value): hold gamepad2 LEFT TRIGGER + D-pad LEFT / RIGHT.
    public static double turretTrimDeg = 0.0;
    // Hood trim (deg) added to the solved hood angle (Competition TeleOp: D-pad left / right, 0.25 deg steps). Saved with START.
    public static double hoodTrimDeg = 0.0;

    // Hood: travel -0.5 .. 24.2 deg (the stops from the two-motor CAD interference sweep) -> servo. 48/40 gears: 1.2 servo deg per hood deg.
    public static double hoodMinDeg = -0.5;
    public static double hoodMaxDeg = 24.2;
    public static double hoodServoAtZeroDeg = 0.0;
    public static double hoodServoDegPerHoodDeg = 1.2;
    // Hood servo in plain 0..1 servo units, written straight to the servo. BOTTOM = the hood at hoodMinDeg (flattest, far shots),
    // TOP = the hood at hoodMaxDeg (steepest, near shots).  ESTIMATE for the NEW hood (2026-11-23): the old lower-stop reading 0.182
    // plus the old servo scale (0.036 per 6.3 hood deg) over the new 24.7 deg travel.  MEASURE both with the hood debug mode
    // (gamepad2 Y: D-pad moves the servo, jog until the hood touches each stop) before trusting any shot.
    public static double hoodBottomPos = 0.334;   // what the robot ran in the 2026-12-31 regos tune (from its logged servo positions, top 0.1); r15 needs it: change it and every tuned hood angle moves
    public static double hoodTopPos = 0.1;
    // HOOD DEBUG (gamepad2 Y toggles it, Shot Tuner and Test_tele; works like Deez): the hood servo gets hoodDebugPos, the
    // targeting no longer moves the hood. D-pad UP / DOWN = +/- 0.001, D-pad RIGHT = hoodTopPos, D-pad LEFT = hoodBottomPos.
    // The other trim buttons are off while it is on. Never restored from the saved file (always starts OFF).
    public static boolean hoodDebug = false;
    public static double hoodDebugPos = 0.2;

    // Shooting while moving. The wheel and hood need time to reach a new command, so the rpm and hood are solved for where
    // the robot will be mechDelayS from now (its velocity and acceleration). The turret has its own lead (SetTurretAngle). 0 = off.
    public static double mechDelayS = 0.00;
    // Use the robot's acceleration in the shot prediction (estimated from the filtered odometry velocity, clamped).
    public static boolean useAcceleration = true;
    public static double accelFilterS = 0.10;
    public static double accelMaxIps2 = 300.0;

    // Turret hold: while the robot is standing still the solved turret angle is only re-sent when it moves by more than this
    // (the odometry/vision noise in the solve otherwise makes the servos chase +-0.3 deg and the turret oscillates).
    // Turret mechanical delay (s): how long the turret takes to follow a command. Measured from turret_log.csv (runs 30/31/35,
    // 2026-12-07): the shaft trails the target by 2 loops = 56 ms at a 28 ms loop. The target also sits unchanged for half a
    // solve period on average, so the commanded angle leads by rate * (turretDelayS + solvePeriodMs/2). 0 = off.
    // Re-measure after loop-time changes (best-lag of actual vs target in turret_log.csv) and lower it as the loop gets faster.
    public static double turretDelayS = 0.05;
    public static double turretLeadMaxDeg = 8.0;
    public static double turretHoldBandDeg = 0.7;
    public static double turretHoldMaxSpeedIps = 2.0;
    public static double turretHoldMaxYawDps = 3.0;
    // Turret position gain override (predictive mode kPos, 1/s). 0 = keep the saved tune's value. Lower = softer, less hunting.
    public static double turretKPos = 8.0;

    // Fire gate (R4 + R5 turret rule, FireGate = fire_gate.py). Defaults = the Python constants; they were fitted in sim
    // on a built scenario set: expect the same shape, not the same numbers (docs/SHOT_ALGO_DESIGN.md 5.2).
    /** MOVEMENT PROTECTION (the settle gate). true (default) = hold the fire trigger until the gate says FIRE;
     *  false = fire as soon as the solve is feasible. ShotTuner button: gamepad1 B. */
    public static boolean gateProtect = true;
    /** When the reduced controller is active in Test_tele / ShotTuner, hold the feed (gamepad1 left bumper) until the
     *  gate says FIRE (or the window ends, or the override button). false = the old behaviour, gate only reports. */
    public static boolean gateHoldsFire = true;
    public static double gateTurRelTolDeg = 6.0;     // refuse: |turret error predicted at release| above this
    public static double gateTurErrDeg = 20.0;       // refuse: |turret cmd - meas| above this (sanity limit of the prediction)
    public static double gateTurRateCapDps = 130.0;  // refuse: |turret speed| above this
    public static double gateTargetGain = 0.0;       // weight of the turret command's rate in the prediction (0 = command already leads)
    public static double gateTReleaseS = 0.080;      // decision -> ball pass-through [s] (assumed = sim fire latency; MEASURE)
    public static double gateRpmTolRpm = 40.0;       // refuse: |wheel cmd - meas| above this (command static)
    public static double gateRpmStaticRps = 400.0;   // wheel command counts as static below this rate [rpm/s]
    public static double gateOmegaMaxDps = 250.0;    // refuse: |yaw rate| above this
    public static double gateAccelHoldIps2 = 100.0;  // hold while |a| or |d speed/dt| of the chassis velocity exceeds this [in/s^2]; 0 = off
    public static double gateLookEps = 0.03;         // wait while a look-ahead claim beats the current one by this
    public static boolean gateLookAhead = true;      // 5 extra solves per solve (horizons 0.04..0.30 s)
    public static double gateWindowS = 1.0;          // driver window after a request (gamepad2 A in Test_tele)

    // Burst bookkeeping (balls 2..n): rpm-dip shot detector OFF until checked against real shots
    public static boolean detectShotsFromRpm = false;
    public static double detectDropFraction = 0.5;
    public static double detectMinDropRpm = 40.0;
    public static double burstResetS = 0.8;

    // The defaults written in the code, taken here (after every tunable field above). A saved value is applied only while the code
    // default is still the one it was saved against, so editing a number in this file always wins.
    private static final java.util.Map<String, String> DEFAULTS = TuningIO.snapshot(ShotControlTuning.class, true);
    private static boolean loadedOnce = false;

    // Not restored from the saved file: the new controller always starts OFF, the movement protection always starts ON, the hood
    // debug always starts OFF (and its position is only a scratch value).
    private static final String[] NOT_RESTORED = {"enabled", "gateProtect", "hoodDebug", "hoodDebugPos"};
    // Bumped when the code defaults must win once: a file saved by an older version is ignored (built-in defaults) until the
    // next save writes this version. Version 5 (2026-11-02): model r10 has the per-hood power in it, so rpmScale is back to 1.0.
    private static final String SETTINGS_VERSION = "5";

    private static String loadStatus = "shot_control: not loaded yet";
    private static String saveStatus = "nothing saved yet";

    /** Saves ShotControlTuning (shot_control.properties); the file is read back and compared. Returns the count written. */
    public static int save() throws IOException {
        File file = AppUtil.getInstance().getSettingsFile(FILE_NAME);
        try {
            int n = TuningIO.save(ShotControlTuning.class, file, "Shot control tune", true, SETTINGS_VERSION, DEFAULTS);
            saveStatus = "shot_control: wrote " + n + " values to " + file.getPath() + " (read back OK)";
            return n;
        } catch (IOException | RuntimeException e) {
            saveStatus = "shot_control: SAVE FAILED (" + e + ")";
            throw e;
        }
    }

    /**
     * THE save: ShotControlTuning + ShooterTuning (start pose, turret axis, flywheel gains). Returns the text for the display;
     * it says SAVE FAILED with the reason when either file could not be written or read back.
     */
    public static String saveAll() {
        // each file is saved on its own: one failing never stops the other, and the text says which one worked
        boolean ok1 = true, ok2 = true;
        try {
            ShooterTuning.save();
        } catch (Throwable t) {
            ok1 = false;
        }
        try {
            save();
        } catch (Throwable t) {
            ok2 = false;
        }
        String head = ok1 && ok2 ? "SAVED. " : "!!! SAVE PROBLEM (" + (ok1 ? "" : "shooter FAILED ") + (ok2 ? "" : "shot_control FAILED") + "): ";
        return head + saveStatus + " | " + ShooterTuning.saveStatus();
    }

    /** What the last load / save did, for the top of every display (so you can see the hub really has your numbers). */
    public static String settingsLine() {
        return loadStatus + " | " + ShooterTuning.loadStatus() + " | last save: " + saveStatus;
    }

    /** Loads saved values over the defaults (see NOT_RESTORED). Returns how many were applied; the details are in settingsLine(). */
    public static int load() {
        if (loadedOnce) return 0;     // once per app process: later inits must not overwrite what you edited in the Dashboard since
        loadedOnce = true;
        try {
            File file = AppUtil.getInstance().getSettingsFile(FILE_NAME);
            if (!file.exists()) {
                loadStatus = "shot_control: no saved file (" + file.getPath() + ") -> built-in defaults";
                return 0;
            }
            java.util.Properties saved = TuningIO.read(file);
            String version = saved.getProperty("settingsVersion");
            if (!SETTINGS_VERSION.equals(version)) {
                loadStatus = "shot_control: saved file is version " + version + ", not " + SETTINGS_VERSION
                        + " -> IGNORED this run, built-in defaults (save to keep them)";
                return 0;
            }
            TuningIO.Loaded r = TuningIO.load(ShotControlTuning.class, saved, true, NOT_RESTORED, new String[0], false, DEFAULTS);
            loadStatus = TuningIO.describe("shot_control", file, r);
            return r.applied;
        } catch (Throwable t) {
            loadStatus = "shot_control: LOAD FAILED (" + t + ") -> built-in defaults";
            return 0;
        }
    }

    /** {@code /sdcard/FIRST/settings/<name>} on the Control Hub. */
    /**
     * The tuning buttons, the same in every OpMode (gamepad2): D-pad UP / DOWN = goal X, RIGHT / LEFT = goal Y (LEFT TRIGGER held =
     * the coarse step), BACK = goal back to the defaults, Y = hood debug on / off (then the D-pad moves the hood servo instead).
     * Returns a status text or null.
     */
    public static String trimButtons(com.qualcomm.robotcore.hardware.Gamepad cur, com.qualcomm.robotcore.hardware.Gamepad last) {
        if (cur.y && !last.y) {                        // HOOD DEBUG on / off
            hoodDebug = !hoodDebug;
            if (hoodDebug) hoodDebugPos = hoodBottomPos;
        }
        if (hoodDebug) {                               // the goal buttons are off while it is on
            if (cur.dpad_up && !last.dpad_up) hoodDebugPos += 0.001;
            if (cur.dpad_down && !last.dpad_down) hoodDebugPos -= 0.001;
            if (cur.dpad_right && !last.dpad_right) hoodDebugPos = hoodTopPos;
            if (cur.dpad_left && !last.dpad_left) hoodDebugPos = hoodBottomPos;
            hoodDebugPos = Math.max(0.0, Math.min(1.0, Math.round(hoodDebugPos * 1000.0) / 1000.0));
            return String.format(java.util.Locale.US, "HOOD DEBUG ON: servo %.3f  (D-pad up/down +-0.001, right = top %.3f, left = bottom %.3f, gamepad2 Y = off)",
                    hoodDebugPos, hoodTopPos, hoodBottomPos);
        }
        final double step = cur.left_trigger > 0.5 ? goalStepCoarseCm : goalStepCm;
        String s = null;
        if (cur.dpad_up && !last.dpad_up) { goalTrimXcm = round1(goalTrimXcm + step); s = "goal trim X " + goalTrimXcm; }
        if (cur.dpad_down && !last.dpad_down) { goalTrimXcm = round1(goalTrimXcm - step); s = "goal trim X " + goalTrimXcm; }
        if (cur.dpad_right && !last.dpad_right) { goalTrimYcm = round1(goalTrimYcm + step); s = "goal trim Y " + goalTrimYcm; }
        if (cur.dpad_left && !last.dpad_left) { goalTrimYcm = round1(goalTrimYcm - step); s = "goal trim Y " + goalTrimYcm; }
        if (cur.back && !last.back) { goalTrimXcm = 0.0; goalTrimYcm = 0.0; s = "goal trim reset to 0"; }
        return s;
    }

    /** Hood ends and the check buttons, for every display. */
    public static String hoodLine() {
        return String.format(java.util.Locale.US, "bottom/far %.3f  top/near %.3f   (gamepad2 Y = HOOD DEBUG on/off)",
                hoodBottomPos, hoodTopPos);
    }

    /** The Dashboard-only values, for the detailed display. */
    public static String tuneLine() {
        return String.format(java.util.Locale.US, "rpmScale %.2f   angleOffset %+.1f deg   turret trim %+.1f deg   turretScale %.3f   (Dashboard)",
                rpmScale, angleOffsetDeg, turretTrimDeg, turretScale);
    }

    private static double round1(double v) {
        return Math.round(v * 10.0) / 10.0;
    }

    /** Null when the saved settings loaded and saved fine, else what is wrong (for the warning line). */
    public static String settingsProblem() {
        String all = loadStatus + " | " + ShooterTuning.loadStatus() + " | " + saveStatus;
        return all.contains("FAILED") || all.contains("UNREADABLE") ? all : null;
    }

    public static File settingsFile(String name) {
        return AppUtil.getInstance().getSettingsFile(name);
    }
}

package org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.CommandBase.NewCode.AutoHandoff;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.ShooterTuning;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.ShotControlTuning;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Localisation.Odometry;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Pathing.PathingValues;
import org.firstinspires.ftc.teamcode.CommandBase.LoopProfiler;
import org.firstinspires.ftc.teamcode.CommandBase.OpModeEX;

import dev.weaponboy.nexus_command_base.Hardware.MotorEx;
import dev.weaponboy.nexus_command_base.Subsystem.SubSystem;


/**
 * Shooter subsystem: flywheel, under-shooter hood and turret, all commanded by the REDUCED shot controller (the model
 * file). The old Shotplanner (a different shooter: 72 mm wheel, 45-75 deg hood) is deleted; without a model the flywheel
 * stays off and the turret is not driven.
 */
public class ShooterController extends SubSystem {

    ElapsedTime loopTimer = new ElapsedTime();
    FlywheelController flywheel = new FlywheelController();
    PlannerInputFilter inputFilter = new PlannerInputFilter();
    public AxonEncoder encoder;
    Odometry OdoMetry;

    /** THE turret position controller: two set-position servos (see DualServoTurret). */
    DualServoTurret turretController;

    Servo hoodRaw;
    private int lastHoodQ = -1;

    /** HOOD COMMAND [deg of hood travel, ShotControlTuning.hoodMinDeg .. hoodMaxDeg = -0.5 .. 24.2]. Set from the reduced solve in
     *  runReducedShot() and trackHood(); execute() turns it into a servo position and writes the servo EVERY loop. */
    public double hoodTargetDeg = 0.0;
    /** Hood servo position (0..1) written this loop, for the displays. */
    public double hoodServoPos = Double.NaN;
    /** Where the turret gains came from, for the displays. */
    public String turretTuneSource = "not set";
    private double lastTurretCmd = Double.NaN;

    public MotorEx shooterMotor = new MotorEx();
    /** Second flywheel motor: same power as shooterMotor, no encoder use (the speed is read from shooterMotor's encoder). */
    public MotorEx shooterMotor2 = new MotorEx();
    private boolean appliedBrake = true;
    private boolean secondMotorOn = false;
    double targetRPM = 0;
    public double RPM;
    public double flywheelPower = 0;
    public double manualFlywheelPower = 0;
    public double flywheelTicksPerSecond = 0;
    /** Direction applied to the flywheel motor, and: power > 0.3 but the measured rpm negative (wrong motor direction or encoder sign). */
    public boolean appliedReversed = false, flywheelBackwards = false;
    public boolean targeting = false;
    /** Raw shooter test: hold the flywheel at manualRpm and the turret at 0 (see execute()). Off in every normal OpMode. */
    public boolean manualShot = false;
    public double manualRpm = 0;
    private boolean ranTargeting;

    public enum TurretDebugMode { OFF, MANUAL, CLOSED_LOOP }
    public enum ServoSelect { BOTH, SERVO1_ONLY, SERVO2_ONLY }

    public TurretDebugMode turretDebugMode = TurretDebugMode.OFF;
    private TurretDebugMode lastTurretDebugMode = TurretDebugMode.OFF;
    public ServoSelect manualServoSelect = ServoSelect.BOTH;
    public double manualTurretPower = 0;

    public double plannerMs = 0;

    // ---- under-shooter REDUCED shot control: the only command source ----
    public final ReducedShotController reduced = new ReducedShotController();
    public String reducedStatus = "not loaded";
    /** True while the reduced controller is commanding rpm / hood / turret this loop. */
    public boolean reducedActive = false;
    /** ShotTuner only: > 0 replaces the reduced rpm command, finite replaces the hood command (the campaign's slip shot). */
    public double forceRpm = 0.0, forceHoodDeg = Double.NaN;
    private final ElapsedTime reducedClock = new ElapsedTime();
    private final ElapsedTime reducedSolveTimer = new ElapsedTime();
    private boolean reducedWasActive = false;
    /** Battery voltage for the reduced controller's rpm ceiling (read every 0.5 s; 0 = unknown). */
    public double batteryVolts = 0.0;
    private VoltageSensor battery;
    private final ElapsedTime batteryTimer = new ElapsedTime();
    private final ElapsedTime turretStatusTimer = new ElapsedTime();

    public DualServoTurret getTurretController() {
        return turretController;
    }

    /** Declare the turret's present position to be angle 0 (straight forward). */
    public void zeroTurretHere() {
        if (turretController != null) turretController.zeroHere();
        else if (encoder != null) encoder.zeroHere();
        ShooterTuning.turretZeroOffsetDeg = 0.0;
    }

    public void testTurretTo(double angleDeg) {
        targeting = false;
        turretDebugMode = TurretDebugMode.CLOSED_LOOP;
        turretController.setTarget(angleDeg, 1.0, false);
    }

    public ShooterController(OpModeEX opModeEX) {
        registerSubsystem(opModeEX, returnDefaultCommand());
        this.OdoMetry = opModeEX.odometry;
    }

    @Override
    public void init() {
        ShooterTuning.load();
        ShotControlTuning.hoodDebug = false;

        shooterMotor.initMotor("shooterMotor", getOpMode().hardwareMap);
        secondMotorOn = ShotControlTuning.useSecondMotor;
        if (secondMotorOn) shooterMotor2.initMotor("shooterMotor2", getOpMode().hardwareMap);
        applyBrake();

        encoder = new AxonEncoder();
        encoder.init(getOpMode().hardwareMap, "turretEncoder");
        hoodRaw = getOpMode().hardwareMap.get(Servo.class, "hoodServ");

        // The two turret servos in set-position mode. Needs the calibration from the 'Turret Dual Servo Test' OpMode.
        // At init both servos are driven to the mounting position: the turret goes to its middle (angle 0).
        turretController = new DualServoTurret();
        turretController.init(getOpMode().hardwareMap, encoder, AutoHandoff.turret());
        turretTuneSource = turretController.status();

        applyTuning();
        loopTimer.reset();
        zeroTurretAtStart();

        ShotControlTuning.load();
        AutoHandoff.dropStaleAlliance();
        applyMotorDirection();
        try {
            battery = getOpMode().hardwareMap.voltageSensor.iterator().next();
            batteryVolts = battery.getVoltage();
        } catch (Throwable t) {
            battery = null;          // no ceiling from the battery (model rpm_max)
        }
        loadReducedModel();
    }


    /**
     * Loads the model {@code ShotControlTuning.modelFile}: from /sdcard/FIRST/settings/ when a file of that name was pushed
     * there (override), otherwise the copy BUILT INTO the app (TeamCode/src/main/assets/), so a fresh hub works without adb.
     * Then the optional field-tune export. Never throws: a bad file leaves no model (flywheel off, status says why).
     */
    /** The model file bundled in TeamCode/src/main/assets/ (fallback when ShotControlTuning.modelFile is not found). */
    public static final String BUILT_IN_MODEL = "robot_model_red_audience_r15.json";

    /** One short line for the top of every display: model, targeting, range, hood command and the servo position written. */
    public String hoodStatusLine() {
        String check = ShotControlTuning.hoodDebug ? "  [HOOD DEBUG: servo set by hand, gamepad2 Y = off]" : "";
        if (!reduced.hasModel()) {
            return String.format(java.util.Locale.US, "NO MODEL (%s) -> hood held at bottom, servo %.3f%s", reducedStatus, hoodServoPos, check);
        }
        return String.format(java.util.Locale.US, "range %.0f in -> hood %.1f of %.1f..%.1f deg -> servo %.3f (bottom %.3f, top %.3f)  targeting %s%s",
                reduced.result.d, hoodTargetDeg, ShotControlTuning.hoodMinDeg, ShotControlTuning.hoodMaxDeg, hoodServoPos,
                ShotControlTuning.hoodBottomPos, ShotControlTuning.hoodTopPos, targeting ? "ON" : "OFF", check);
    }

    public void loadReducedModel() {
        try {
            // THE model: the one file built into the app. No /sdcard override, no field-tune export, no other name.
            String text;
            java.io.InputStream in = getOpMode().hardwareMap.appContext.getAssets().open(BUILT_IN_MODEL);
            try {
                text = ReducedShotModel.readText(in);
            } finally {
                in.close();
            }
            ReducedShotModel m = ReducedShotModel.fromJson(text);
            reduced.setModel(m);
            reducedStatus = "loaded (built-in " + BUILT_IN_MODEL + ", " + text.length() + " bytes, hash "
                    + Integer.toHexString(text.hashCode()) + "): " + m.describe();
        } catch (Throwable t) {
            reduced.setModel(null);
            reducedStatus = "load failed: " + BUILT_IN_MODEL + " not readable from the app assets (" + t.getMessage() + ")";
        }
    }

    public DualServoTurret.Snapshot turretSnapshot() {
        return turretController == null ? null : turretController.snapshot();
    }

    public String turretStatus() {
        return turretController == null ? "not initialised" : turretController.status();
    }

    /**
     * The turret is ASSUMED to point exactly straight forward when the program starts (ShooterTuning.assumeTurretForwardAtStart,
     * default true): zero the encoder where it is and ignore any saved turretZeroOffsetDeg. Called at init() and again at PLAY
     * (OpModeEX.start), so a turret nudged by hand during INIT is still taken as forward.
     */
    public void zeroTurretAtStart() {
        if (!ShooterTuning.assumeTurretForwardAtStart || encoder == null) return;
        if (turretController != null && turretController.resumed()) ShooterTuning.turretZeroOffsetDeg = 0.0;   // angle known from the auto
        else zeroTurretHere();
        if (turretController != null) turretController.stop();
    }

    /** Both flywheel motors are set to REVERSE here (init, and again if the old config flag changes); the Dashboard flags no longer decide the direction. */
    private void applyMotorDirection() {
        appliedReversed = ShotControlTuning.shooterMotorReversed;
        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        if (secondMotorOn) shooterMotor2.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    /** One motor brakes at zero power, the other floats: gentle extra deceleration, never a reverse power.
     *  Uses the hardware DcMotorEx directly: the MotorEx class that actually runs on the robot comes from the Nexus_Command_Base
     *  library (it shadows TeamCode's copy) and has no setZeroPowerBehavior, so calling it there is a NoSuchMethodError that kills the app. */
    private void applyBrake() {
        appliedBrake = ShotControlTuning.shooterBrakeOnZero;
        HardwareMap hw = getOpMode().hardwareMap;
        DcMotorEx m1 = hw.get(DcMotorEx.class, "shooterMotor");
        m1.setZeroPowerBehavior(appliedBrake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        if (secondMotorOn) hw.get(DcMotorEx.class, "shooterMotor2").setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    private void applyTuning() {
        flywheel.kF = ShooterTuning.flywheelKF;
        flywheel.kP = ShooterTuning.flywheelKP;
        flywheel.kI = ShooterTuning.flywheelKI;
        flywheel.integralMax = ShooterTuning.flywheelIntegralMax;
        flywheel.integralZoneRpm = ShooterTuning.flywheelIntegralZoneRpm;
        flywheel.maxPower = Math.max(0, Math.min(1, ShooterTuning.flywheelMaxPower));

        inputFilter.timeConstantSeconds = ShooterTuning.plannerVelocityFilterSeconds;
        inputFilter.velocityDeadbandMps = ShooterTuning.plannerVelocityDeadbandMps;
        inputFilter.headingRateDeadbandDps = ShooterTuning.plannerHeadingRateDeadbandDps;
        inputFilter.turretRateDeadbandDps = ShooterTuning.plannerTurretRateDeadbandDps;
        inputFilter.useAcceleration = ShooterTuning.plannerUseAcceleration;
    }

    /** Where the turret is actually pointing, robot-relative (encoder reading minus the zero offset). */
    public double getTurretAimDeg() {
        return encoder.getTurretAngle() - ShooterTuning.turretZeroOffsetDeg;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public boolean flywheelReady() {
        return targetRPM > 0
                && Math.abs(RPM - targetRPM) <= targetRPM * ShooterTuning.flywheelReadyPercent / 100.0;
    }

    @Override
    public void execute() {
        long start = System.nanoTime();
        ranTargeting = false;
        applyTuning();
        long tEnc = LoopProfiler.t();
        encoder.UpdatePosition();
        LoopProfiler.add(LoopProfiler.SH_ENCODER, tEnc);

        double dt = Math.min(0.1, loopTimer.seconds());
        loopTimer.reset();

        long tFilt = LoopProfiler.t();
        inputFilter.update(
                OdoMetry.getXVelocity() / 100,
                OdoMetry.getYVelocity() / 100,
                OdoMetry.getHeadingVelocityDeg(),
                encoder.getVelocity(),
                OdoMetry.getXAcceleration() / 100,
                OdoMetry.getYAcceleration() / 100,
                OdoMetry.getHeadingAccelerationDeg(),
                dt
        );
        LoopProfiler.add(LoopProfiler.SH_FILTER, tFilt);

        long tFly = LoopProfiler.t();
        flywheelTicksPerSecond = shooterMotor.getVelocity();
        LoopProfiler.add(LoopProfiler.SH_FLY_READ, tFly);
        double rawRpm = flywheelTicksPerSecond / Math.max(1, ShooterTuning.flywheelTicksPerRev) * 60;
        double filter = Math.max(0.01, Math.min(1, ShooterTuning.flywheelRpmFilter));
        RPM += filter * (rawRpm - RPM);
        if (ShotControlTuning.shooterMotorReversed != appliedReversed) applyMotorDirection();
        if (ShotControlTuning.shooterBrakeOnZero != appliedBrake) applyBrake();
        flywheelBackwards = flywheelPower > 0.3 && RPM < -300;

        if (targeting && turretDebugMode == TurretDebugMode.CLOSED_LOOP) {
            turretDebugMode = TurretDebugMode.OFF;
        }

        if (turretDebugMode == TurretDebugMode.MANUAL) {
            // set-position servos have no 'power': the stick moves the target (DualServoTurret.MANUAL_DEG_PER_SEC at full stick)
            turretController.nudge(manualTurretPower, dt);
            stopFlywheel();

        } else if (turretDebugMode == TurretDebugMode.CLOSED_LOOP) {
            stopFlywheel();

        } else if (manualShot) {
            // RAW SHOOTER TEST (ManualShotTest): the flywheel holds manualRpm, the turret is held straight forward (0), the hood is
            // set by hand (ShotControlTuning.hoodDebug). No aiming, no model, no fire gate.
            targetRPM = Math.max(0, manualRpm);
            turretController.setTarget(0.0, 1.0, false);
            long tFw = LoopProfiler.t();
            flywheelPower = flywheel.update(targetRPM, RPM, dt);
            shooterMotor.update(flywheelPower);
            if (secondMotorOn) shooterMotor2.update(flywheelPower);
            LoopProfiler.add(LoopProfiler.SH_FLY_WRITE, tFw);
            lastTurretCmd = Double.NaN;
            reduced.reset();
            reducedActive = false;
            reducedWasActive = false;

        } else if (targeting) {
            ranTargeting = true;
            reducedActive = reduced.hasModel();
            if (reducedActive) {
                runReducedShot();
            } else {                       // no model: nothing to aim with; wheel off, turret not driven (status says why)
                targetRPM = 0;
                turretController.stop();
            }
            reducedWasActive = reducedActive;

            long tFw = LoopProfiler.t();
            flywheelPower = flywheel.update(targetRPM, RPM, dt);
            shooterMotor.update(flywheelPower);
            if (secondMotorOn) shooterMotor2.update(flywheelPower);
            LoopProfiler.add(LoopProfiler.SH_FLY_WRITE, tFw);

        } else {
            stopFlywheel();
            turretController.stop();
            lastTurretCmd = Double.NaN;
            reduced.reset();
            reducedActive = false;
            reducedWasActive = false;
        }

        // ---- HOOD: hoodTargetDeg (from the shot solve) -> servo position -> servo, EVERY loop, in every mode ----
        if (!ranTargeting) trackHood();                // targeting off / turret test modes: the hood still follows the range
        double pos = underHoodServoPos(hoodTargetDeg);
        if (ShotControlTuning.hoodDebug) pos = ShotControlTuning.hoodDebugPos;          // gamepad2 Y: HOOD DEBUG (trimButtons)
        if (!Double.isNaN(pos)) {                       // NaN pose -> NaN solve: keep the last position
            hoodServoPos = pos;
            long tHood = LoopProfiler.t();
            int q = (int) Math.round(pos * 2000.0);          // the hub's 1 us resolution: an identical pulse is a wasted ~1.3 ms round trip
            if (q != lastHoodQ) {
                hoodRaw.setPosition(pos);
                lastHoodQ = q;
            }
            LoopProfiler.add(LoopProfiler.SH_HOOD_WRITE, tHood);
        }

        lastTurretDebugMode = turretDebugMode;

        long tTur = LoopProfiler.t();
        turretController.update();
        LoopProfiler.add(LoopProfiler.SH_TURRET_UPDATE, tTur);
        if (turretStatusTimer.seconds() > 0.5) {           // for the displays (ShotDebug "turret gains" line)
            turretStatusTimer.reset();
            turretTuneSource = turretController.statusLine();
        }

        ((OpModeEX) getOpMode()).profiler.recordDuration(LoopProfiler.TURRET, System.nanoTime() - start);
    }

    private void stopFlywheel() {
        targetRPM = 0;
        flywheelPower = Math.max(0, Math.min(1, manualFlywheelPower));
        flywheel.reset();
        long tFw = LoopProfiler.t();
        shooterMotor.update(flywheelPower);
        if (secondMotorOn) shooterMotor2.update(flywheelPower);
        LoopProfiler.add(LoopProfiler.SH_FLY_WRITE, tFw);
    }


    /**
     * REDUCED targeter path: the turret controller (DualServoTurret) and flywheel loop, with the rpm,
     * hood and turret set-points from the velocity-compensated aim table. Solves at ShotControlTuning.solvePeriodMs
     * (the turret's tuned command period); the fire gate is evaluated every loop.
     */
    private void applyReducedParams() {
        ReducedShotController.Params p = reduced.params;
        p.blueAlliance = ShotControlTuning.blueAlliance;
        p.pivotFromRobot = ShotControlTuning.pivotFromShooterTuning;
        p.pivotForwardM = ShooterTuning.turretAxisForwardMeters;
        p.pivotSidewaysM = ShooterTuning.turretAxisSidewaysMeters;
        p.useModelTurretLead = ShotControlTuning.useModelTurretLead;
        p.rpmScale = ShotControlTuning.rpmScale;
        p.angleOffsetDeg = ShotControlTuning.angleOffsetDeg;
        p.globalGoal = true;
        p.goalInsetCm = ShotControlTuning.goalInsetCm;
        p.goalTrimXcm = ShotControlTuning.goalTrimXcm;
        p.goalTrimYcm = ShotControlTuning.goalTrimYcm;
        p.turretScale = ShotControlTuning.turretScale > 0.5 ? ShotControlTuning.turretScale : 1.0;
        p.turretTrimDeg = ShotControlTuning.turretTrimDeg;
        p.hoodTrimDeg = ShotControlTuning.hoodTrimDeg;
        p.gateProtect = ShotControlTuning.gateProtect;
        p.gateTurRelTolDeg = ShotControlTuning.gateTurRelTolDeg;
        p.gateTurErrDeg = ShotControlTuning.gateTurErrDeg;
        p.gateTurRateCapDps = ShotControlTuning.gateTurRateCapDps;
        p.gateTargetGain = ShotControlTuning.gateTargetGain;
        p.gateTReleaseS = ShotControlTuning.gateTReleaseS;
        p.gateRpmTolRpm = ShotControlTuning.gateRpmTolRpm;
        p.gateRpmStaticRps = ShotControlTuning.gateRpmStaticRps;
        p.gateOmegaMaxDps = ShotControlTuning.gateOmegaMaxDps;
        p.gateAccelHoldIps2 = ShotControlTuning.gateAccelHoldIps2;
        p.mechLeadS = ShotControlTuning.mechDelayS;
        p.estimateAccel = ShotControlTuning.useAcceleration;
        p.accelTauS = ShotControlTuning.accelFilterS;
        p.accelMaxIps2 = ShotControlTuning.accelMaxIps2;
        p.gateLookEps = ShotControlTuning.gateLookEps;
        p.gateLookAhead = ShotControlTuning.gateLookAhead;
        p.gateWindowS = ShotControlTuning.gateWindowS;
        p.velCompScale = ShotControlTuning.velocityCompScale;
        p.accelCompScale = ShotControlTuning.accelCompScale;
        p.goalSideAuto = ShotControlTuning.goalSideAuto;
        p.goalForceFarCell = ShotControlTuning.goalForceFarCell;
        p.goalSideHysteresisIn = ShotControlTuning.goalSideHysteresisIn;
        p.driveIntentGain = ShotControlTuning.driveIntentGain;
        p.driveTauS = PathingValues.TAU_FWD;
        // battery wheel ceiling (R4): fraction x no-load x V/12; reads are slow, so every 0.5 s
        if (battery != null && batteryTimer.seconds() > 0.5) {
            batteryTimer.reset();
            long tBat = LoopProfiler.t();
            try {
                batteryVolts = battery.getVoltage();
            } catch (Throwable t) {
                batteryVolts = 0.0;
            }
            LoopProfiler.add(LoopProfiler.BATTERY_READ, tBat);
        }
        p.rpmMaxCeiling = ShotControlTuning.rpmMaxFromBattery && batteryVolts > 6.0
                ? ShotControlTuning.rpmMaxNoLoadFraction * ShotControlTuning.wheelNoLoadRpmAt12V * batteryVolts / 12.0
                : 0.0;
        p.detectShotsFromRpm = ShotControlTuning.detectShotsFromRpm;
        p.detectDropFraction = ShotControlTuning.detectDropFraction;
        p.detectMinDropRpm = ShotControlTuning.detectMinDropRpm;
        p.burstResetS = ShotControlTuning.burstResetS;
    }

    private void solveReduced(double now) {
        long tSolve = LoopProfiler.t();
        reduced.solve(now,
                OdoMetry.X(), OdoMetry.Y(), OdoMetry.Heading(),
                inputFilter.velocityX(), inputFilter.velocityY(),
                inputFilter.headingRate(),
                inputFilter.accelerationX(), inputFilter.accelerationY());
        plannerMs = reduced.solveNanos / 1e6;
        LoopProfiler.add(LoopProfiler.SH_SOLVE, tSolve);
    }

    /** Targeting OFF: the hood still follows the range (solve only; wheel and turret untouched). */
    private void trackHood() {
        if (!reduced.hasModel() || reducedSolveTimer.milliseconds() < ShotControlTuning.solvePeriodMs) return;
        reducedSolveTimer.reset();
        applyReducedParams();
        solveReduced(reducedClock.seconds());
        hoodTargetDeg = reduced.hoodDeg;
    }

    private void runReducedShot() {
        applyReducedParams();
        double now = reducedClock.seconds();
        if (!reducedWasActive || reducedSolveTimer.milliseconds() >= ShotControlTuning.solvePeriodMs) {
            reducedSolveTimer.reset();
            solveReduced(now);
            // infeasible states still get a defined tracking command (nearest feasible node), so always apply it
            targetRPM = reduced.rpmCmd;
            if (forceRpm > 0.0) targetRPM = forceRpm;                       // ShotTuner slip-check shot (5700 rpm, hood 0)
            double turCmd = reduced.turretJavaDeg + ShooterTuning.turretZeroOffsetDeg;
            boolean still = Math.hypot(inputFilter.velocityX(), inputFilter.velocityY()) * 39.37 < ShotControlTuning.turretHoldMaxSpeedIps
                    && Math.abs(inputFilter.headingRate()) < ShotControlTuning.turretHoldMaxYawDps;
            double step = Double.isNaN(lastTurretCmd) ? 1e9 : Math.abs(((turCmd - lastTurretCmd + 540.0) % 360.0) - 180.0);
            if (still && step <= ShotControlTuning.turretHoldBandDeg) turCmd = lastTurretCmd;   // hold: ignore sub-band noise
            lastTurretCmd = turCmd;
            // lead the command by the turret's measured lag (see ShotControlTuning.turretDelayS); the hold test above used the unled value
            if (ShotControlTuning.turretDelayS > 0.0 && !still) {
                double leadS = ShotControlTuning.turretDelayS + 0.5e-3 * ShotControlTuning.solvePeriodMs;
                double m = ShotControlTuning.turretLeadMaxDeg;
                turCmd += Math.max(-m, Math.min(m, reduced.turCmdRate * leadS));
            }
            turretController.setTarget(turCmd, 1.0, false);
            hoodTargetDeg = Double.isNaN(forceHoodDeg) ? reduced.hoodDeg : forceHoodDeg;
        }
        reduced.sense(now, RPM, getTurretAimDeg(), encoder.getVelocity(), OdoMetry.getHeadingVelocityDeg());
    }

    /** Driver asks for a shot: opens the reduced fire gate's window (the deadline fires a feasible solve; see ShotHold). */
    public void requestReducedShot() {
        reduced.requestShot(reducedClock.seconds());
    }

    /** The feed started (a ball is on its way): burst bookkeeping of the reduced controller, ends the request window. */
    public void notifyReducedShot() {
        reduced.notifyShot(reducedClock.seconds());
    }

    /** Seconds on the reduced controller's clock (the same one requestReducedShot / sense use). */
    public double reducedSeconds() {
        return reducedClock.seconds();
    }

    /** Hood travel (hoodMinDeg..hoodMaxDeg) -> servo position 0..1 (ShotControlTuning.hoodBottomPos at the lower stop, hoodTopPos at the upper). */
    public static double underHoodServoPos(double hoodTravelDeg) {
        double lo = ShotControlTuning.hoodMinDeg, hi = ShotControlTuning.hoodMaxDeg;
        double f = Math.max(0.0, Math.min(1.0, (hoodTravelDeg - lo) / (hi - lo)));
        return ShotControlTuning.hoodBottomPos + f * (ShotControlTuning.hoodTopPos - ShotControlTuning.hoodBottomPos);
    }

    /** Fire gate of the reduced controller (R4/R5 FireGate decision FIRE; false whenever it is not the active command
     *  source). Nothing in this class releases a ball: {@link ShotHold} turns it into a feed permission. */
    public boolean shotGateOpen() {
        return reducedActive && reduced.gateOpen;
    }
}

package org.firstinspires.ftc.teamcode.CommandBase.NewCode;

import com.acmerobotics.dashboard.config.Config;

/** Live-editable from FTC Dashboard while "Turret Dual Servo Test" runs. */
@Config
public class TurretDualServoTuning {
    /** Pulse width that Servo.setPosition 0 and 1 map to. Axon set-position spans 500..2500 us. */
    public static double pwmLowUs = 500;
    public static double pwmHighUs = 2500;

    // ---- mounting
    /**
     * Mounting position: INIT drives both servos here (servo 2 shifted by servo2OffsetDeg) and holds. Put the turret in
     * its middle, fit the horns, then press A. The shift puts the two dead zones servo2OffsetDeg apart.
     * USE 90..170, NOT 15: the unusable arcs are about 8 deg wide, so 15 deg apart leaves 4 deg between them and no room
     * for error. A horn fitted one spline tooth off (up to +-7 deg) then stalls the turret; at 120 it does not matter.
     * Calibration cannot measure this offset (the encoder dies with its servo), so it is whatever the horn really is.
     */
    public static double midPosition = 0.5;
    public static double servo2OffsetDeg = 120.0;
    /** Servo range assumed only to turn servo2OffsetDeg into a position shift. Calibration measures the real one. */
    public static double assumedRangeDeg = 355.0;
    /** A horn can be a tooth out: the separation check warns if this much error would leave no room. */
    public static double offsetToleranceDeg = 7.5;

    /**
     * Hand trim of each servo's zero (shaft deg), added on top of calibration. If the turret still jumps when control
     * passes from one servo to the other, the jump direction and size say how far a zero is out: nudge it by that.
     */
    public static double zeroTrim1Deg = 0.0;
    public static double zeroTrim2Deg = 0.0;

    // ---- command shaping (shaft degrees)
    /** Keep this far inside each servo's range end. */
    public static double marginDeg = 1.5;
    /** Fastest the commanded point moves toward the target (shaft deg/s). The servo is never sent the whole target at once. */
    public static double slewDegPerSec = 300.0;
    /** Most the commanded point may lead the real shaft while the encoder is alive. If the shaft lags this far the rate is cut. */
    public static double leashDeg = 30.0;
    /** Fastest the commanded point moves while the encoder is dead (shaft deg/s): about the 60 turret deg/s sweep. */
    public static double deadSlewDegPerSec = 150.0;
    public static double switchGainDeg = 0.5;
    /** A servo that was off comes back only this far inside its range (capped by what the dead-zone spacing allows). */
    public static double reenterMarginDeg = 8.0;

    // ---- encoder power (it is powered through its servo)
    /**
     * The servo that carries the encoder stays ON, following the shaft, whenever it can't carry the move but is still
     * inside its range. It only gains the last few degrees before its dead zone (the gap the command leads the shaft by),
     * so the encoder is blind a little less; it is switched off before its follow point reaches the end of its range
     * (clamped there it would fight the other servo). false = the old behaviour (switch it off early).
     */
    public static boolean followCarrier = true;
    public static double followLatencySeconds = 0.03;
    /** -1: use what calibration detected. 0: unknown (either servo off kills it), 1 or 2: that servo carries it, 3: never dies. */
    public static int encoderServo = -1;
    /**
     * After the encoder's servo comes back on, readings are ignored for this long, then 3 consecutive ones with a real
     * voltage must move the way the estimate moves. The logs show the encoder reading correctly 13-36 ms after its PWM
     * is back; the old 0.15 s plus a check that failed whenever the shaft moved kept it blind 0.15-0.3 s longer.
     */
    public static double encoderRecoverSeconds = 0.04;
    public static double encoderConfirmTolDeg = 4.0;
    public static int encoderConfirmLoops = 3;
    public static double encoderPlausibleDeg = 45.0;
    /** A consistent, powered reading further than encoderPlausibleDeg is believed anyway after this long (s). Was 1.5. */
    public static double encoderGiveUpSeconds = 0.3;
    /**
     * While the encoder is dead, estimate the shaft from the command using the servo lag learned while it was alive and
     * the lone-servo speed learned from earlier re-syncs (per direction). false = the old 'command minus the gap it had'.
     */
    /**
     * Learn the constant offset and speed lag between the command and the shaft from the encoder, and send the servos
     * the command that cancels them (see DualServoController.learnBias). Zero-trim hint: the logs show the shaft ~10 deg
     * below the command; the controller now learns that itself.
     * OFF since 2026-12-31: it took the servos' normal delay on the first aim for an offset, ran to its limit and left the
     * turret about 18 deg past the target (red's aim landed on the blue goal).
     */
    public static boolean learnBias = false;
    /**
     * Stick-slip control: ease the allowed command lead down while the shaft is stuck (sat still with the command 20-30
     * deg ahead, then surged and skipped a gear), raise it slowly, cut it when the shaft surges.
     */
    public static boolean dynamicLead = false;
    /** Learn and cancel the offset the lone servo (encoder's servo off) puts on the shaft (see DualServoController.learnLone). */
    public static boolean learnLoneOffset = false;
    public static double leashMinDeg = 6.0;
    public static double leashFallDegPerSec = 150.0;
    public static double leashRiseDegPerSec = 70.0;
    public static double stallSpeedRatio = 0.35;
    public static double burstSpeedRatio = 1.4;
    public static boolean learnServoModel = false;
    /** On a re-sync move the commanded point by the same error, so it keeps its lead over the real shaft. */
    public static boolean shiftCommandOnResync = false;
    /** A reading under this is a dead encoder (volts). */
    public static double encoderMinVolts = 0.05;

    // ---- travel and tests
    /** Turret travel limit for the tests (turret deg). Ignored when continuous is on. */
    public static double limitDeg = 140.0;
    public static double limitMaxDeg = 300.0;
    /** Allow the target to go past +-limitDeg (the cables must allow it). Needed for spin. */
    public static boolean continuous = false;
    /** Right bumper widens limitDeg by this much (turret deg, each side). */
    public static double extendStepDeg = 30.0;

    /** Set-position test: turret angles visited in order, then repeated. */
    public static String stepList = "0,60,-60,120,-120,30,0";
    public static double stepTolDeg = 1.0;
    public static double stepSettleSeconds = 0.2;
    public static double stepTimeoutSeconds = 4.0;
    public static double stepDwellSeconds = 0.5;

    /** Tracking test: sine around centre, or a constant spin (needs continuous). */
    public static double trackCentreDeg = 0.0;
    public static double trackAmpDeg = 60.0;
    public static double trackPeriodSeconds = 4.0;
    public static boolean trackSpin = false;
    public static double spinDegPerSec = 60.0;
    /** true: Y sweeps -limitDeg..+limitDeg (about trackCentreDeg) at trackSpeedDegPerSec; false: the sine above. */
    public static boolean trackToLimits = true;
    public static double trackSpeedDegPerSec = 60.0;
    /** D-pad right: the sweep goes this far past limitDeg and is not clamped. */
    public static double overrangeDeg = 30.0;

    /** Between tests keep both servos on and holding (the encoder stays alive). false = PWM off, turret free, encoder dead. */
    public static boolean idleHold = true;

    /** In-position gate threshold shown in telemetry (turret deg). */
    public static double gateTolDeg = 1.5;

    /** Calibration settle: a phase ends once the turret is slower than this for a moment, or after the maximum. */
    public static double calSettleMinSeconds = 0.6;
    public static double calSettleMaxSeconds = 2.5;
    public static double calStillTurretDegPerSec = 25.0;
}

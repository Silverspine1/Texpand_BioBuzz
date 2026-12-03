package org.firstinspires.ftc.teamcode.CommandBase.NewCode;

import com.acmerobotics.dashboard.config.Config;

/** Live-editable from FTC Dashboard while "Turret Dual Servo Test" runs. */
@Config
public class TurretDualServoTuning {
    /** Pulse width that Servo.setPosition 0 and 1 map to. Axon set-position spans 500..2500 us. */
    public static double pwmLowUs = 500;
    public static double pwmHighUs = 2500;

    /** Keep this far inside each servo's range end (deg), and at most this far ahead of the shaft (shaft deg). */
    public static double marginDeg = 3.0;
    public static double leashDeg = 120.0;
    public static double switchGainDeg = 0.5;

    /** Turret travel limit for the tests (turret deg). Ignored when continuous is on. */
    public static double limitDeg = 140.0;
    /** Allow the target to go past +-limitDeg (the cables must allow it). Needed for spin. */
    public static boolean continuous = false;
    /** Right bumper widens limitDeg by this much (turret deg, each side). */
    public static double extendStepDeg = 30.0;

    /** Set-position test: turret angles visited in order, then repeated. */
    public static String stepList = "0,60,-60,120,-120,30,0";
    public static double stepTolDeg = 1.0;
    public static double stepSettleSeconds = 0.2;
    public static double stepTimeoutSeconds = 3.0;
    public static double stepDwellSeconds = 0.5;

    /** Tracking test: sine around centre, or a constant spin (needs continuous). */
    public static double trackCentreDeg = 0.0;
    public static double trackAmpDeg = 60.0;
    public static double trackPeriodSeconds = 4.0;
    public static boolean trackSpin = false;
    /** true: Y sweeps -limitDeg..+limitDeg (about trackCentreDeg) at trackSpeedDegPerSec; false: the sine above. */
    public static boolean trackToLimits = true;
    public static double trackSpeedDegPerSec = 60.0;
    /** D-pad right: the sweep goes this far past limitDeg and is not clamped. */
    public static double overrangeDeg = 30.0;
    public static double spinDegPerSec = 60.0;

    /**
     * Mounting position: INIT drives both servos here (servo 2 shifted by servo2OffsetDeg) and holds. Put the turret in
     * its middle, fit the horns, then press A. The shift is what puts the two dead zones servo2OffsetDeg apart.
     */
    public static double midPosition = 0.5;
    public static double servo2OffsetDeg = 15.0;
    /** Servo range assumed only to turn servo2OffsetDeg into a position shift. Calibration measures the real one. */
    public static double assumedRangeDeg = 355.0;

    /**
     * The Axon encoder loses power when its servo's PWM is off. Which servo carries it: 1, 2, or 0 = not known (then
     * the encoder counts as lost whenever either servo is off). While it is lost the turret position is taken to be
     * the commanded point; the encoder is re-synced encoderRecoverSeconds after both are on again.
     */
    public static int encoderServo = 0;
    public static double encoderRecoverSeconds = 0.06;
    /** How fast the shaft is assumed to move (shaft deg/s) while the encoder is dead. Too high hands back early; too low is slow. */
    public static double assumedShaftSpeedDegPerSec = 0.0;
    /** While the encoder is dead the driving servo is sent the target itself, up to this far from the assumed shaft (shaft deg). */
    public static double deadLeashDeg = 1000.0;

    /** Between tests keep both servos on and holding (the encoder stays alive). false = PWM off, turret free, encoder dead. */
    public static boolean idleHold = true;

    /** In-position gate threshold shown in telemetry (turret deg). */
    public static double gateTolDeg = 1.5;

    /** Calibration: each servo is driven to 0.5 then 0.75 with the other off; the turret moves by up to calStepPos * range. */
    public static double calSettleMinSeconds = 0.6;
    public static double calSettleMaxSeconds = 2.5;
    public static double calStillTurretDegPerSec = 25.0;
}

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
    public static double spinDegPerSec = 60.0;

    /** Power-up pulse at init (and D-pad up): position and length. The servos twitch toward this position for a moment. */
    public static double wakePosition = 0.5;
    public static double wakeMillis = 100;
    /** Between tests hold the turret where it is. false = both servos' PWM off, turret free (the servo 5 V stays on). */
    public static boolean idleHold = false;

    /** In-position gate threshold shown in telemetry (turret deg). */
    public static double gateTolDeg = 1.5;

    /** Calibration: each servo is driven to 0.5 then 0.75 with the other off; the turret moves by up to calStepPos * range. */
    public static double calSettleMinSeconds = 0.8;
    public static double calSettleMaxSeconds = 4.0;
    public static double calStillTurretDegPerSec = 3.0;
}

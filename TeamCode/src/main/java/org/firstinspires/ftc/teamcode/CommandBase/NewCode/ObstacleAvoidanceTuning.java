package org.firstinspires.ftc.teamcode.CommandBase.NewCode;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Drivebase.ObstacleAvoidance;

/** Obstacle avoidance of the competition TeleOp (FTC Dashboard > Configuration > ObstacleAvoidanceTuning). cm, cm/s, cm/s^2. Not tuned on the robot yet. */
@Config
public class ObstacleAvoidanceTuning {
    /** Switch it on by itself after a successful AprilTag pose reset (gamepad1 X also toggles it). */
    public static boolean ON_AFTER_RESET = true;
    /** Robot speed at full stick, cm/s (measure it: drive flat out along the field and time it). */
    public static double MAX_SPEED_CM_S = 300.0;
    /** Braking assumed, cm/s^2: lower = it slows down earlier and more gently. */
    public static double DECEL_CM_S2 = 400.0;
    /** Approach speed still allowed at contact, cm/s. */
    public static double TOUCH_SPEED_CM_S = 30.0;
    /** Clearance kept around the truss / flowers, and around the walls, cm. */
    public static double MARGIN_CM = 4.0, WALL_MARGIN_CM = 1.0;
    /** Robot half length (along heading) and half width, cm. */
    public static double HALF_LEN_CM = 22.0, HALF_WID_CM = 16.0;
    /** Share of the removed speed pushed sideways around the truss (0 = only brake). */
    public static double STEER_TRUSS = 0.6;
    /** Height of the truss legs that count, inches (chassis top edge = 7.3). */
    public static double TRUSS_HEIGHT_IN = 7.3;

    public static void copyTo(ObstacleAvoidance a) {
        a.maxSpeed = Math.max(1.0, MAX_SPEED_CM_S);
        a.decel = Math.max(1.0, DECEL_CM_S2);
        a.touchSpeed = Math.max(0.0, TOUCH_SPEED_CM_S);
        a.marginCm = Math.max(0.0, MARGIN_CM);
        a.wallMarginCm = Math.max(0.0, WALL_MARGIN_CM);
        a.halfLenCm = HALF_LEN_CM;
        a.halfWidCm = HALF_WID_CM;
        a.steerTruss = Math.max(0.0, STEER_TRUSS);
        a.trussHeightIn = Math.max(0.5, Math.min(40.0, TRUSS_HEIGHT_IN));
    }
}

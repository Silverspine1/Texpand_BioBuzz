package org.firstinspires.ftc.teamcode.CommandBase.NewCode;

import com.acmerobotics.dashboard.config.Config;

/** Competition TeleOp tunables (FTC Dashboard > Configuration > CompetitionTuning). Vision settings are in VisionConfig, the ball chaser in VisionSubsystem. */
@Config
public class CompetitionTuning {
    /** true = the chaser leads with the FRONT intake (the camera is on the front now); false = the old back-intake behaviour (reverse into the balls). */
    public static boolean COLLECT_FRONT_INTAKE = true;

    /** Left stick pushed up past this (fraction of full) = apply the latency-compensated AprilTag pose reset every loop. */
    public static double RESET_STICK = 0.5;

    /** D-pad up / down: ShotControlTuning.rpmScale per press (real wheel rpm = model rpm x rpmScale), limited to the range below. */
    public static double RPM_SCALE_STEP = 0.005;
    public static double RPM_SCALE_MIN = 0.5, RPM_SCALE_MAX = 1.5;
    /** D-pad right / left: hood trim per press (deg), limited to +-HOOD_TRIM_MAX_DEG. */
    public static double HOOD_STEP_DEG = 0.25;
    public static double HOOD_TRIM_MAX_DEG = 10.0;

    /** The camera (optimizer mount BACK = robot x +214 mm, y -100 mm, yaw +30 deg): where it is and how wide it sees, for 'is this ball in view?'. */
    public static double CAM_FORWARD_CM = 21.4, CAM_LEFT_CM = -10.0, CAM_YAW_DEG = 30.0;
    public static double CAM_HALF_FOV_DEG = 55.0;
    public static double VIEW_MIN_CM = 20.0, VIEW_MAX_CM = 130.0;
}

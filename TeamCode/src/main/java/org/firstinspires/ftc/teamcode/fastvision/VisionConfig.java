package org.firstinspires.ftc.teamcode.fastvision;

import com.acmerobotics.dashboard.config.Config;

/**
 * Everything you can change in the vision test, in FTC Dashboard > Configuration > VisionConfig (edits apply live). Gamepad 1
 * shortcuts are in the OpMode's description (VisionTestTele). Only the values that matter are here.
 *
 * Camera naming: BACK = the end WITHOUT the flower descorer (x + side of the optimizer study), FRONT = the descorer end.
 */
@Config
public class VisionConfig {
    // ---------------------------------------------------------------- what runs
    /** 0 = ALL (balls + robots + AprilTags), 1 = BALLS, 2 = ROBOTS, 3 = APRILTAGS */
    public static int MODE = 0;
    /** Cores (worker threads) used by the vision, 1-3. The RC app and your loop keep the rest. */
    public static int CORES = 2;
    /** Cameras on the robot: 0 = BACK only (the current robot), 1 = FRONT only, 2 = BOTH. */
    public static int CAMERAS = 0;
    /** Show the per-stage timing, cells read, dropped frames, camera state. */
    public static boolean EXTRA_TELEMETRY = false;
    /** 0 = the real cameras, 1 = the simulated feed replay (frames pushed to /sdcard/FIRST/vision/, no cameras needed). */
    public static int FEED = 0;

    // ---------------------------------------------------------------- where the robot is
    /**
     * true = the three-wheel odometry gives the vision a pose prior (limits the search to the field, predicts the AprilTags,
     * tags then correct the odometry). false = vision only: no field limits, no AprilTags, positions are relative to the
     * START pose below.
     */
    public static boolean USE_ODOMETRY = true;
    /** Robot start pose in field inches (origin = field centre, x toward the blue wall, y away from the audience). */
    public static double START_X_IN = -50, START_Y_IN = -50, START_HEADING_DEG = 45;

    // ---------------------------------------------------------------- ball colour (OpenCV HSV: H 0-179, S and V 0-255)
    public static int BALL_H_LOW = 14, BALL_H_HIGH = 30, BALL_S_MIN = 145, BALL_V_MIN = 115;
    /** Robot detection: how far from the mat colour (brightness, 0-255) still counts as floor. Raise if the mat gives false robots. */
    public static int ROBOT_FLOOR_TOLERANCE = 26;

    // ---------------------------------------------------------------- camera
    public static String BACK_CAMERA_NAME = "Webcam 1";
    public static String FRONT_CAMERA_NAME = "Webcam 2";
    /**
     * true = the camera's own auto exposure and gain (what a PC shows; the default). false = manual EXPOSURE_MS and GAIN below.
     * Manual exposure longer than one frame (about 33 ms) lowers the camera frame rate: 100 ms = at most 10 fps, 500 ms = 2 fps.
     * Too short gives the dark picture. The supported range is shown in the telemetry (EXTRA_TELEMETRY).
     */
    public static boolean EXPOSURE_AUTO = true;
    public static double EXPOSURE_MS = 20, GAIN = 100;
    /** Capture size. The mounts were designed for 1280 x 960 (4:3); smaller 4:3 sizes work but see less far. */
    public static int CAPTURE_WIDTH = 1280, CAPTURE_HEIGHT = 960;
}

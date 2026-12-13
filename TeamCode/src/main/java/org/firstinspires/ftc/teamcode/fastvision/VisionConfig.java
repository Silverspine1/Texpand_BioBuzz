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
    /**
     * Also measure our HIVE rocker's angle from its colour outline (goal sensor, as the AUTO uses it): telemetry per camera, outline
     * drawn in cyan. Needs the pose (USE_ODOMETRY). GOAL_BLUE = the blue rocker is ours (false = red).
     */
    public static boolean GOAL = false, GOAL_BLUE = false;
    /** 0 = the real cameras, 1 = the simulated feed replay (frames pushed to /sdcard/FIRST/vision/, no cameras needed). */
    public static int FEED = 0;

    // ---------------------------------------------------------------- where the robot is
    /**
     * true = the three-wheel odometry gives the vision a pose prior (limits the search to the field, predicts the AprilTags,
     * tags then correct the odometry). false = vision only: no field limits, no AprilTags, positions are relative to the
     * START pose below.
     */
    public static boolean USE_ODOMETRY = true;
    /**
     * Robot start pose in the TEAM frame: X, Y in cm from the red audience-left corner (+X toward the back wall, +Y toward blue), heading
     * in degrees (0 = facing the back wall, growing toward +Y). Defaults = ShooterTuning.startXcm / startYcm / startHeadingDeg (the start
     * pose of Shot Tuner and Test_tele). Only used with odometry.
     */
    public static double START_X_CM = 21, START_Y_CM = 342, START_HEADING_DEG = 0;
    /**
     * How the AprilTags are used: 0 = AUTO (predict them from the pose when it is known; search the whole picture when there is no
     * pose, no odometry, or the pose is lost), 1 = always search the whole picture (the robot localises from the tags alone, even
     * with odometry: use it to test that), 2 = only predict from the pose (fastest, needs the pose).
     * Without odometry (USE_ODOMETRY off) the tags are searched in the whole picture whatever this says.
     */
    public static int TAG_MODE = 0;

    // ---------------------------------------------------------------- the field
    /**
     * true = the field you have: 4 mats across (x) by 6 mats long (y, the direction the HIVEs face), with a wall along one side of the
     * truss. false = the full 6 x 6 mat field. The robot detector uses this to know where the floor ends.
     */
    public static boolean PARTIAL_FIELD = true;
    /** Partial field: the wall runs along the truss at this Y (cm, team frame; 118.5 = 24 in left of the field centre line). */
    public static double PARTIAL_WALL_Y_CM = 118.5;
    /** Partial field: true = the wall is on the LOW-Y side of the truss (the field extends toward higher Y = toward blue), false = mirrored. */
    public static boolean PARTIAL_WALL_ON_LOW_Y = true;

    // ---------------------------------------------------------------- camera mount (live: edit in the Dashboard, applies within a frame)
    /** Where the camera really is, in the ROBOT frame: x forward, y LEFT, z up (mm); yaw + = turned toward the robot's left; pitch = down;
     *  roll + = picture turned clockwise seen from behind the camera. Defaults: the camera on the FRONT-LEFT corner, aimed 30 deg toward the
     *  middle (yaw -30). A wrong value here shifts / turns the robot position the tags give. LENS_F_PX = lens focal length in pixels at 1280
     *  wide (equidistant fisheye, 538 from the quoted FOVs). Only camera 0 (the one on the robot) is applied. */
    public static double CAM_X_MM = 214, CAM_Y_MM = 100, CAM_Z_MM = 165;
    public static double CAM_YAW_DEG = -30, CAM_PITCH_DEG = 13.0, CAM_ROLL_DEG = -42.5;
    public static double LENS_F_PX = 538;

    // ---------------------------------------------------------------- timestamped pose reset (VisionReset)
    /** Frames whose camera capture time is not known are treated as exposed this long before they arrived (ms). */
    public static double FRAME_LATENCY_MS = 60;
    /** A tag fix resets odometry only with at least this many tags agreeing, a joint fit under RESET_MAX_RMS_PX, ... */
    public static int RESET_MIN_TAGS = 2;
    /** The fit's rms only says how well the (assumed) lens model matches: it GROWS with more tags. Sanity limit only. */
    public static double RESET_MAX_RMS_PX = 10.0;
    /** What decides: the 1-sigma position error of the fit (cm) must be under this (more tags = smaller). */
    public static double RESET_MAX_SIGMA_CM = 15.0;
    /** ... a frame no older than this (ms) ... */
    public static double RESET_MAX_AGE_MS = 700;
    /** ... not smeared: blur (px) = focal * exposure * (speed / RESET_BLUR_RANGE_CM + turn rate); a typical tag distance (cm) ... */
    public static double RESET_MAX_BLUR_PX = 4.0, RESET_BLUR_RANGE_CM = 150;
    /** ... and, after the first reset (which may move anywhere), a correction no larger than this (cm). */
    public static double RESET_MAX_JUMP_CM = 250;
    /** Each accepted fix moves the odometry this fraction of the way (averages the noise while you hold the stick); a correction bigger
     *  than RESET_SNAP_CM, and the first one, snap the whole way. 1 = always snap. */
    public static double RESET_BLEND = 0.5, RESET_SNAP_CM = 25;

    // ---------------------------------------------------------------- what is drawn / saved
    /** Draw what the robot detector decided on the camera image: PURPLE = not floor (robot), BLUE = HIVE (known), YELLOW = ball. */
    public static boolean SHOW_ROBOT_MASK = true;
    /** Also draw the cells it calls floor (green). Heavy, only to check the floor colour model. */
    public static boolean SHOW_FLOOR_CELLS = false;
    /** Draw every AprilTag candidate the search tried (yellow = no code found, orange = decoded but disagrees, green = used). */
    public static boolean SHOW_TAG_DEBUG = true;
    /** Written into the file names and the notes of the saved images (gamepad1 BACK saves them): bright, dim, mixed, window ... */
    public static String LIGHTING_LABEL = "normal";
    /** Tick to save the images now (same as gamepad1 BACK); it unticks itself. */
    public static boolean SAVE_IMAGES_NOW = false;

    // ---------------------------------------------------------------- ball colour (OpenCV HSV: H 0-179, S and V 0-255)
    public static int BALL_H_LOW = 14, BALL_H_HIGH = 34, BALL_S_MIN = 120, BALL_V_MIN = 115;
    /** Lighting-adaptive balls: the brightness a ball needs is relative to the local background (BALL_V_MIN is then only the cap), so
     *  dim corners, a dark room or a beam of light each get their own threshold. BALL_V_FLOOR = sensor noise level. NEST / FILL: the
     *  smallest found-area over expected-area and found-area over bounding-box (percent) of a ball: perforated balls need low values. */
    public static boolean BALL_ADAPTIVE = true;
    public static int BALL_V_FLOOR = 24, BALL_NEST_MIN_PCT = 25, BALL_FILL_MIN_PCT = 30;
    /** Robot detection: how far from the mat colour (brightness, 0-255) still counts as floor. Raise if the mat gives false robots. */
    public static int ROBOT_FLOOR_TOLERANCE = 26;

    // ---------------------------------------------------------------- camera
    public static String BACK_CAMERA_NAME = "Webcam 1";
    public static String FRONT_CAMERA_NAME = "Webcam 2";
    /**
     * true = the camera's own auto exposure and gain. false = manual EXPOSURE_MS and GAIN below (the default: auto exposure gave the
     * dark picture on this camera under the SDK).
     * Manual exposure longer than one frame (about 33 ms) lowers the camera frame rate: 100 ms = at most 10 fps, 500 ms = 2 fps.
     * Too short gives the dark picture. The supported range is shown in the telemetry (EXTRA_TELEMETRY).
     */
    public static boolean EXPOSURE_AUTO = false;
    public static double EXPOSURE_MS = 20, GAIN = 100;
    /** Opt in before VisionRig starts. SVPRO IMX335 full stream, check Hub FPS and frame age before competition. */
    public static boolean HIGH_RES_RIG = false;
    /** Capture size. The mounts were designed for 1280 x 960 (4:3); smaller 4:3 sizes work but see less far. */
    public static int CAPTURE_WIDTH = 1280, CAPTURE_HEIGHT = 960;
}

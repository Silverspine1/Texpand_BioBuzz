package org.firstinspires.ftc.teamcode.fastvision;

/**
 * In-process Rust vision (libfastvision.so, source in native/fastvision): ball vision, robot detection, AprilTag pose for the
 * two HGM cameras (0 = BACK, 1 = FRONT). Computation only: pixels come in as Mat.dataAddr() pointers, results go out into a
 * caller-owned CV_64F Mat of at least OUT_LEN doubles (layout: native/fastvision/src/system.rs, decoded by {@link Result}).
 * No hardware access; a Rust panic returns -99 instead of killing the app.
 *
 * The native methods are bound to this class name and package: renaming or moving this file needs the same change in
 * native/fastvision/src/jni.rs.
 *
 * A handle may be used from several threads at once (different cameras in parallel; the two jobs of one frame -
 * {@link #processVision} and {@link #processTags} - in parallel).
 */
public final class FastVision {
    static {
        System.loadLibrary("fastvision");
    }

    /** Must equal OUT_LEN in native/fastvision/src/system.rs (the native side writes this many doubles). */
    public static final int OUT_LEN = 1700;
    /** configure() flags. NO_ODOM: the robot pose comes from the AprilTags alone (they are searched in the whole picture).
     *  GOAL: our HIVE rocker's angle from its alliance-coloured outline (runs in the vision job, needs the pose prior). */
    public static final int BALLS = 1, ROBOTS = 2, TAGS = 4, BENCH_NO_TAG_BACKOFF = 8, NO_PRIOR = 16, NO_ODOM = 32, GOAL = 64;
    /** setParam() ids. P_TAG_MODE: 0 auto, 1 always search the whole picture, 2 only predict from the pose. */
    public static final int P_BALL_H_LOW = 0, P_BALL_H_HIGH = 1, P_BALL_S_MIN = 2, P_BALL_V_MIN = 3, P_ROBOT_FLOOR_TOL = 4, P_TAG_MODE = 5;
    /** Goal setParam() ids: our alliance (0 red, 1 blue), colour S / V minimum, red hue window (wraps: h >= low or h <= high),
     *  blue hue window (OpenCV HSV), TIP rule: side threshold (deg), side frames, rate rule (deg/s), rate frames (0 = off),
     *  fit cost limit (x100), minimum our-colour cells. */
    /** Lighting-adaptive ball gates and the component size / fill gates (percent). */
    public static final int P_BALL_ADAPTIVE = 19, P_BALL_NEST_PCT = 20, P_BALL_FILL_PCT = 21, P_BALL_V_FLOOR = 22;
    public static final int P_GOAL_BLUE = 6, P_GOAL_S_MIN = 7, P_GOAL_V_MIN = 8, P_GOAL_RED_H_LOW = 9, P_GOAL_RED_H_HIGH = 10,
            P_GOAL_BLUE_H_LOW = 11, P_GOAL_BLUE_H_HIGH = 12, P_GOAL_SIDE_DEG = 13, P_GOAL_SIDE_FRAMES = 14, P_GOAL_RATE_DPS = 15,
            P_GOAL_RATE_FRAMES = 16, P_GOAL_MAX_COST_X100 = 17, P_GOAL_MIN_CELLS = 18;
    /** Why a frame gave no goal angle (Result.goalReason). */
    public static final String[] GOAL_REASONS = {"ok", "no pose", "out of view", "too few goal-coloured pixels", "poor fit",
            "view cannot tell the angle", "too close / too far", "off"};

    public static final String[] PROF_NAMES = {"spans", "balls: seed lattice", "balls: window fetch", "balls: runs", "balls: link",
            "balls: components+out", "robots: coarse", "robots: HIVE hull mask", "robots: frame mask", "robots: floor model",
            "robots: classify", "robots: column scan", "robots: group+box", "tags: lattice", "tags: resample",
            "tags: threshold+components", "tags: decode", "tags: pose solve", "tags: clusters tried (n)",
            "tags: patch pixels (n)", "balls: runs (n)", "robots: contacts (n)", "image cells read (n)", "tags: whole-picture search"};

    private FastVision() { }

    public static native long create(int w, int h);

    /** Only after every thread has stopped using the handle. */
    public static native void destroy(long handle);

    /** flags: BALLS | ROBOTS | TAGS | NO_PRIOR. hive*Tipped: the HIVE rocker state tag prediction starts from (0 = start state). */
    public static native int configure(long handle, int flags, int hiveRedTipped, int hiveBlueTipped);

    public static native int setParam(long handle, int id, double value);

    /** The field that exists, inches (x0 x1 y0 y1): a partial field has a wall along one side. */
    /** Camera mount (mm in the robot frame x forward / y left / z up, degrees) and lens focal length in px at 1280 wide (0 = keep). */
    public static native int setMount(long handle, int cam, double x, double y, double z, double yaw, double pitch, double roll, double fPx);

    public static native int setField(long handle, double x0, double x1, double y0, double y1);

    /**
     * What the robot detector decided for every lattice cell of the last frame of `cam`: out[0] = cell size in source pixels, then
     * (u, v, class) per cell: 1 floor, 2 NOT floor (the purple robot mask), 3 known element (HIVE), 4 ball. out holds 1 + 3 * capCells doubles.
     * Returns the number of cells.
     */
    public static native int debugCells(long handle, int cam, int includeFloor, long out, int capCells);

    public static native int resetLocalizer(long handle, double x, double y, double th);

    /** Goal TIP filter: start of a match. side = sign of our rocker's start angle (red starts at -30: -1, blue at +30: +1,
     *  0 = unknown). Clears the TIP count. */
    public static native int goalReset(long handle, int side);

    /** Start of a frame: odometry pose (field inches, rad) and capture time [s]. Then processVision and processTags. */
    public static native int begin(long handle, int cam, double ox, double oy, double oth, double tSec);

    /** Job 1: balls and robots. bpp 3 = RGB, 4 = RGBA. Returns 0 or a negative error code. */
    public static native int processVision(long handle, int cam, long img, int w, int h, int stride, int bpp, long out);

    /** Job 2: AprilTags + pose fix. */
    public static native int processTags(long handle, int cam, long img, int w, int h, int stride, int bpp, long out);

    /** Both jobs on the calling thread (benchmark). */
    public static native int process(long handle, int cam, long img, int w, int h, int stride, int bpp,
                                     double ox, double oy, double oth, double tSec, long out);

    /** Decoded frame result. Pixel coordinates are source-image pixels; field coordinates are inches. */
    public static final class Result {
        public int nBalls, nRobots, nTags;
        public boolean poseValid;
        public double poseX, poseY, poseTh, poseRmsPx;
        /** 1-sigma of the tag fix: x, y in inches, heading in radians (fit covariance scaled by the corner noise) */
        public double poseSxIn, poseSyIn, poseSthRad;
        public int poseTags;
        public double estX, estY, estTh, estSigma, fixes;
        /** Profiler slots (us per frame; names in {@link #PROF_NAMES}; entries ending (n) are counts). */
        public double[] prof = new double[24];
        public double totalUs, spansUs, gatherUs, ballsUs, robotsUs, tagsUs, activeCells, gridCells;
        public double[][] balls = new double[32][];   // u, v, radius px, range in, field x, field y, cluster size
        public double[][] robots = new double[8][];   // field x, field y, yaw, range, width, alliance, conf, box[16], n contacts, contacts
        public double[][] tags = new double[16][];    // id, ham, used, corners[8], centre[2]
        // ---- relative to the camera and debugging
        public double[][] ballRel = new double[32][];  // forward, left (inches from the camera, along the camera's ground direction)
        public double[][] robotRel = new double[8][];  // forward, left, distance
        public double[][] tagPose = new double[16][];  // the robot pose this tag alone gives: x, y, heading rad, rms px, valid
        public double[][] cands = new double[12][];    // tag-search blobs: status (1 no code, 2 decoded, 3 disagrees), id, ham, corners[8]
        public int nCands, tagMethod, blobs, tippedBits;
        public boolean priorValid, estValid;
        public double camYawDeg, globalSearchUs;
        /**
         * When the frame was exposed, System.nanoTime() clock (set by FastVisionRunner, not by the native decode). frameFromCamera = the
         * camera's own capture time; false = estimated from the arrival time minus VisionConfig.FRAME_LATENCY_MS (simulated feed).
         */
        public long frameNanos;
        public boolean frameFromCamera;
        // ---- goal (our HIVE rocker), vision job with the GOAL flag
        /** this frame: measured (ran), angle valid, angle (deg about the field x axis, red rests at -30, blue at +30), fit cost,
         *  contrast, our-colour cells, visible share, reason (GOAL_REASONS), time (us) */
        public boolean goalRan, goalValid;
        public double goalDeg = Double.NaN, goalCost, goalContrast, goalCells, goalVisible, goalUs;
        public int goalReason;
        /** TIP filter after this frame (both cameras): newest frame time, time of the newest valid angle, that angle, swing rate
         *  (deg/s, NaN = none), side (-1 / 0 / +1), TIPs counted, time of the last TIP (NaN = none). Times = camera frame clock (s). */
        public double goalFiltT = Double.NaN, goalFiltValidT = Double.NaN, goalFiltDeg = Double.NaN, goalRateDps = Double.NaN, goalTipT = Double.NaN;
        public int goalSide, goalTips;
        /** fitted outline in source pixels, 2 CELLs x 12 points x (u, v); NaN = unused */
        public double[] goalOutline = new double[48];

        public void decode(double[] o) {
            nBalls = (int) o[2];
            nRobots = (int) o[3];
            nTags = (int) o[4];
            poseValid = o[5] != 0;
            for (int k = 0; k < 24; k++) prof[k] = o[1100 + k];
            totalUs = o[6]; spansUs = o[7]; gatherUs = o[8]; ballsUs = o[9]; robotsUs = o[10]; tagsUs = o[11];
            activeCells = o[12]; gridCells = o[13];
            poseX = o[16]; poseY = o[17]; poseTh = o[18]; poseRmsPx = o[19]; poseTags = (int) o[23];
            poseSxIn = o[20]; poseSyIn = o[21]; poseSthRad = o[22];
            estX = o[24]; estY = o[25]; estTh = o[26]; estSigma = o[27]; fixes = o[28];
            tagMethod = (int) o[1560];
            nCands = (int) o[1561];
            blobs = (int) o[1562];
            priorValid = o[1563] != 0;
            estValid = o[1564] != 0;
            tippedBits = (int) o[1565];
            camYawDeg = o[1566];
            globalSearchUs = prof[23];
            goalRan = o[1567] != 0;
            goalValid = o[1568] != 0;
            goalDeg = o[1569];
            goalCost = o[1570];
            goalContrast = o[1571];
            goalCells = o[1572];
            goalVisible = o[1573];
            goalReason = (int) o[1574];
            goalUs = o[1575];
            goalFiltT = o[1580];
            goalFiltValidT = o[1581];
            goalFiltDeg = o[1582];
            goalRateDps = o[1584] != 0 ? o[1583] : Double.NaN;
            goalSide = (int) o[1585];
            goalTips = (int) o[1586];
            goalTipT = o[1587];
            System.arraycopy(o, 1600, goalOutline, 0, 48);
            for (int i = 0; i < nBalls; i++) {
                int p = 32 + i * 12;
                balls[i] = new double[]{o[p], o[p + 1], o[p + 2], o[p + 3], o[p + 6], o[p + 7], o[p + 8]};
                ballRel[i] = new double[]{o[1200 + 2 * i], o[1201 + 2 * i]};
            }
            for (int i = 0; i < nRobots; i++) robotRel[i] = new double[]{o[1264 + 3 * i], o[1265 + 3 * i], o[1266 + 3 * i]};
            for (int i = 0; i < nTags; i++) {
                int q = 1336 + i * 5;
                tagPose[i] = new double[]{o[q], o[q + 1], o[q + 2], o[q + 3], o[q + 4]};
            }
            for (int i = 0; i < nCands; i++) {
                int q = 1416 + i * 11;
                double[] c = new double[11];
                System.arraycopy(o, q, c, 0, 11);
                cands[i] = c;
            }
            for (int i = 0; i < nRobots; i++) {
                int p = 416 + i * 48;
                double[] r = new double[7 + 16 + 1 + 22];
                r[0] = o[p + 3]; r[1] = o[p + 4]; r[2] = o[p + 5]; r[3] = o[p + 1]; r[4] = o[p + 2]; r[5] = o[p + 6]; r[6] = o[p + 7];
                for (int k = 0; k < 16; k++) r[7 + k] = o[p + 8 + k];
                int nc = (int) Math.min(11, o[p + 46]);
                r[23] = nc;
                for (int k = 0; k < 2 * nc; k++) r[24 + k] = o[p + 24 + k];
                robots[i] = r;
            }
            for (int i = 0; i < nTags; i++) {
                int p = 800 + i * 20;
                double[] t = new double[3 + 8 + 2];
                t[0] = o[p]; t[1] = o[p + 1]; t[2] = o[p + 3];
                for (int k = 0; k < 8; k++) t[3 + k] = o[p + 4 + k];
                t[11] = o[p + 12]; t[12] = o[p + 13];
                tags[i] = t;
            }
        }

        /** Merge the tag job's result into the vision job's result of the same frame. */
        public void takeTags(Result t) {
            nTags = t.nTags;
            tags = t.tags;
            tagPose = t.tagPose;
            cands = t.cands;
            nCands = t.nCands;
            tagMethod = t.tagMethod;
            blobs = t.blobs;
            tippedBits = t.tippedBits;
            estValid = t.estValid;
            globalSearchUs = t.globalSearchUs;
            poseValid = t.poseValid;
            poseX = t.poseX; poseY = t.poseY; poseTh = t.poseTh; poseRmsPx = t.poseRmsPx; poseTags = t.poseTags;
            poseSxIn = t.poseSxIn; poseSyIn = t.poseSyIn; poseSthRad = t.poseSthRad;
            estX = t.estX; estY = t.estY; estTh = t.estTh; estSigma = t.estSigma; fixes = t.fixes;
            tagsUs = t.tagsUs;
            totalUs += t.totalUs;
            for (int k = 13; k < 20; k++) prof[k] = t.prof[k];
            prof[23] = t.prof[23];
        }
    }
}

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

    public static final int OUT_LEN = 1200;
    /** configure() flags */
    public static final int BALLS = 1, ROBOTS = 2, TAGS = 4, BENCH_NO_TAG_BACKOFF = 8, NO_PRIOR = 16;
    /** setParam() ids */
    public static final int P_BALL_H_LOW = 0, P_BALL_H_HIGH = 1, P_BALL_S_MIN = 2, P_BALL_V_MIN = 3, P_ROBOT_FLOOR_TOL = 4;

    public static final String[] PROF_NAMES = {"spans", "balls: seed lattice", "balls: window fetch", "balls: runs", "balls: link",
            "balls: components+out", "robots: coarse", "robots: HIVE hull mask", "robots: frame mask", "robots: floor model",
            "robots: classify", "robots: column scan", "robots: group+box", "tags: lattice", "tags: resample",
            "tags: threshold+components", "tags: decode", "tags: pose solve", "tags: clusters tried (n)",
            "tags: patch pixels (n)", "balls: runs (n)", "robots: contacts (n)", "image cells read (n)", "unused"};

    private FastVision() { }

    public static native long create(int w, int h);

    /** Only after every thread has stopped using the handle. */
    public static native void destroy(long handle);

    /** flags: BALLS | ROBOTS | TAGS | NO_PRIOR. hive*Tipped: the HIVE rocker state tag prediction starts from (0 = start state). */
    public static native int configure(long handle, int flags, int hiveRedTipped, int hiveBlueTipped);

    public static native int setParam(long handle, int id, double value);

    public static native int resetLocalizer(long handle, double x, double y, double th);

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
        public int poseTags;
        public double estX, estY, estTh, estSigma, fixes;
        /** Profiler slots (us per frame; names in {@link #PROF_NAMES}; entries ending (n) are counts). */
        public double[] prof = new double[24];
        public double totalUs, spansUs, gatherUs, ballsUs, robotsUs, tagsUs, activeCells, gridCells;
        public double[][] balls = new double[32][];   // u, v, radius px, range in, field x, field y, cluster size
        public double[][] robots = new double[8][];   // field x, field y, yaw, range, width, alliance, conf, box[16], n contacts, contacts
        public double[][] tags = new double[16][];    // id, ham, used, corners[8], centre[2]

        public void decode(double[] o) {
            nBalls = (int) o[2];
            nRobots = (int) o[3];
            nTags = (int) o[4];
            poseValid = o[5] != 0;
            for (int k = 0; k < 24; k++) prof[k] = o[1100 + k];
            totalUs = o[6]; spansUs = o[7]; gatherUs = o[8]; ballsUs = o[9]; robotsUs = o[10]; tagsUs = o[11];
            activeCells = o[12]; gridCells = o[13];
            poseX = o[16]; poseY = o[17]; poseTh = o[18]; poseRmsPx = o[19]; poseTags = (int) o[23];
            estX = o[24]; estY = o[25]; estTh = o[26]; estSigma = o[27]; fixes = o[28];
            for (int i = 0; i < nBalls; i++) {
                int p = 32 + i * 12;
                balls[i] = new double[]{o[p], o[p + 1], o[p + 2], o[p + 3], o[p + 6], o[p + 7], o[p + 8]};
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
            poseValid = t.poseValid;
            poseX = t.poseX; poseY = t.poseY; poseTh = t.poseTh; poseRmsPx = t.poseRmsPx; poseTags = t.poseTags;
            estX = t.estX; estY = t.estY; estTh = t.estTh; estSigma = t.estSigma; fixes = t.fixes;
            tagsUs = t.tagsUs;
            totalUs += t.totalUs;
            for (int k = 13; k < 20; k++) prof[k] = t.prof[k];
        }
    }
}

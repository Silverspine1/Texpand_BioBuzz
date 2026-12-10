package org.firstinspires.ftc.teamcode.fastvision;

import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;

import java.util.concurrent.atomic.AtomicLong;

/**
 * Runs the Rust vision on 1-3 worker threads ("cores"). Cameras hand in frames with {@link #submit}; only the NEWEST frame of
 * a camera is kept (an older one that was not started yet is dropped, so the vision never falls behind). Every frame is two
 * jobs - balls + robots, and AprilTags - that different workers can take at the same time; with two cameras the jobs of both
 * interleave. A camera has one frame in flight at a time.
 *
 * Results: {@link #latest}, rates and timing: {@link #stats}. Thread-safe.
 */
public final class FastVisionRunner {
    /** Rolling rate (events per second, 0.5 s windows). */
    public static final class Rate {
        private long n, t0 = System.nanoTime(), last = System.nanoTime();
        private volatile double fps;

        synchronized void tick() {
            n++;
            long now = System.nanoTime();
            last = now;
            if (now - t0 >= 500_000_000L) {
                fps = n * 1e9 / (now - t0);
                n = 0;
                t0 = now;
            }
        }

        public double get() {
            return System.nanoTime() - last > 1_500_000_000L ? 0 : fps;
        }
    }

    public static final class CamStats {
        public final Rate cameraFps = new Rate();   // frames arriving from the camera
        public final Rate visionFps = new Rate();   // frames the vision finished
        public volatile double latencyMs;           // frame arrival -> result
        public volatile double computeMs;           // sum of the job times of the last frame (all threads)
        public volatile long dropped, badSize, errors;
        /** Mean brightness (0-255) of the centre of the frame as delivered by the camera, and its format: tells a dark CAMERA from a dark display. */
        public volatile double meanLuma = Double.NaN;
        public volatile int frameCols, frameRows, frameChannels;
        private long frames;
        public volatile int lastError;
    }

    private static final class Slot {
        Mat pending, spare;
        double t;
        boolean active;
        long arrivedNs;
        boolean real;   // t is the camera's capture time on the System.nanoTime() clock
    }

    private static final class Ctx {
        int cam;
        Mat mat;
        double t;
        boolean real;
        long arrivedNs, startNs;
        boolean tagsPending, visionRan, tagsRan;
        int remaining;
        long computeNs;
        final Mat outV = new Mat(1, FastVision.OUT_LEN, CvType.CV_64FC1);
        final Mat outT = new Mat(1, FastVision.OUT_LEN, CvType.CV_64FC1);
    }

    private static final class Job {
        final Ctx ctx;
        final boolean tags;
        Job(Ctx c, boolean t) { ctx = c; tags = t; }
    }

    public final CamStats[] stats = {new CamStats(), new CamStats()};
    public final int w, h;
    private final long handle;
    private final Object lock = new Object();
    private final Slot[] slots = {new Slot(), new Slot()};
    private final Ctx[] inFlight = new Ctx[2];
    private final FastVision.Result[] latest = new FastVision.Result[2];
    private final Mat[] display = {new Mat(), new Mat()};
    private final long[] lastDisplayNs = new long[2];
    /** Full-opacity alpha plane for the display copy: camera frames can arrive with an alpha channel that is not 255, which a bitmap
     *  draws see-through (a dark picture over the Dashboard's dark background). The detection ignores alpha. */
    private final Mat opaque = new Mat(480, 640, CvType.CV_8UC1, new org.opencv.core.Scalar(255));

    private Thread[] workers = new Thread[0];
    private volatile boolean running;
    private int cores = 0;
    private int rr;

    /** The odometry pose (Rust frame: x in, y in, theta rad) at a camera frame's exposure time (System.nanoTime), or null = use the latest. */
    public interface PriorAt {
        double[] at(long frameNanos);
    }

    private volatile PriorAt priorAt;

    /** With a provider the vision gets the prior of the moment the frame was EXPOSED, not of the moment a worker picks it up. */
    public void setPriorProvider(PriorAt p) {
        priorAt = p;
    }

    // settings read by the workers
    private volatile double ox, oy, oth;
    private volatile boolean visionJob = true, tagsJob = true;
    private volatile boolean wantDisplay = true;
    private final AtomicLong busyNs = new AtomicLong();
    private long busyMarkNs = System.nanoTime(), busyMarkBusy;
    private volatile double utilisation;

    public FastVisionRunner(int w, int h) {
        this.w = w;
        this.h = h;
        handle = FastVision.create(w, h);
        if (handle == 0) throw new IllegalStateException("FastVision.create failed for " + w + "x" + h);
    }

    // ------------------------------------------------------------------ settings
    public void setOdometry(double xIn, double yIn, double thRad) {
        ox = xIn; oy = yIn; oth = thRad;
    }

    /** flags = FastVision.BALLS | ROBOTS | TAGS | NO_PRIOR | GOAL. */
    public void configure(int flags, boolean redTipped, boolean blueTipped) {
        FastVision.configure(handle, flags, redTipped ? 1 : 0, blueTipped ? 1 : 0);
        visionJob = (flags & (FastVision.BALLS | FastVision.ROBOTS | FastVision.GOAL)) != 0;
        tagsJob = (flags & FastVision.TAGS) != 0;   // without a pose prior the tags are searched in the whole picture
    }

    private final double[] appliedMount = new double[7];
    private boolean mountApplied;

    /** Pushes VisionConfig.CAM_* / LENS_F_PX to the native models of camera 0 when any of them changed (rebuilds them: ~0.1 s once). */
    public void syncMount() {
        double[] m = {VisionConfig.CAM_X_MM, VisionConfig.CAM_Y_MM, VisionConfig.CAM_Z_MM, VisionConfig.CAM_YAW_DEG, VisionConfig.CAM_PITCH_DEG,
                VisionConfig.CAM_ROLL_DEG, VisionConfig.LENS_F_PX};
        if (mountApplied && java.util.Arrays.equals(m, appliedMount)) return;
        FastVision.setMount(handle, 0, m[0], m[1], m[2], m[3], m[4], m[5], m[6]);
        System.arraycopy(m, 0, appliedMount, 0, 7);
        mountApplied = true;
    }

    public void setField(double x0, double x1, double y0, double y1) {
        FastVision.setField(handle, x0, x1, y0, y1);
    }

    // ------------------------------------------------------------------ debug views and saved frames
    private static final int DBG_CAP = 3000;
    private final Mat dbgMat = new Mat(1, 1 + 3 * DBG_CAP, CvType.CV_64FC1);
    private final double[] dbgBuf = new double[1 + 3 * DBG_CAP];

    /**
     * The robot detector's decision per lattice cell of the last frame of `cam`: [cellSizePx, u, v, class, u, v, class, ...] in source
     * pixels; class 1 floor, 2 NOT floor (purple), 3 known (HIVE), 4 ball. Empty array when there is nothing.
     */
    public synchronized double[] debugCells(int cam, boolean includeFloor) {
        int n = FastVision.debugCells(handle, cam, includeFloor ? 1 : 0, dbgMat.dataAddr(), DBG_CAP);
        if (n <= 0) return new double[0];
        dbgMat.get(0, 0, dbgBuf);
        double[] out = new double[1 + 3 * n];
        System.arraycopy(dbgBuf, 0, out, 0, out.length);
        return out;
    }

    /** A full-resolution frame kept for saving, with the result computed from it. */
    public static final class Saved {
        public Mat frame;
        public FastVision.Result result;
    }

    private final boolean[] saveReq = new boolean[2];
    private final Saved[] saved = new Saved[2];

    /** The next frame of `cam` is kept at full resolution (with its result); fetch it with {@link #takeSaved}. */
    public void requestSave(int cam) {
        synchronized (lock) {
            saveReq[cam] = true;
        }
    }

    public Saved takeSaved(int cam) {
        synchronized (lock) {
            Saved s = saved[cam];
            saved[cam] = null;
            return s;
        }
    }

    public void setParam(int id, double v) {
        FastVision.setParam(handle, id, v);
    }

    /** Goal TIP filter: start of a match (side = sign of our rocker's start angle, red -1, blue +1); clears the TIP count. */
    public void goalReset(int side) {
        synchronized (lock) {
            FastVision.goalReset(handle, side);
        }
    }

    /** Display copies cost a resize per frame (~150 ms apart); an AUTO that only needs numbers turns them off. */
    public void setDisplay(boolean on) {
        wantDisplay = on;
    }

    public void resetLocalizer(double x, double y, double th) {
        synchronized (lock) {
            FastVision.resetLocalizer(handle, x, y, th);
        }
    }

    /** Which cameras are expected to deliver frames (the others are ignored). */
    public void setActiveCameras(boolean back, boolean front) {
        synchronized (lock) {
            slots[0].active = back;
            slots[1].active = front;
        }
    }

    public void setCores(int n) {
        n = Math.max(1, Math.min(3, n));
        if (n == cores && running) return;
        stopWorkers();
        running = true;
        cores = n;
        workers = new Thread[n];
        for (int i = 0; i < n; i++) {
            workers[i] = new Thread(this::workerLoop, "fastvision-" + i);
            workers[i].setPriority(Thread.NORM_PRIORITY);
            workers[i].start();
        }
    }

    public int cores() {
        return cores;
    }

    private void stopWorkers() {
        running = false;
        synchronized (lock) {
            lock.notifyAll();
        }
        for (Thread t : workers) {
            try {
                t.join(2000);
            } catch (InterruptedException ignored) {
                Thread.currentThread().interrupt();
            }
        }
        workers = new Thread[0];
        // a frame that was in flight when the workers stopped is abandoned
        synchronized (lock) {
            for (int c = 0; c < 2; c++) {
                Ctx x = inFlight[c];
                if (x != null && x.mat != null) {
                    if (slots[c].spare == null) slots[c].spare = x.mat;
                }
                inFlight[c] = null;
            }
        }
    }

    public void close() {
        stopWorkers();
        FastVision.destroy(handle);
    }

    // ------------------------------------------------------------------ input
    /** Frame time unknown / simulated (see {@link #submit(int, Mat, double, boolean)}). */
    public void submit(int cam, Mat frame, double tSec) {
        submit(cam, frame, tSec, false);
    }

    /**
     * Called on the camera thread: copies the frame (RGBA or RGB, continuous or not) and keeps only the newest. realClock = tSec is the
     * camera's capture time on the System.nanoTime() clock (VisionPortal's captureTimeNanos); false = no usable time, the frame is
     * taken to have been exposed VisionConfig.FRAME_LATENCY_MS before it arrived.
     */
    public void submit(int cam, Mat frame, double tSec, boolean realClock) {
        syncMount();
        CamStats st = stats[cam];
        if (frame.cols() != w || frame.rows() != h) {
            st.badSize++;
            return;
        }
        int type = frame.type();
        Mat dst;
        synchronized (lock) {
            Slot s = slots[cam];
            if (!s.active) return;
            dst = s.spare;
            s.spare = null;
        }
        if (dst == null || dst.type() != type) dst = new Mat();
        frame.copyTo(dst);
        st.cameraFps.tick();
        st.frameCols = frame.cols();
        st.frameRows = frame.rows();
        st.frameChannels = frame.channels();
        if (++st.frames % 15 == 1) {
            org.opencv.core.Scalar m = org.opencv.core.Core.mean(frame.submat(h / 2 - 120, h / 2 + 120, w / 2 - 160, w / 2 + 160));
            st.meanLuma = (m.val[0] + m.val[1] + m.val[2]) / 3.0;
        }
        synchronized (lock) {
            Slot s = slots[cam];
            if (s.pending != null) {
                st.dropped++;
                if (s.spare == null) s.spare = s.pending;
            }
            s.pending = dst;
            s.t = tSec;
            s.real = realClock;
            s.arrivedNs = System.nanoTime();
            lock.notifyAll();
        }
    }

    // ------------------------------------------------------------------ output
    public FastVision.Result latest(int cam) {
        return latest[cam];
    }

    /** 0..1: how busy the workers were over the last second. */
    public double utilisation() {
        return utilisation;
    }

    /** Copy of the last processed frame, shrunk to 640 x 480 RGBA, for the Dashboard view; null if none yet. */
    public Mat displayCopy(int cam) {
        synchronized (display[cam]) {
            return display[cam].empty() ? null : display[cam].clone();
        }
    }

    /** Mean HSV (OpenCV scale) of the 24 x 24 pixel box at the picture centre of the last frame, or null. */
    public double[] centreHsv(int cam) {
        Mat d = displayCopy(cam);
        if (d == null) return null;
        Mat rgb = new Mat(), hsv = new Mat();
        Mat roi = d.submat(d.rows() / 2 - 12, d.rows() / 2 + 12, d.cols() / 2 - 12, d.cols() / 2 + 12);
        Imgproc.cvtColor(roi, rgb, Imgproc.COLOR_RGBA2RGB);
        Imgproc.cvtColor(rgb, hsv, Imgproc.COLOR_RGB2HSV);
        org.opencv.core.Scalar m = org.opencv.core.Core.mean(hsv);
        d.release();
        return new double[]{m.val[0], m.val[1], m.val[2]};
    }

    // ------------------------------------------------------------------ workers
    private Job next() throws InterruptedException {
        synchronized (lock) {
            while (running) {
                for (int c = 0; c < 2; c++) {
                    Ctx x = inFlight[c];
                    if (x != null && x.tagsPending) {
                        x.tagsPending = false;
                        return new Job(x, true);
                    }
                }
                for (int k = 0; k < 2; k++) {
                    int c = (rr + k) & 1;
                    Slot s = slots[c];
                    if (!s.active || s.pending == null || inFlight[c] != null) continue;
                    boolean v = visionJob, t = tagsJob;
                    if (!v && !t) {
                        // nothing to compute (e.g. tags selected without a pose prior): recycle the frame
                        if (s.spare == null) s.spare = s.pending;
                        s.pending = null;
                        continue;
                    }
                    rr = c + 1;
                    Ctx x = new Ctx();
                    x.cam = c;
                    x.mat = s.pending;
                    s.pending = null;
                    x.t = s.t;
                    x.real = s.real;
                    x.arrivedNs = s.arrivedNs;
                    x.startNs = System.nanoTime();
                    x.remaining = (v ? 1 : 0) + (t ? 1 : 0);
                    double[] pr = null;
                    PriorAt pa = priorAt;
                    if (pa != null) {
                        try {
                            pr = pa.at(frameNanosOf(x));
                        } catch (RuntimeException ignored) {
                            pr = null;
                        }
                    }
                    if (pr != null) FastVision.begin(handle, c, pr[0], pr[1], pr[2], x.t);
                    else FastVision.begin(handle, c, ox, oy, oth, x.t);
                    inFlight[c] = x;
                    if (v && t) {
                        x.tagsPending = true;
                        x.visionRan = true;
                        x.tagsRan = true;
                        return new Job(x, false);
                    }
                    x.visionRan = v;
                    x.tagsRan = t;
                    return new Job(x, t);
                }
                lock.wait(5);
            }
        }
        return null;
    }

    /** Exposure time of a frame on the System.nanoTime() clock: the camera's capture time, else arrival minus the latency guess. */
    private static long frameNanosOf(Ctx x) {
        if (x.real) {
            long cap = Math.round(x.t * 1e9);
            long age = System.nanoTime() - cap;
            if (age > -50_000_000L && age < 5_000_000_000L) return cap;    // a sane capture time on our clock
        }
        return x.arrivedNs - Math.round(VisionConfig.FRAME_LATENCY_MS * 1e6);
    }

    private void workerLoop() {
        while (running) {
            Job j;
            try {
                j = next();
            } catch (InterruptedException e) {
                return;
            }
            if (j == null) continue;
            Ctx x = j.ctx;
            long a = System.nanoTime();
            int rc;
            Mat m = x.mat;
            int bpp = m.channels();
            int stride = (int) (m.step1() * m.elemSize1());
            if (j.tags) rc = FastVision.processTags(handle, x.cam, m.dataAddr(), w, h, stride, bpp, x.outT.dataAddr());
            else rc = FastVision.processVision(handle, x.cam, m.dataAddr(), w, h, stride, bpp, x.outV.dataAddr());
            long dur = System.nanoTime() - a;
            busyNs.addAndGet(dur);
            boolean last;
            synchronized (lock) {
                x.computeNs += dur;
                if (rc != 0) {
                    stats[x.cam].errors++;
                    stats[x.cam].lastError = rc;
                }
                x.remaining--;
                last = x.remaining == 0;
            }
            if (last) finishFrame(x);
        }
    }

    private void finishFrame(Ctx x) {
        FastVision.Result rv = new FastVision.Result();
        double[] bufV = new double[FastVision.OUT_LEN], bufT = new double[FastVision.OUT_LEN];
        if (x.visionRan) {
            x.outV.get(0, 0, bufV);
            rv.decode(bufV);
        }
        if (x.tagsRan) {
            FastVision.Result rt = new FastVision.Result();
            x.outT.get(0, 0, bufT);
            rt.decode(bufT);
            if (x.visionRan) rv.takeTags(rt);
            else rv = rt;
        }
        long now = System.nanoTime();
        int c = x.cam;
        rv.frameNanos = frameNanosOf(x);
        rv.frameFromCamera = x.real && Math.abs(rv.frameNanos - Math.round(x.t * 1e9)) < 1000;
        if (wantDisplay && now - lastDisplayNs[c] > 150_000_000L) {
            lastDisplayNs[c] = now;
            synchronized (display[c]) {
                Imgproc.resize(x.mat, display[c], new Size(640, 480), 0, 0, Imgproc.INTER_AREA);
                if (display[c].channels() == 3) Imgproc.cvtColor(display[c], display[c], Imgproc.COLOR_RGB2RGBA);
                org.opencv.core.Core.insertChannel(opaque, display[c], 3);
            }
        }
        boolean wantSave;
        synchronized (lock) {
            wantSave = saveReq[c];
            saveReq[c] = false;
        }
        if (wantSave) {
            Saved s = new Saved();
            s.frame = x.mat.clone();
            s.result = rv;
            synchronized (lock) {
                saved[c] = s;
            }
        }
        synchronized (lock) {
            latest[c] = rv;
            CamStats st = stats[c];
            st.visionFps.tick();
            st.latencyMs = (now - x.arrivedNs) * 1e-6;
            st.computeMs = x.computeNs * 1e-6;
            if (slots[c].spare == null) slots[c].spare = x.mat;
            x.mat = null;
            inFlight[c] = null;
            long busy = busyNs.get();
            if (now - busyMarkNs > 1_000_000_000L) {
                utilisation = Math.min(1.0, (busy - busyMarkBusy) / (double) ((now - busyMarkNs) * Math.max(cores, 1)));
                busyMarkNs = now;
                busyMarkBusy = busy;
            }
            lock.notifyAll();
        }
    }
}

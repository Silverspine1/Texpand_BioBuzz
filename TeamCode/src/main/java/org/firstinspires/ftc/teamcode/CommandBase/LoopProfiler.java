package org.firstinspires.ftc.teamcode.CommandBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Arrays;

/**
 * Loop-time profiler: where does each loop() spend its time? Zero allocation in the loop.
 * <p>
 * Every loop gets one sample per phase (0 when the phase did not run that loop; durations that are recorded several times in
 * a loop, e.g. every servo write, are summed). Besides the time INSIDE loop() it measures the PERIOD (start of one loop() to
 * the start of the next, which is what the turret experiences as its update rate) and the OUTSIDE time (period minus the time
 * inside loop(): the SDK, the automatic telemetry transmission, garbage collection). {@link LoopLog} writes the statistics and
 * the worst loops to /sdcard/FIRST/logs/loop_log.csv, appending on every run.
 * <p>
 * Use from anywhere: {@code long t = LoopProfiler.t(); servo.setPosition(p); LoopProfiler.add(LoopProfiler.TUR_SERVO_WRITE, t);}
 * (does nothing when no profiler is active). Other programs: {@link LoopTrack}.
 */
public class LoopProfiler {

    // ── Phase indices (OpModeEX loop) ───────────────────────────
    public static final int BULK_CACHE_CLEAR = 0;
    public static final int GAMEPAD_COPY = 1;
    public static final int SCHEDULER_EXECUTE = 2;
    public static final int LOOP_EX = 3;
    public static final int TELEMETRY = 4;
    public static final int TOTAL_LOOP = 5;

    // --- Subsystem Sub-Phases ---
    public static final int DRIVE_BASE = 6;
    public static final int ODOMETRY = 7;
    public static final int TURRET = 8;
    public static final int INTAKE = 9;
    public static final int APRIL_TAG = 10;

    // --- timing around the loop ---
    /** Start of this loop() minus the start of the previous one. */
    public static final int LOOP_PERIOD = 11;
    /** Part of the period spent outside loop(): SDK work, the automatic telemetry send, garbage collection. */
    public static final int OUTSIDE_LOOP = 12;

    // --- every subsystem's execute() as the scheduler runs it ---
    public static final int SCHED_ODOMETRY = 13;
    public static final int SCHED_TRANSFER = 14;
    public static final int SCHED_INTAKE = 15;
    public static final int SCHED_SHOOTER = 16;
    public static final int SCHED_DRIVE = 17;
    public static final int SCHED_VISION = 18;

    // --- inside the shooter subsystem ---
    public static final int SH_ENCODER = 19;
    public static final int SH_FILTER = 20;
    public static final int SH_FLY_READ = 21;
    public static final int SH_SOLVE = 22;
    public static final int SH_FLY_WRITE = 23;
    public static final int SH_HOOD_WRITE = 24;
    public static final int SH_TURRET_UPDATE = 25;

    // --- inside the turret controller ---
    public static final int TUR_ENCODER = 26;
    public static final int TUR_STEP = 27;
    public static final int TUR_SERVO_WRITE = 28;
    public static final int TUR_LOG = 29;

    // --- other hardware / bookkeeping ---
    public static final int ODO_PINPOINT = 30;
    public static final int DRV_MOTOR_WRITE = 31;
    public static final int TELE_BUILD = 32;
    public static final int PATHLOG_WRITE = 33;
    public static final int BATTERY_READ = 34;

    private static final int FIXED_COUNT = 35;
    public static final int MAX_PHASES = 64;

    private static final String[] NAMES = new String[MAX_PHASES];

    static {
        String[] f = {
                "bulkCacheClear", "gamepadCopy", "schedulerExec", "loopEX", "profilerTelemetry", "totalLoop_inside",
                "sub_Drive", "sub_Odo", "sub_Turret_shooterExec", "sub_Intake", "sub_Limelight",
                "loopPeriod_startToStart", "outsideLoop_sdk_telemetrySend",
                "sched_odometry", "sched_transfer", "sched_intake", "sched_shooter", "sched_drive", "sched_vision",
                "sh_encoderRead", "sh_inputFilter", "sh_flywheelVelRead", "sh_plannerSolve", "sh_flywheelWrite", "sh_hoodWrite", "sh_turretUpdate",
                "tur_encoderRead", "tur_controllerStep", "tur_servoWrite", "tur_log",
                "odo_pinpointUpdate", "drv_motorWrite", "tele_build", "pathlog_write", "battery_read"};
        System.arraycopy(f, 0, NAMES, 0, f.length);
    }

    /** The profiler of the running OpMode (set by {@link LoopLog#begin}); lets code without an OpMode reference record. */
    private static volatile LoopProfiler active;

    public static LoopProfiler active() {
        return active;
    }

    static void setActive(LoopProfiler p) {
        active = p;
    }

    /** nanoTime, to pair with {@link #add}. */
    public static long t() {
        return System.nanoTime();
    }

    /** Adds (now - startNs) to a phase of the active profiler (nothing happens without one). */
    public static void add(int phase, long startNs) {
        LoopProfiler p = active;
        if (p != null) p.recordDuration(phase, System.nanoTime() - startNs);
    }

    // ── Configuration ──────────────────────────────────────────
    static final int BUFFER_SIZE = 1000;
    private static final long PRINT_INTERVAL_NS = 30_000_000_000L; // 30 s
    private static final long TELEM_INTERVAL_NS = 200_000_000L; // 5 Hz
    /** Phases shown on the telemetry line (the loop itself); the rest only in the log. */
    private static final int TELEMETRY_PHASES = 13;

    // ── per-phase data ─────────────────────────────────────────
    private int count = FIXED_COUNT;
    private final String[] names = NAMES.clone();   // fixed names + the ones registered by this profiler
    final long[][] ring = new long[MAX_PHASES][BUFFER_SIZE];
    final long[] cur = new long[MAX_PHASES];          // this loop so far
    final int[] curCalls = new int[MAX_PHASES];
    final long[] sumNs = new long[MAX_PHASES];        // whole run
    final long[] maxNs = new long[MAX_PHASES];
    final long[] callSum = new long[MAX_PHASES];
    private final long[] beginNs = new long[MAX_PHASES];
    long loops;                                       // loops completed

    // ── Scratch array for percentile sorting (avoids allocation) ─
    private final long[] sortScratch = new long[BUFFER_SIZE];

    // ── Timing state ───────────────────────────────────────────
    private long phaseStartNs;
    private long totalLoopStartNs;
    private long lastLoopStartNs;
    private long lastInsideNs;
    private long lastPrintNs;
    private long lastTelemNs;
    private double lastInsideMs;

    // ── Stats cache (updated at print/telem interval) ──────────
    private final double[] cachedAvg = new double[MAX_PHASES];
    private final double[] cachedP50 = new double[MAX_PHASES];
    private final double[] cachedP95 = new double[MAX_PHASES];
    private final double[] cachedP99 = new double[MAX_PHASES];
    private final double[] cachedMax = new double[MAX_PHASES];

    private final StringBuilder sb = new StringBuilder(512);

    public LoopProfiler() {
        long now = System.nanoTime();
        lastPrintNs = now;
        lastTelemNs = now;
    }

    // ── registration of extra phases (programs that are not OpModeEX) ──
    public synchronized int register(String name) {
        for (int i = 0; i < count; i++) if (name.equals(names[i])) return i;
        if (count >= MAX_PHASES) return TOTAL_LOOP;
        names[count] = name;
        return count++;
    }

    public int phaseCount() {
        return count;
    }

    public String nameOf(int phase) {
        return names[phase];
    }

    // ── per loop ───────────────────────────────────────────────

    /** Call at the very start of loop() to begin totalLoop measurement. */
    public void startTotalLoop() {
        long now = System.nanoTime();
        if (lastLoopStartNs != 0) {
            long period = now - lastLoopStartNs;
            cur[LOOP_PERIOD] = period;
            curCalls[LOOP_PERIOD] = 1;
            cur[OUTSIDE_LOOP] = Math.max(0, period - lastInsideNs);
            curCalls[OUTSIDE_LOOP] = 1;
        }
        lastLoopStartNs = now;
        totalLoopStartNs = now;
    }

    /** Call at the very end of loop() to record totalLoop elapsed time. */
    public void endTotalLoop() {
        long inside = System.nanoTime() - totalLoopStartNs;
        lastInsideNs = inside;
        lastInsideMs = inside / 1e6;
        cur[TOTAL_LOOP] = inside;
        curCalls[TOTAL_LOOP] = 1;
        LoopLog.onLoopEnd(this);          // spike check, before the loop's values are committed
        int slot = (int) (loops % BUFFER_SIZE);
        for (int p = 0; p < count; p++) {
            long v = cur[p];
            ring[p][slot] = v;
            sumNs[p] += v;
            if (v > maxNs[p]) maxNs[p] = v;
            callSum[p] += curCalls[p];
            cur[p] = 0;
            curCalls[p] = 0;
        }
        loops++;
    }

    /** Duration of the last loop() body in ms. */
    public double lastInsideMs() {
        return lastInsideMs;
    }

    /** Call immediately before a phase begins (one phase at a time; use begin/end to nest). */
    public void startPhase() {
        phaseStartNs = System.nanoTime();
    }

    /** Call immediately after a phase ends; records the elapsed time. */
    public void endPhase(int phaseIndex) {
        recordDuration(phaseIndex, System.nanoTime() - phaseStartNs);
    }

    public void begin(int phase) {
        beginNs[phase] = System.nanoTime();
    }

    public void end(int phase) {
        recordDuration(phase, System.nanoTime() - beginNs[phase]);
    }

    /** Adds to a phase of the loop in progress (durations recorded several times in one loop are summed). */
    public void recordDuration(int phaseIndex, long durationNs) {
        cur[phaseIndex] += durationNs;
        curCalls[phaseIndex]++;
    }

    // ── Telemetry ──────────────────────────────────────────────

    /**
     * Call once per loop, after all phases are recorded.
     * Pushes the loop statistics to telemetry at ≤5 Hz (period, inside, outside) and
     * adds a full breakdown for one frame every 30 s.
     */
    public void update(Telemetry telemetry) {
        long now = System.nanoTime();

        if (now - lastTelemNs >= TELEM_INTERVAL_NS) {
            lastTelemNs = now;
            for (int i = 0; i < TELEMETRY_PHASES; i++) computeStats(i, (int) Math.min(loops, BUFFER_SIZE));

            telemetry.addData("Loop Hz (by period)",
                    "%.0f", cachedAvg[LOOP_PERIOD] > 0 ? 1_000_000_000.0 / cachedAvg[LOOP_PERIOD] : 0);
            telemetry.addData("Loop period ms (avg|p50|p95|max)",
                    "%.1f | %.1f | %.1f | %.1f",
                    cachedAvg[LOOP_PERIOD] / 1e6, cachedP50[LOOP_PERIOD] / 1e6, cachedP95[LOOP_PERIOD] / 1e6, cachedMax[LOOP_PERIOD] / 1e6);
            telemetry.addData("inside loop() ms (avg|p95|max) / outside avg",
                    "%.1f | %.1f | %.1f / %.1f",
                    cachedAvg[TOTAL_LOOP] / 1e6, cachedP95[TOTAL_LOOP] / 1e6, cachedMax[TOTAL_LOOP] / 1e6, cachedAvg[OUTSIDE_LOOP] / 1e6);
        }

        if (now - lastPrintNs >= PRINT_INTERVAL_NS) {
            lastPrintNs = now;
            for (int i = 0; i < TELEMETRY_PHASES; i++) {
                computeStats(i, (int) Math.min(loops, BUFFER_SIZE));
                telemetry.addData("Prof " + names[i],
                        "avg=%.2f p50=%.2f p95=%.2f p99=%.2f max=%.2f ms",
                        cachedAvg[i] / 1e6, cachedP50[i] / 1e6, cachedP95[i] / 1e6, cachedP99[i] / 1e6, cachedMax[i] / 1e6);
            }
        }
    }

    // ── Internal statistics computation ────────────────────────

    /** Statistics of the last n loops of a phase into the cached arrays (n up to BUFFER_SIZE). */
    void computeStats(int phaseIndex, int n) {
        n = (int) Math.min(n, Math.min(loops, BUFFER_SIZE));
        if (n <= 0) {
            cachedAvg[phaseIndex] = cachedP50[phaseIndex] = cachedP95[phaseIndex] = cachedP99[phaseIndex] = cachedMax[phaseIndex] = 0;
            return;
        }
        for (int k = 0; k < n; k++) {
            int idx = (int) ((loops - 1 - k) % BUFFER_SIZE);
            sortScratch[k] = ring[phaseIndex][idx];
        }
        Arrays.sort(sortScratch, 0, n);
        long sum = 0;
        for (int i = 0; i < n; i++) sum += sortScratch[i];
        cachedAvg[phaseIndex] = (double) sum / n;
        cachedP50[phaseIndex] = sortScratch[percentileIndex(n, 50)];
        cachedP95[phaseIndex] = sortScratch[percentileIndex(n, 95)];
        cachedP99[phaseIndex] = sortScratch[percentileIndex(n, 99)];
        cachedMax[phaseIndex] = sortScratch[n - 1];
    }

    /** Fraction of the last n loops in which the phase ran at all (value > 0), and the mean over only those loops [ns]. */
    double[] activity(int phaseIndex, int n) {
        n = (int) Math.min(n, Math.min(loops, BUFFER_SIZE));
        long sum = 0;
        int active = 0;
        for (int k = 0; k < n; k++) {
            long v = ring[phaseIndex][(int) ((loops - 1 - k) % BUFFER_SIZE)];
            if (v > 0) {
                active++;
                sum += v;
            }
        }
        return new double[]{n == 0 ? 0 : (double) active / n, active == 0 ? 0 : (double) sum / active};
    }

    double cAvg(int p) { return cachedAvg[p]; }
    double cP50(int p) { return cachedP50[p]; }
    double cP95(int p) { return cachedP95[p]; }
    double cP99(int p) { return cachedP99[p]; }
    double cMax(int p) { return cachedMax[p]; }

    private static int percentileIndex(int n, int percentile) {
        int idx = (int) Math.ceil(n * percentile / 100.0) - 1;
        return Math.max(0, Math.min(idx, n - 1));
    }

    @Override
    public String toString() {
        sb.setLength(0);
        sb.append("=== LoopProfiler Stats ===\n");
        sb.append(String.format("%-32s %8s %8s %8s %8s %8s\n", "Phase", "avg", "p50", "p95", "p99", "max"));
        for (int i = 0; i < count; i++) {
            if (sumNs[i] == 0) continue;
            computeStats(i, BUFFER_SIZE);
            sb.append(String.format("%-32s %7.2fms %7.2fms %7.2fms %7.2fms %7.2fms\n", names[i],
                    cachedAvg[i] / 1e6, cachedP50[i] / 1e6, cachedP95[i] / 1e6, cachedP99[i] / 1e6, cachedMax[i] / 1e6));
        }
        double hz = cachedAvg[LOOP_PERIOD] > 0 ? 1_000_000_000.0 / cachedAvg[LOOP_PERIOD] : 0;
        sb.append(String.format("Estimated Hz: %.0f\n", hz));
        return sb.toString();
    }
}

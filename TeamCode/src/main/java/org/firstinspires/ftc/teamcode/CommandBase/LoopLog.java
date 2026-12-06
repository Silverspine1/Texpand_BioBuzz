package org.firstinspires.ftc.teamcode.CommandBase;

import java.io.IOException;

/**
 * Append-only loop-time log: /sdcard/FIRST/logs/loop_log.csv ({@code adb pull /sdcard/FIRST/logs}). Every OpMode run adds to the end
 * of the file; read it with {@code tools/loop_log_report.py}.
 *
 * <pre>
 * run,opmode,t_s,kind,loop,phase,avg_ms,active_avg_ms,active_pct,p95_ms,p99_ms,max_ms,calls,note
 * </pre>
 * kinds:
 * <ul>
 * <li>RUN_START - one per run (opmode, time, settings); RUN_END - the run's totals follow as SUMMARY rows.</li>
 * <li>WINDOW - every LoopLogConfig.WINDOW_S seconds, one row per phase: avg over ALL loops of the window, avg and share of
 * the loops where it ran, p95 / p99 / max. Phase {@code _unaccounted} = loop() time that no phase explains,
 * {@code _summary} = loops and Hz of the window.</li>
 * <li>SPIKE - a loop (or a gap between loops) longer than LoopLogConfig.SPIKE_MS: every phase that took more than 0.2 ms in THAT
 * loop (avg_ms = this loop's value). This is where a slow loop is explained.</li>
 * <li>SUMMARY - whole-run averages, sorted by time (written at the end of the run).</li>
 * </ul>
 * The two numbers that matter for the turret: {@code loopPeriod_startToStart} (how often update() runs) and
 * {@code outsideLoop_sdk_telemetrySend} (time between loop() calls that is not yours: SDK, telemetry transmission, GC).
 */
public final class LoopLog {
    private LoopLog() { }

    static final String FILE = "loop_log.csv";
    static final String HEADER = "run,opmode,t_s,kind,loop,phase,avg_ms,active_avg_ms,active_pct,p95_ms,p99_ms,max_ms,calls,note";

    private static java.io.BufferedWriter out;
    private static LoopProfiler prof;
    private static String opmode = "none";
    private static int run;
    private static long t0Ns, windowStartNs;
    private static long windowStartLoop;
    private static int spikesInWindow;
    private static final StringBuilder sb = new StringBuilder(256);

    public static String opmodeName() {
        return opmode;
    }

    public static int runNumber() {
        return run;
    }

    /** Seconds since the run started. */
    public static double runSeconds() {
        return (System.nanoTime() - t0Ns) / 1e9;
    }

    /**
     * Start of an OpMode run: opens (appends to) the log and makes this profiler the active one.
     * {@code info} is free text for the RUN_START row (e.g. telemetry interval).
     */
    public static synchronized void begin(String opmodeName, LoopProfiler p, String info) {
        end();
        opmode = opmodeName == null ? "unknown" : opmodeName;
        prof = p;
        LoopProfiler.setActive(p);
        run = AppendLog.nextRunNumber();
        t0Ns = System.nanoTime();
        windowStartNs = t0Ns;
        windowStartLoop = p.loops;
        spikesInWindow = 0;
        TurretLog.runStarted(run, opmode);
        if (!LoopLogConfig.LOOP_LOG) return;
        AppendLog.Opened o = AppendLog.open(FILE, LoopLogConfig.MAX_LOG_MB);
        out = o.writer;
        if (out == null) return;
        try {
            if (o.isNew) out.write(HEADER + "\n");
            sb.setLength(0);
            sb.append(run).append(',').append(opmode).append(",0,RUN_START,,,,,,,,,,")
                    .append(AppendLog.stamp()).append(' ').append(info == null ? "" : info.replace(',', ';'))
                    .append(" windowS=").append(LoopLogConfig.WINDOW_S).append(" spikeMs=").append(LoopLogConfig.SPIKE_MS).append('\n');
            out.write(sb.toString());
            out.flush();
        } catch (IOException e) {
            out = null;
        }
    }

    /** Called by the profiler at the end of every loop, before the loop's values are committed. */
    static void onLoopEnd(LoopProfiler p) {
        if (out == null || p != prof) return;
        long now = System.nanoTime();
        double insideMs = p.cur[LoopProfiler.TOTAL_LOOP] / 1e6, periodMs = p.cur[LoopProfiler.LOOP_PERIOD] / 1e6;
        if ((insideMs > LoopLogConfig.SPIKE_MS || periodMs > LoopLogConfig.SPIKE_MS) && spikesInWindow < LoopLogConfig.SPIKES_PER_WINDOW) {
            spikesInWindow++;
            writeSpike(p, now);
        }
        if (now - windowStartNs >= (long) (LoopLogConfig.WINDOW_S * 1e9) && p.loops > windowStartLoop) {
            writeWindow(p, now);
            windowStartNs = now;
            windowStartLoop = p.loops;
            spikesInWindow = 0;
        }
    }

    private static void writeSpike(LoopProfiler p, long now) {
        try {
            double t = (now - t0Ns) / 1e9;
            for (int i = 0; i < p.phaseCount(); i++) {
                long v = p.cur[i];
                if (v < 200_000L && i != LoopProfiler.TOTAL_LOOP && i != LoopProfiler.LOOP_PERIOD) continue;
                row("SPIKE", t, p.loops, p.nameOf(i), v / 1e6, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, p.curCalls[i], "");
            }
            row("SPIKE", t, p.loops, "_unaccounted", unaccounted(p.cur) / 1e6, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, 0, "");
        } catch (IOException e) {
            out = null;
        }
    }

    /** loop() time that none of the top-level OpModeEX phases explains (inside - sum of the phases). */
    private static double unaccounted(long[] v) {
        long x = v[LoopProfiler.TOTAL_LOOP] - v[LoopProfiler.BULK_CACHE_CLEAR] - v[LoopProfiler.GAMEPAD_COPY] - v[LoopProfiler.SCHEDULER_EXECUTE]
                - v[LoopProfiler.LOOP_EX] - v[LoopProfiler.TELEMETRY];
        return Math.max(0, x);
    }

    private static void writeWindow(LoopProfiler p, long now) {
        try {
            double t = (now - t0Ns) / 1e9;
            int n = (int) Math.min(p.loops - windowStartLoop, LoopProfiler.BUFFER_SIZE);
            if (n <= 0) return;
            double secs = (now - windowStartNs) / 1e9;
            p.computeStats(LoopProfiler.LOOP_PERIOD, n);
            row("WINDOW", t, p.loops, "_summary", p.cAvg(LoopProfiler.LOOP_PERIOD) / 1e6, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, n,
                    "loops=" + n + " hz=" + (int) Math.round(n / secs) + " seconds=" + (int) Math.round(secs));
            for (int i = 0; i < p.phaseCount(); i++) {
                if (p.sumNs[i] == 0) continue;
                p.computeStats(i, n);
                double[] act = p.activity(i, n);
                row("WINDOW", t, p.loops, p.nameOf(i), p.cAvg(i) / 1e6, act[1] / 1e6, 100 * act[0], p.cP95(i) / 1e6, p.cP99(i) / 1e6, p.cMax(i) / 1e6, Double.NaN, "");
            }
            // unaccounted loop() time: average over the window from the committed samples
            double sumUn = 0;
            for (int k = 0; k < n; k++) {
                int idx = (int) ((p.loops - 1 - k) % LoopProfiler.BUFFER_SIZE);
                long x = p.ring[LoopProfiler.TOTAL_LOOP][idx] - p.ring[LoopProfiler.BULK_CACHE_CLEAR][idx] - p.ring[LoopProfiler.GAMEPAD_COPY][idx]
                        - p.ring[LoopProfiler.SCHEDULER_EXECUTE][idx] - p.ring[LoopProfiler.LOOP_EX][idx] - p.ring[LoopProfiler.TELEMETRY][idx];
                sumUn += Math.max(0, x);
            }
            row("WINDOW", t, p.loops, "_unaccounted", sumUn / n / 1e6, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, "");
            out.flush();
        } catch (IOException e) {
            out = null;
        }
    }

    /** End of the run: closes the log with the run's totals. */
    public static synchronized void end() {
        TurretLog.close();
        if (out != null && prof != null && prof.loops > 0) {
            try {
                double t = runSeconds();
                final LoopProfiler p = prof;
                long loops = p.loops;
                Integer[] order = new Integer[p.phaseCount()];
                for (int i = 0; i < order.length; i++) order[i] = i;
                java.util.Arrays.sort(order, (a, b) -> Long.compare(p.sumNs[b], p.sumNs[a]));
                double periodAvg = p.sumNs[LoopProfiler.LOOP_PERIOD] > 0 ? p.sumNs[LoopProfiler.LOOP_PERIOD] / (double) Math.max(1, loops - 1)
                        : p.sumNs[LoopProfiler.TOTAL_LOOP] / (double) loops;
                row("RUN_END", t, loops, "_summary", periodAvg / 1e6, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, loops,
                        "loops=" + loops + " hz=" + (int) Math.round(loops / Math.max(t, 1e-3)));
                for (int idx : order) {
                    if (p.sumNs[idx] == 0) continue;
                    double avg = p.sumNs[idx] / (double) loops;
                    row("SUMMARY", t, loops, p.nameOf(idx), avg / 1e6, Double.NaN, 100.0 * avg / Math.max(periodAvg, 1),
                            Double.NaN, Double.NaN, p.maxNs[idx] / 1e6, p.callSum[idx] / (double) loops, "active_pct column = share of the loop period in percent");
                }
                out.flush();
            } catch (IOException ignored) {
            }
        }
        if (out != null) {
            try {
                out.close();
            } catch (IOException ignored) {
            }
        }
        out = null;
        prof = null;
        LoopProfiler.setActive(null);
    }

    private static void row(String kind, double t, long loop, String phase, double avg, double activeAvg, double activePct, double p95, double p99, double max,
                            double calls, String note) throws IOException {
        sb.setLength(0);
        sb.append(run).append(',').append(opmode).append(',');
        AppendLog.num(sb, t, 2);
        sb.append(',').append(kind).append(',').append(loop).append(',').append(phase).append(',');
        AppendLog.num(sb, avg, 3);
        sb.append(',');
        AppendLog.num(sb, activeAvg, 3);
        sb.append(',');
        AppendLog.num(sb, activePct, 1);
        sb.append(',');
        AppendLog.num(sb, p95, 3);
        sb.append(',');
        AppendLog.num(sb, p99, 3);
        sb.append(',');
        AppendLog.num(sb, max, 3);
        sb.append(',');
        AppendLog.num(sb, calls, 2);
        sb.append(',').append(note).append('\n');
        out.write(sb.toString());
    }
}

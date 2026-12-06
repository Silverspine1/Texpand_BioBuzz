package org.firstinspires.ftc.teamcode.CommandBase;

import java.io.BufferedWriter;
import java.io.IOException;

/**
 * Continuous, append-only turret log: /sdcard/FIRST/logs/turret_log.csv ({@code adb pull /sdcard/FIRST/logs}). One row per turret
 * update (every loop) written by DualServoTurret.update(); every OpMode run adds a {@code # RUN} line and its rows to the end of the
 * file, so the file grows into a track record to tune the turret from. Settings: {@link LoopLogConfig} (TURRET_LOG,
 * TURRET_LOG_EVERY, MAX_LOG_MB).
 *
 * <pre>
 * run,t_s,update_gap_ms,update_cost_ms,loop_inside_ms,active,req_deg,target_deg,actual_deg,vel_dps,err_deg,profile_deg,
 * servo1,servo2,enc_raw_deg,volts,enc_dead,bias_deg,handoffs,tgt_age_ms,tgt_step_deg,tgt_calls,fault
 * </pre>
 * <ul>
 * <li>update_gap_ms - time since the previous update() (the turret's real update period: 50 ms here means the servos are only
 * told something new 20 times a second); update_cost_ms - how long this update() itself took; loop_inside_ms - the previous
 * loop() body.</li>
 * <li>req_deg - target the shooter asked for; target_deg - after wrapping into the travel; actual_deg - encoder angle;
 * profile_deg - the controller's motion profile point; servo1/servo2 - positions sent (empty = servo off).</li>
 * <li>tgt_age_ms - age of the newest setTarget() call (how stale the aim is); tgt_step_deg - how far the request jumped at that
 * call; tgt_calls - setTarget() calls since the previous row (0 = the same target was held).</li>
 * </ul>
 */
public final class TurretLog {
    private TurretLog() { }

    static final String FILE = "turret_log.csv";
    static final String HEADER = "run,t_s,update_gap_ms,update_cost_ms,loop_inside_ms,active,req_deg,target_deg,actual_deg,vel_dps,err_deg,profile_deg,"
            + "servo1,servo2,enc_raw_deg,volts,enc_dead,bias_deg,handoffs,tgt_age_ms,tgt_step_deg,tgt_calls,fault";

    private static BufferedWriter out;
    private static boolean tried;
    private static int run;
    private static String opmode = "";
    private static long t0Ns, lastFlushNs;
    private static int skip;
    private static final StringBuilder sb = new StringBuilder(256);

    /** A new OpMode run started (LoopLog.begin): the next row opens the file and marks the run. */
    static synchronized void runStarted(int runNumber, String opmodeName) {
        close();
        run = runNumber;
        opmode = opmodeName;
        tried = false;
        t0Ns = System.nanoTime();
    }

    private static boolean open() {
        if (out != null) return true;
        if (tried || !LoopLogConfig.TURRET_LOG) return false;
        tried = true;
        if (run == 0) {
            run = AppendLog.nextRunNumber();
            opmode = LoopLog.opmodeName();
            t0Ns = System.nanoTime();
        }
        AppendLog.Opened o = AppendLog.open(FILE, LoopLogConfig.MAX_LOG_MB);
        out = o.writer;
        if (out == null) return false;
        try {
            if (o.isNew) out.write(HEADER + "\n");
            out.write("# RUN " + run + " " + opmode + " " + AppendLog.stamp() + "\n");
        } catch (IOException e) {
            out = null;
        }
        return out != null;
    }

    /** True when this update should be logged (applies TURRET_LOG and TURRET_LOG_EVERY; opens the file on the first row). */
    public static boolean due() {
        if (!LoopLogConfig.TURRET_LOG) return false;
        if (++skip < Math.max(1, LoopLogConfig.TURRET_LOG_EVERY)) return false;
        skip = 0;
        return out != null || open();
    }

    /** One '#' line (events: servo hand-over, encoder lost, configuration). */
    public static synchronized void event(String text) {
        if (!LoopLogConfig.TURRET_LOG || !(out != null || open())) return;
        try {
            out.write("# " + String.format("%.3f", (System.nanoTime() - t0Ns) / 1e9) + " " + text.replace('\n', ' ') + "\n");
        } catch (IOException e) {
            out = null;
        }
    }

    public static synchronized void row(double updateGapMs, double updateCostMs, double loopInsideMs, boolean active, double req, double target, double actual,
                                        double vel, double err, double profile, double servo1, double servo2, double encRaw, double volts,
                                        boolean encDead, double bias, int handoffs, double tgtAgeMs, double tgtStep, int tgtCalls, int fault) {
        if (out == null) return;
        long now = System.nanoTime();
        sb.setLength(0);
        sb.append(run).append(',');
        AppendLog.num(sb, (now - t0Ns) / 1e9, 3); sb.append(',');
        AppendLog.num(sb, updateGapMs, 2); sb.append(',');
        AppendLog.num(sb, updateCostMs, 3); sb.append(',');
        AppendLog.num(sb, loopInsideMs, 2); sb.append(',');
        sb.append(active ? 1 : 0).append(',');
        AppendLog.num(sb, req, 2); sb.append(',');
        AppendLog.num(sb, target, 2); sb.append(',');
        AppendLog.num(sb, actual, 2); sb.append(',');
        AppendLog.num(sb, vel, 1); sb.append(',');
        AppendLog.num(sb, err, 2); sb.append(',');
        AppendLog.num(sb, profile, 2); sb.append(',');
        AppendLog.num(sb, servo1, 4); sb.append(',');
        AppendLog.num(sb, servo2, 4); sb.append(',');
        AppendLog.num(sb, encRaw, 2); sb.append(',');
        AppendLog.num(sb, volts, 3); sb.append(',');
        sb.append(encDead ? 1 : 0).append(',');
        AppendLog.num(sb, bias, 2); sb.append(',');
        sb.append(handoffs).append(',');
        AppendLog.num(sb, tgtAgeMs, 1); sb.append(',');
        AppendLog.num(sb, tgtStep, 2); sb.append(',');
        sb.append(tgtCalls).append(',').append(fault).append('\n');
        try {
            out.write(sb.toString());
            if (now - lastFlushNs > 500_000_000L) {
                lastFlushNs = now;
                out.flush();
            }
        } catch (IOException e) {
            out = null;
        }
    }

    public static synchronized void close() {
        if (out != null) {
            try {
                out.flush();
                out.close();
            } catch (IOException ignored) {
            }
        }
        out = null;
        tried = false;
    }
}

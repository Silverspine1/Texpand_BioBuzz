package org.firstinspires.ftc.teamcode.CommandBase;

import com.acmerobotics.dashboard.config.Config;

/** Loop-time log and turret log settings (FTC Dashboard > Configuration > LoopLogConfig; apply at the start of an OpMode). */
@Config
public class LoopLogConfig {
    /** Append where the loop time goes to /sdcard/FIRST/logs/loop_log.csv. */
    public static boolean LOOP_LOG = true;
    /** One block of per-phase statistics every this many seconds. */
    public static double WINDOW_S = 5;
    /** A loop (or gap between loops) longer than this gets its full per-phase breakdown logged (a SPIKE). */
    public static double SPIKE_MS = 30;
    /** At most this many spikes are logged per window (keeps the file small when every loop is slow). */
    public static int SPIKES_PER_WINDOW = 12;
    /** Append one row per turret update to /sdcard/FIRST/logs/turret_log.csv (target, actual, servo commands, update timing). */
    public static boolean TURRET_LOG = true;
    /** Log every n-th turret update (1 = all). */
    public static int TURRET_LOG_EVERY = 1;
    /** A log file passing this size is renamed to .old and restarted. */
    public static double MAX_LOG_MB = 30;
}

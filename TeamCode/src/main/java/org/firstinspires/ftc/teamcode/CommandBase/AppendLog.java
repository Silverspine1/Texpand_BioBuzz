package org.firstinspires.ftc.teamcode.CommandBase;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Append-only log files on the Control Hub ({@code /sdcard/FIRST/logs/}, pull with {@code adb pull /sdcard/FIRST/logs}).
 * A file is never overwritten: every run adds to the end, so the files grow into a track record. When a file passes the size
 * cap it is renamed to {@code <name>.old} (replacing the previous .old) and a new one starts, so the hub's storage cannot fill up.
 */
public final class AppendLog {
    public static String DIR = "/sdcard/FIRST/logs/";
    private static String counterPath() { return DIR + "run_counter.txt"; }

    private AppendLog() { }

    public static final class Opened {
        public BufferedWriter writer;
        public boolean isNew;
        public String path;
    }

    /** Opens {@code file} for appending; null writer when the file cannot be opened. */
    public static Opened open(File file, double maxMegabytes) {
        Opened o = new Opened();
        o.path = file.getAbsolutePath();
        try {
            File dir = file.getParentFile();
            if (dir != null) dir.mkdirs();
            if (file.exists() && file.length() > maxMegabytes * 1e6) {
                File old = new File(file.getPath() + ".old");
                old.delete();
                file.renameTo(old);
            }
            o.isNew = !file.exists() || file.length() == 0;
            o.writer = new BufferedWriter(new FileWriter(file, true), 1 << 15);
        } catch (IOException e) {
            o.writer = null;
        }
        return o;
    }

    public static Opened open(String name, double maxMegabytes) {
        return open(new File(DIR + name), maxMegabytes);
    }

    /** A run number that keeps counting across OpModes and restarts (the hub clock is often wrong, so it cannot order runs). */
    public static synchronized int nextRunNumber() {
        int n = 0;
        File f = new File(counterPath());
        try {
            if (f.exists()) {
                try (FileReader r = new FileReader(f)) {
                    char[] buf = new char[16];
                    int len = r.read(buf);
                    if (len > 0) n = Integer.parseInt(new String(buf, 0, len).trim());
                }
            }
        } catch (Exception ignored) {
        }
        n++;
        try {
            f.getParentFile().mkdirs();
            try (FileWriter w = new FileWriter(f, false)) {
                w.write(Integer.toString(n));
            }
        } catch (IOException ignored) {
        }
        return n;
    }

    public static String stamp() {
        return new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date());
    }

    /** Fixed-point append without String.format (which costs tens of microseconds per call on the hub); NaN gives an empty field. */
    public static void num(StringBuilder sb, double v, int decimals) {
        if (Double.isNaN(v) || Double.isInfinite(v)) return;
        if (v < 0) {
            sb.append('-');
            v = -v;
        }
        long scale = 1;
        for (int i = 0; i < decimals; i++) scale *= 10;
        long q = Math.round(v * scale);
        sb.append(q / scale);
        if (decimals > 0) {
            sb.append('.');
            String frac = Long.toString(q % scale);
            for (int i = frac.length(); i < decimals; i++) sb.append('0');
            sb.append(frac);
        }
    }
}

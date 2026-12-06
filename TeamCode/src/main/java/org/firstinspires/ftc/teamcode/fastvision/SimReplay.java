package org.firstinspires.ftc.teamcode.fastvision;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;

import org.opencv.android.Utils;
import org.opencv.core.Mat;

import java.io.BufferedReader;
import java.io.FileReader;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Simulated camera feed: replays frames + truth.csv made by the sim repo's `fvtest gen` (pushed to /sdcard/FIRST/vision/)
 * through the same runner the real cameras use, so the whole vision test works without cameras. The odometry pose comes
 * from the file (truth + drift) instead of the pods.
 */
final class SimReplay {
    static final String DIR = "/sdcard/FIRST/vision/";
    static final double PLAY_FPS = 8;

    static final class Row {
        double t, ownX, ownY, ownTh, odX, odY, odTh;
        boolean tippedRed, tippedBlue;
        double[][] bots = new double[2][3];
    }

    private final FastVisionRunner runner;
    final List<Row> rows = new ArrayList<>();
    private Thread thread;
    private volatile boolean running;
    private volatile boolean[] want = {true, false};
    volatile int frame;
    volatile boolean wrapped;
    String error = "";

    SimReplay(FastVisionRunner runner) {
        this.runner = runner;
    }

    boolean load() {
        rows.clear();
        try (BufferedReader r = new BufferedReader(new FileReader(DIR + "truth.csv"))) {
            String line;
            while ((line = r.readLine()) != null) {
                String[] s = line.split(",");
                Row w = new Row();
                w.t = Double.parseDouble(s[1]);
                w.ownX = Double.parseDouble(s[2]); w.ownY = Double.parseDouble(s[3]); w.ownTh = Double.parseDouble(s[4]);
                w.odX = Double.parseDouble(s[5]); w.odY = Double.parseDouble(s[6]); w.odTh = Double.parseDouble(s[7]);
                w.tippedRed = s[8].equals("1");
                w.tippedBlue = s[9].equals("1");
                for (int b = 0; b < 2; b++)
                    for (int k = 0; k < 3; k++) w.bots[b][k] = Double.parseDouble(s[10 + 3 * b + k]);
                rows.add(w);
            }
        } catch (Exception e) {
            error = "no simulated feed in " + DIR + " (adb push seq/frames and seq/truth.csv): " + e.getMessage();
            return false;
        }
        return !rows.isEmpty();
    }

    Row current() {
        return rows.isEmpty() ? null : rows.get(Math.min(frame, rows.size() - 1));
    }

    void setCameras(boolean back, boolean front) {
        want = new boolean[]{back, front};
    }

    void start() {
        if (running || rows.isEmpty()) return;
        running = true;
        thread = new Thread(this::loop, "fastvision-simfeed");
        thread.start();
    }

    void stop() {
        running = false;
        if (thread != null) {
            try {
                thread.join(1500);
            } catch (InterruptedException ignored) {
                Thread.currentThread().interrupt();
            }
            thread = null;
        }
    }

    private void loop() {
        String[] names = {"BACK", "FRONT"};
        long period = (long) (1e9 / PLAY_FPS);
        long next = System.nanoTime();
        while (running) {
            Row row = current();
            runner.setOdometry(row.odX, row.odY, row.odTh);
            boolean[] w = want;
            for (int cam = 0; cam < 2; cam++) {
                if (!w[cam]) continue;
                Bitmap bmp = BitmapFactory.decodeFile(String.format(Locale.US, "%sframes/%s_%03d.jpg", DIR, names[cam], frame));
                if (bmp == null) continue;
                Mat m = new Mat();
                Utils.bitmapToMat(bmp, m);
                bmp.recycle();
                runner.submit(cam, m, row.t);
                m.release();
            }
            frame++;
            if (frame >= rows.size()) {
                frame = 0;
                wrapped = true;
            }
            next += period;
            long sleep = (next - System.nanoTime()) / 1_000_000L;
            if (sleep > 0) {
                try {
                    Thread.sleep(sleep);
                } catch (InterruptedException e) {
                    return;
                }
            } else {
                next = System.nanoTime();
            }
        }
    }
}

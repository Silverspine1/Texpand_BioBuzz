package org.firstinspires.ftc.teamcode.fastvision;

import android.graphics.Canvas;
import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;

import java.util.concurrent.TimeUnit;

/**
 * The real cameras: one VisionPortal per selected camera (two portals share the Driver Station live view side by side),
 * each with a processor that hands every frame to the {@link FastVisionRunner} and returns immediately.
 */
final class LiveCameras {
    private final FastVisionRunner runner;
    private final VisionPortal[] portals = new VisionPortal[2];
    final String[] status = {"off", "off"};
    private final boolean[] controlsApplied = new boolean[2];
    private double appliedExposure = Double.NaN, appliedGain = Double.NaN;
    private boolean appliedAuto;
    /** Supported ranges as the camera reports them (ms, gain units) for the telemetry; null until streaming. */
    final String[] ranges = {"", ""};
    /** What the camera reports back: mode, exposure, gain (read every 0.5 s while streaming). */
    final String[] readback = {"", ""};
    private long lastReadNs;

    LiveCameras(FastVisionRunner runner) {
        this.runner = runner;
    }

    void start(HardwareMap hw, boolean back, boolean front) {
        stop();
        boolean[] want = {back, front};
        int n = (back ? 1 : 0) + (front ? 1 : 0);
        int[] ids = n == 2 ? VisionPortal.makeMultiPortalView(2, VisionPortal.MultiPortalLayout.HORIZONTAL) : null;
        int k = 0;
        for (int cam = 0; cam < 2; cam++) {
            if (!want[cam]) continue;
            String name = cam == 0 ? VisionConfig.BACK_CAMERA_NAME : VisionConfig.FRONT_CAMERA_NAME;
            try {
                VisionPortal.Builder b = new VisionPortal.Builder()
                        .setCamera(hw.get(WebcamName.class, name))
                        .setCameraResolution(new Size(VisionConfig.CAPTURE_WIDTH, VisionConfig.CAPTURE_HEIGHT))
                        .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                        .addProcessor(new Proc(cam));
                if (ids != null) b.setLiveViewContainerId(ids[k++]);
                portals[cam] = b.build();
                status[cam] = "starting (" + name + ")";
            } catch (Exception e) {
                status[cam] = "ERROR " + name + ": " + e.getMessage();
            }
            controlsApplied[cam] = false;
        }
        appliedExposure = appliedGain = Double.NaN;
    }

    /** Every loop: manual exposure / gain once streaming (and again when they change); camera state text. */
    void update() {
        boolean changed = appliedAuto != VisionConfig.EXPOSURE_AUTO || appliedExposure != VisionConfig.EXPOSURE_MS || appliedGain != VisionConfig.GAIN;
        for (int cam = 0; cam < 2; cam++) {
            VisionPortal p = portals[cam];
            if (p == null) continue;
            VisionPortal.CameraState st = p.getCameraState();
            status[cam] = st.toString();
            if (st == VisionPortal.CameraState.STREAMING && (changed || !controlsApplied[cam])) {
                try {
                    ExposureControl ex = p.getCameraControl(ExposureControl.class);
                    GainControl gc = p.getCameraControl(GainControl.class);
                    ranges[cam] = String.format(java.util.Locale.US, "exposure %d..%d ms, gain %d..%d",
                            ex.getMinExposure(TimeUnit.MILLISECONDS), ex.getMaxExposure(TimeUnit.MILLISECONDS), gc.getMinGain(), gc.getMaxGain());
                    if (VisionConfig.EXPOSURE_AUTO) {
                        // the camera's own exposure and gain (as on a PC); the gain is left alone
                        if (ex.isModeSupported(ExposureControl.Mode.ContinuousAuto)) ex.setMode(ExposureControl.Mode.ContinuousAuto);
                        else if (ex.isModeSupported(ExposureControl.Mode.Auto)) ex.setMode(ExposureControl.Mode.Auto);
                    } else {
                        if (ex.getMode() != ExposureControl.Mode.Manual) ex.setMode(ExposureControl.Mode.Manual);
                        long ms = Math.max(ex.getMinExposure(TimeUnit.MILLISECONDS), Math.min(ex.getMaxExposure(TimeUnit.MILLISECONDS), (long) VisionConfig.EXPOSURE_MS));
                        ex.setExposure(ms, TimeUnit.MILLISECONDS);
                        int g = Math.max(gc.getMinGain(), Math.min(gc.getMaxGain(), (int) VisionConfig.GAIN));
                        gc.setGain(g);
                    }
                    controlsApplied[cam] = true;
                } catch (Exception e) {
                    status[cam] = "STREAMING (exposure/gain not applied: " + e.getMessage() + ")";
                }
            }
        }
        long now = System.nanoTime();
        if (now - lastReadNs > 500_000_000L) {
            lastReadNs = now;
            for (int cam = 0; cam < 2; cam++) {
                VisionPortal p = portals[cam];
                if (p == null || p.getCameraState() != VisionPortal.CameraState.STREAMING) continue;
                try {
                    ExposureControl ex = p.getCameraControl(ExposureControl.class);
                    GainControl gc = p.getCameraControl(GainControl.class);
                    readback[cam] = String.format(java.util.Locale.US, "camera reports: exposure mode %s, exposure %d ms, gain %d",
                            ex.getMode(), ex.getExposure(TimeUnit.MILLISECONDS), gc.getGain());
                } catch (Exception e) {
                    readback[cam] = "camera controls not readable: " + e.getMessage();
                }
            }
        }
        if (changed) {
            appliedAuto = VisionConfig.EXPOSURE_AUTO;
            appliedExposure = VisionConfig.EXPOSURE_MS;
            appliedGain = VisionConfig.GAIN;
        }
    }

    void stop() {
        for (int i = 0; i < 2; i++) {
            if (portals[i] != null) {
                portals[i].close();
                portals[i] = null;
            }
            status[i] = "off";
        }
    }

    private final class Proc implements VisionProcessor {
        private final int cam;

        Proc(int cam) {
            this.cam = cam;
        }

        @Override
        public void init(int width, int height, CameraCalibration calibration) { }

        @Override
        public Object processFrame(Mat frame, long captureTimeNanos) {
            runner.submit(cam, frame, captureTimeNanos * 1e-9, true);   // the SDK's capture time is on the System.nanoTime() clock
            return null;
        }

        @Override
        public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx,
                                float scaleCanvasDensity, Object userContext) { }
    }
}

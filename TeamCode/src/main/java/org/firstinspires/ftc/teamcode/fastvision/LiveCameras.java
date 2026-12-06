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
        boolean changed = appliedExposure != VisionConfig.EXPOSURE_MS || appliedGain != VisionConfig.GAIN;
        for (int cam = 0; cam < 2; cam++) {
            VisionPortal p = portals[cam];
            if (p == null) continue;
            VisionPortal.CameraState st = p.getCameraState();
            status[cam] = st.toString();
            if (st == VisionPortal.CameraState.STREAMING && (changed || !controlsApplied[cam])) {
                try {
                    ExposureControl ex = p.getCameraControl(ExposureControl.class);
                    if (ex.getMode() != ExposureControl.Mode.Manual) ex.setMode(ExposureControl.Mode.Manual);
                    ex.setExposure((long) VisionConfig.EXPOSURE_MS, TimeUnit.MILLISECONDS);
                    p.getCameraControl(GainControl.class).setGain((int) VisionConfig.GAIN);
                    controlsApplied[cam] = true;
                } catch (Exception e) {
                    status[cam] = "STREAMING (exposure/gain not applied: " + e.getMessage() + ")";
                }
            }
        }
        if (changed) {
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
            runner.submit(cam, frame, captureTimeNanos * 1e-9);
            return null;
        }

        @Override
        public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx,
                                float scaleCanvasDensity, Object userContext) { }
    }
}

//package org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Follower;
//
//import android.util.Size;
//import com.acmerobotics.dashboard.FtcDashboard;
//import com.acmerobotics.dashboard.config.Config;
//import com.qualcomm.robotcore.hardware.HardwareMap;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
//import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.Position;
//import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
//import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
//import org.firstinspires.ftc.vision.VisionPortal;
//import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
//import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
//
//import java.util.ArrayList;
//import java.util.List;
//import java.util.concurrent.TimeUnit;
//
//    @Config
//    public class AprilTagVision {
//
//        public static int exposer = 6;
//        public static int gain = 100;
//        public static double tolerence = 1.5;
//        public static double minMarjine = 30;
//        public static double maxMarjine = 80;
//        public static int rqePasses = 3;
//
//        private static final double X = 0.0;
//        private static final double Y = -6.0;
//        private static final double Z = 8.0;
//        private static final double yaw = 180.0;
//        private static double pitch = 0.0;
//        private static double roll = 0.0;
//
//        private AprilTagProcessor tagProcessor;
//        private VisionPortal portal;
//        private int lastExposure = -1;
//        private int lastGain = -1;
//        private int passCount = 0;
//
//        public double lastMeasured = 0;
//        public double lastExpected = 0;
//
//        public void init(HardwareMap hw) {
//            tagProcessor = new AprilTagProcessor.Builder()
//                    .setDrawTagID(true)
//                    .setDrawTagOutline(true)
//                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
//                    .setCameraPose(
//                            new Position(DistanceUnit.INCH, X, Y, Z, 0),
//                            new YawPitchRollAngles(AngleUnit.DEGREES, yaw, pitch, roll, 0))
//                    .build();
//
//            portal = new VisionPortal.Builder()
//                    .setCamera(hw.get(WebcamName.class, "cam")) //cam in config
//                    .setCameraResolution(new Size(640, 480))
//                    .addProcessor(tagProcessor)
//                    .build();
//            FtcDashboard.getInstance().startCameraStream(portal, 30);
//        }
//
//        public void updateCameraSettings() {
//            if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) return;
//
//            if (exposer != lastExposure) {
//                ExposureControl exp = portal.getCameraControl(ExposureControl.class);
//                if (exp.getMode() != ExposureControl.Mode.Manual) {
//                    exp.setMode(ExposureControl.Mode.Manual);
//                }
//                exp.setExposure(exposer, TimeUnit.MILLISECONDS);
//                lastExposure = exposer;
//            }
//
//            if (gain != lastGain) {
//                portal.getCameraControl(GainControl.class).setGain(gain);
//                lastGain = gain;
//            }
//
//
//
//        }
//        public Pose3D getVerifiedPose() {
//            List<AprilTagDetection> tags = getUsable();
//
//            if (tags.size() < 2) {
//                passCount = 0;
//                return null;
//            }
//
//            AprilTagDetection[] pair = findValidPair(tags);
//            if (pair == null) {
//                passCount = 0;
//                return null;
//            }
//            passCount++;
//            if (passCount < rqePasses) return null;
//
//            // Uses the first tag's robot pose. Averaging both is a possible later improvement.
//            return pair[0].robotPose;
//        }
//
//        public int getPassCount() {
//            return passCount;
//        }
//
//        public void close() {
//            if (portal != null) portal.close();
//        }
//        private List<AprilTagDetection> getUsable() {
//            List<AprilTagDetection> usable = new ArrayList<>();
//            for (AprilTagDetection det : tagProcessor.getDetections()) {
//                if (det.metadata == null) continue;
//                if (det.decisionMargin < minMarjine) continue;
//                if (det.ftcPose.range > maxMarjine) continue;
//                usable.add(det);
//            }
//            return usable;
//        }
//
//        private AprilTagDetection[] findValidPair(List<AprilTagDetection> tags) {
//            for (int i = 0; i < tags.size(); i++) {
//                for (int j = i + 1; j < tags.size(); j++) {
//                    if (pairIsValid(tags.get(i), tags.get(j))) {
//                        return new AprilTagDetection[]{tags.get(i), tags.get(j)};
//                    }
//                }
//            }
//            return null;
//        }
//
//        private boolean pairIsValid(AprilTagDetection a, AprilTagDetection b) {
//            lastMeasured = measuredDistance(a, b);
//            lastExpected = expectedDistance(a, b);
//            return Math.abs(lastMeasured - lastExpected) < tolerence;
//        }
//
//        private double measuredDistance(AprilTagDetection a, AprilTagDetection b) {
//            double dx = a.ftcPose.x - b.ftcPose.x;
//            double dy = a.ftcPose.y - b.ftcPose.y;
//            double dz = a.ftcPose.z - b.ftcPose.z;
//            return Math.sqrt(dx * dx + dy * dy + dz * dz);
//        }
//
//        private double expectedDistance(AprilTagDetection a, AprilTagDetection b) {
//            double dx = a.metadata.fieldPosition.get(0) - b.metadata.fieldPosition.get(0);
//            double dy = a.metadata.fieldPosition.get(1) - b.metadata.fieldPosition.get(1);
//            double dz = a.metadata.fieldPosition.get(2) - b.metadata.fieldPosition.get(2);
//            return Math.sqrt(dx * dx + dy * dy + dz * dz);
//        }
//
//
//    }
//
//
//
//
//
//

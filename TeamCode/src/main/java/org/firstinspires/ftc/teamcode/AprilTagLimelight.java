package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

final class AprilTagLimelight {

    private AprilTagProcessor aprilTagProcessor;

    private VisionPortal visionPortal;

    private List<AprilTagDetection> detectedTags = new ArrayList<>();

    private Telemetry telemetry;

    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setDrawTagID(false)
                .setDrawTagOutline(false)
                .setDrawAxes(false)
                .setDrawCubeProjection(false)
                .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                .setNumThreads(1)

                .build();

        VisionPortal.Builder builder = new VisionPortal.Builder();
        builder.setCamera((CameraName) hwMap.get(Limelight3A.class,"limelight"));
        builder.setCameraResolution(new Size(640, 480));
        builder.enableLiveView(false); // reduce latency

        builder.addProcessor(aprilTagProcessor);

        visionPortal = builder.build();
        // It's Crucial to wait for the limelight to be ready before trying to adjust settings.

        setManualExposere(6,248);
    }
        private void setManualExposere(int exposureMS, int gain) {
            // Wait for the Limelight to be open and streaming.
            if (visionPortal == null || visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
                telemetry.addData("Limelight", "Waiting...");
                // This loop will halt the init process until the camera is ready.
                while (visionPortal != null && visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
                    try {
                        Thread.sleep(28);
                    } catch (InterruptedException ignored) {
                    }
                }
                telemetry.addData("Limelight", "Ready!");
            }


            // Set Camera Controls.
            if (visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING) {
                try {
                    // Get the ExposureControl and GainControl
                    ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
                    GainControl gainControl = visionPortal.getCameraControl(GainControl.class);

                    // Set the Exposure mode to Manual
                    if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
                        exposureControl.setMode(ExposureControl.Mode.Manual);
                        Thread.sleep(58); // Give the camera time to switch nodes
                    }

                    // Set the exposure and gain
                    exposureControl.setExposure((long) exposureMS, TimeUnit.MILLISECONDS);
                    Thread.sleep(28);
                    gainControl.setGain(gain);
                    Thread.sleep(28);

                } catch (Exception e) {
                    // Handles Eceptions, which might occur if the camera is unplugged
                    // or the controls are not supported on this camera.
                    telemetry.addData("Camera Control Error", e.getMessage());
                    telemetry.update();
                }
            }
        }

        public void update() {
            detectedTags = aprilTagProcessor.getDetections();
    }

        public List<AprilTagDetection> getDetectedTags() {
            return detectedTags;
        }

        public void displayDetectionTelemetry(AprilTagSingleDetection detectedId) {
            if (detectedId == null) {return;}
            if (detectedId.metadata != null && detectedId.ftcPose != null) {
                telemetry.addLine(String.format("\n=== (ID %d) %s", detectedId.id, detectedId.metadata.name));
                telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f (cm)", detectedId.ftcPose.x, detectedId.ftcPose.y, detectedId.ftcPose.z));
                telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f (deg)",detectedId.ftcPose.pitch, detectedId.ftcPose.roll, detectedId.ftcPose.yaw));
                telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f (cm, deg, deg)", detectedId.ftcPose.range, detectedId.ftcPose.bearing, detectedId.ftcPose.elevation));
            } else {
                telemetry.addLine(String.format("\n==== (ID %d) Unknown", detectedId.id));
                telemetry.addLine(String.format("Center %6.0f %6.0f (pixels)", detectedId.center.x, detectedId.center.y));
            }

        }

        public AprilTagSingleDetection getTagBySpecificID(int id) {
            for (AprilTagDetection detection : detectedTags) {
                if (detection instanceof AprilTagSingleDetection && ((AprilTagSingleDetection) detection).id == id) {
                    return (AprilTagSingleDetection) detection;
                }
            }
            return null;
        }

        public void stop() {
            if (visionPortal != null) {
                visionPortal.close();
            }
        }
    }

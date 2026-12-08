package org.firstinspires.ftc.teamcode.panels;

import com.bylazar.camerastream.PanelsCameraStream;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;

public class PanelsCameraHelper {
    private VisionPortal visionPortal = null;
    private boolean ownsPortal = false;
    private boolean running = false;
    private String lastError = null;

    public boolean startWebcam(HardwareMap hardwareMap) {
        return startWebcam(hardwareMap, PanelsSettings.WEBCAM_NAME, PanelsSettings.CAMERA_MAX_FPS);
    }

    public boolean startWebcam(HardwareMap hardwareMap, String webcamName, int maxFps, VisionProcessor... processors) {
        stop();
        try {
            WebcamName webcam = hardwareMap.get(WebcamName.class, webcamName);
            VisionPortal.Builder builder = new VisionPortal.Builder().setCamera(webcam);
            if (processors != null) {
                for (VisionProcessor processor : processors) {
                    if (processor != null) {
                        builder.addProcessor(processor);
                    }
                }
            }
            VisionPortal portal = builder.build();
            this.visionPortal = portal;
            this.ownsPortal = true;
            this.running = true;
            this.lastError = null;
            PanelsCameraStream.INSTANCE.startStream(portal, maxFps > 0 ? maxFps : null);
            return true;
        } catch (Exception e) {
            this.visionPortal = null;
            this.ownsPortal = false;
            this.running = false;
            this.lastError = e.getMessage() != null ? e.getMessage() : e.getClass().getSimpleName();
            return false;
        }
    }

    public void attachPortal(VisionPortal existingPortal, int maxFps) {
        if (existingPortal == null) {
            this.lastError = "VisionPortal is null";
            return;
        }
        stop();
        this.visionPortal = existingPortal;
        this.ownsPortal = false;
        this.running = true;
        this.lastError = null;
        PanelsCameraStream.INSTANCE.startStream(existingPortal, maxFps > 0 ? maxFps : null);
    }

    public void stop() {
        if (running) {
            try {
                PanelsCameraStream.INSTANCE.stopStream();
            } catch (Exception ignored) {
            }
        }
        if (ownsPortal && visionPortal != null) {
            try {
                visionPortal.close();
            } catch (Exception ignored) {
            }
        }
        visionPortal = null;
        ownsPortal = false;
        running = false;
    }

    public boolean isRunning() {
        return running;
    }

    public String getLastError() {
        return lastError;
    }
}

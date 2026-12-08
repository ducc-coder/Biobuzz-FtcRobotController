package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.panels.PanelsCameraHelper;
import org.firstinspires.ftc.teamcode.panels.PanelsSettings;

@TeleOp(name = "Panels Camera Stream", group = "Panels")
public class PanelsCameraStreamOpMode extends OpMode {
    private PanelsCameraHelper cameraHelper;
    private JoinedTelemetry joinedTelemetry;
    private boolean started = false;

    @Override
    public void init() {
        cameraHelper = new PanelsCameraHelper();
        joinedTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        started = cameraHelper.startWebcam(hardwareMap);
        reportStatus();
    }

    @Override
    public void init_loop() {
        reportStatus();
    }

    @Override
    public void loop() {
        reportStatus();
    }

    @Override
    public void stop() {
        if (cameraHelper != null) {
            cameraHelper.stop();
        }
    }

    private void reportStatus() {
        joinedTelemetry.addData("Webcam Name", PanelsSettings.WEBCAM_NAME);
        joinedTelemetry.addData("Max FPS", PanelsSettings.CAMERA_MAX_FPS);
        if (started && cameraHelper.isRunning()) {
            joinedTelemetry.addData("Camera Stream", "Streaming to Panels Camera Stream widget");
        } else {
            String err = cameraHelper != null ? cameraHelper.getLastError() : "Not initialized";
            joinedTelemetry.addData("Camera Stream", "Unavailable (" + PanelsSettings.WEBCAM_NAME + ")");
            if (err != null) {
                joinedTelemetry.addData("Reason", err);
            }
        }
        joinedTelemetry.update();
    }
}

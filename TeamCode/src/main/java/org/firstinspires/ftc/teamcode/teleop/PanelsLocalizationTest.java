package org.firstinspires.ftc.teamcode.teleop;

import static com.pedropathing.follower.ManualDrive.fieldCentric;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.panels.PanelsDashboard;
import org.firstinspires.ftc.teamcode.panels.PanelsSettings;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Panels Localization Test", group = "Panels")
public class PanelsLocalizationTest extends OpMode {
    private static final double STICK_DEADBAND = 0.05;

    private Follower follower;
    private PanelsDashboard dashboard;
    private boolean prevA = false;
    private boolean prevB = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        dashboard = new PanelsDashboard(telemetry);
        resetToConfiguredStartPose();
        addControlHints();
        dashboard.update(follower, true);
    }

    @Override
    public void init_loop() {
        follower.update();
        addControlHints();
        dashboard.update(follower);
    }

    @Override
    public void loop() {
        Gamepad g1 = dashboard.gamepad1(gamepad1);

        if (g1.a && !prevA) {
            resetToConfiguredStartPose();
            dashboard.clearTrail();
        }
        prevA = g1.a;

        if (g1.b && !prevB) {
            dashboard.clearTrail();
        }
        prevB = g1.b;

        boolean hasStickInput = Math.abs(g1.left_stick_y) >= STICK_DEADBAND
                || Math.abs(g1.left_stick_x) >= STICK_DEADBAND
                || Math.abs(g1.right_stick_x) >= STICK_DEADBAND;

        if (hasStickInput) {
            double scale = PanelsSettings.DRIVE_SPEED_SCALE;
            DrivePowers powers = fieldCentric(
                    -g1.left_stick_y * scale,
                    -g1.left_stick_x * scale,
                    -g1.right_stick_x * scale,
                    follower.pose().heading()
            );
            follower.manual(powers);
        } else {
            follower.stop();
        }

        follower.update();
        addControlHints();
        dashboard.update(follower);
    }

    private void resetToConfiguredStartPose() {
        follower.setPose(new Pose(
                PanelsSettings.TELEOP_START_X,
                PanelsSettings.TELEOP_START_Y,
                Math.toRadians(PanelsSettings.TELEOP_START_HEADING_DEG)
        ));
    }

    private void addControlHints() {
        dashboard.getTelemetry().addLine("Push robot freely when sticks are idle | A: Reset Pose & Trail | B: Clear Trail");
    }
}

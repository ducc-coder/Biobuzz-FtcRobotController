package org.firstinspires.ftc.teamcode.teleop;

import static com.pedropathing.follower.ManualDrive.*;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.teamcode.panels.PanelsDashboard;
import org.firstinspires.ftc.teamcode.panels.PanelsPoseStore;
import org.firstinspires.ftc.teamcode.panels.PanelsSettings;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Example TeleOp")
public class manualOpMode extends OpMode {

    private Follower follower;
    private PanelsDashboard dashboard;
    private boolean prevBack = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        dashboard = new PanelsDashboard(telemetry);

        Pose carriedPose = PanelsPoseStore.getLastPose();
        if (PanelsSettings.CARRY_OVER_AUTO_POSE && carriedPose != null) {
            follower.setPose(carriedPose);
        } else {
            follower.setPose(new Pose(
                    PanelsSettings.TELEOP_START_X,
                    PanelsSettings.TELEOP_START_Y,
                    Math.toRadians(PanelsSettings.TELEOP_START_HEADING_DEG)
            ));
        }

        dashboard.update(follower, true);
    }

    @Override
    public void init_loop() {
        follower.update();
        dashboard.update(follower);
    }

    @Override
    public void loop() {
        Gamepad g1 = dashboard.gamepad1(gamepad1);
        double scale = PanelsSettings.DRIVE_SPEED_SCALE;

        DrivePowers powers = fieldCentric(
                -g1.left_stick_y * scale,
                -g1.left_stick_x * scale,
                -g1.right_stick_x * scale,
                follower.pose().heading()
        );

        if (g1.back && !prevBack) {
            dashboard.clearTrail();
        }
        prevBack = g1.back;

        follower.manual(powers);
        follower.update();
        dashboard.update(follower);
    }
}
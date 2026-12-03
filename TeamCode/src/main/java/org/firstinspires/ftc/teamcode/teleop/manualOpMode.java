package org.firstinspires.ftc.teamcode.teleop;

import static com.pedropathing.follower.ManualDrive.*;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Example TeleOp")
public class manualOpMode extends OpMode {

    private Follower follower;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
    }

    @Override
    public void loop() {
        DrivePowers powers = fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        );
        DrivePowers stick = new DrivePowers(gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        DrivePowers field = ManualDrive.fieldCentric(stick, follower.pose().heading());
        follower.manual(powers);
        follower.update();
    }
}
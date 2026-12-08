package org.firstinspires.ftc.teamcode.autos;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import org.firstinspires.ftc.teamcode.panels.PanelsDashboard;
import org.firstinspires.ftc.teamcode.panels.PanelsPoseStore;

@Autonomous
public class autoTest extends OpMode {
    private Follower follower; // Add this
    private PanelsDashboard dashboard;
    private Path parkPath;
    private final PoseFactory p = PoseFactory.degrees(); // add this

    private final Pose startPose = p.of(24, 24, 0);
    private final Pose park = p.of(48, 48, 90);

    private Path park() {
        return line(startPose, park).linear(startPose, park);
    }

    @Override
    public void init() {
        Scheduler.reset();

        dashboard = new PanelsDashboard(telemetry);
        parkPath = park();
        dashboard.setPlannedPath(parkPath);

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        dashboard.update(follower, true);
    }

    @Override
    public void init_loop() {
        follower.update();
        dashboard.update(follower);
    }

    @Override
    public void start() {
        schedule(follow(follower, parkPath));
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        dashboard.update(follower);
    }

    @Override
    public void stop() {
        if (follower != null) {
            PanelsPoseStore.save(follower.pose());
        }
    }
}
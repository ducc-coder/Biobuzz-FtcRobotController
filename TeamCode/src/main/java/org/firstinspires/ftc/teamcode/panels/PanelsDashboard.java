package org.firstinspires.ftc.teamcode.panels;

import com.bylazar.battery.PanelsBattery;
import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.lights.Headlight;
import com.bylazar.lights.PanelsLights;
import com.bylazar.lights.RGBIndicator;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.utils.LoopTimer;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Locale;

public class PanelsDashboard {
    private final JoinedTelemetry joinedTelemetry;
    private final PanelsFieldDrawer fieldDrawer;
    private final LoopTimer loopTimer;

    private final RGBIndicator modeLight;
    private final RGBIndicator batteryLight;
    private final Headlight busyLight;

    private boolean hasLooped = false;

    public PanelsDashboard(Telemetry driverStationTelemetry) {
        this.joinedTelemetry = new JoinedTelemetry(
                PanelsTelemetry.INSTANCE.getFtcTelemetry(),
                driverStationTelemetry
        );
        this.fieldDrawer = new PanelsFieldDrawer();
        this.loopTimer = new LoopTimer(10);

        this.modeLight = new RGBIndicator("Robot Mode");
        this.batteryLight = new RGBIndicator("Battery");
        this.busyLight = new Headlight("Follower Busy");

        PanelsLights.INSTANCE.getLights().initLights(modeLight, batteryLight, busyLight);
    }

    public void setPlannedPath(Path path) {
        fieldDrawer.setPlannedPath(path);
    }

    public void clearTrail() {
        fieldDrawer.clearTrail();
    }

    public JoinedTelemetry getTelemetry() {
        return joinedTelemetry;
    }

    public PanelsFieldDrawer getFieldDrawer() {
        return fieldDrawer;
    }

    public Gamepad gamepad1(Gamepad driverStationGamepad1) {
        return PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(driverStationGamepad1);
    }

    public Gamepad gamepad2(Gamepad driverStationGamepad2) {
        return PanelsGamepad.INSTANCE.getSecondManager().asCombinedFTCGamepad(driverStationGamepad2);
    }

    public void update(Follower follower) {
        update(follower, false);
    }

    public void update(Follower follower, boolean forceField) {
        if (hasLooped) {
            loopTimer.end();
        }
        loopTimer.start();
        hasLooped = true;

        if (follower == null) {
            joinedTelemetry.addData("Status", "Follower not initialized");
            PanelsTelemetry.INSTANCE.getFtcTelemetry().update();
            return;
        }

        Pose pose = follower.pose();
        Velocity vel = follower.velocity();
        Follower.Mode mode = follower.mode();

        PanelsPoseStore.save(pose);
        fieldDrawer.draw(follower, forceField);

        double voltage = PanelsBattery.INSTANCE.getProvider().getBatteryVoltage();
        updateLights(mode, voltage, follower.isBusy());

        joinedTelemetry.addData("Mode", mode != null ? mode.name() : "UNKNOWN");
        if (pose != null) {
            double headingDeg = Math.toDegrees(pose.heading()) % 360.0;
            if (headingDeg < 0.0) {
                headingDeg += 360.0;
            }
            joinedTelemetry.addData("X (in)", String.format(Locale.US, "%.2f", pose.x()));
            joinedTelemetry.addData("Y (in)", String.format(Locale.US, "%.2f", pose.y()));
            joinedTelemetry.addData("Heading (deg)", String.format(Locale.US, "%.2f", headingDeg));
        }

        if (vel != null) {
            double speed = Math.hypot(vel.vx, vel.vy);
            joinedTelemetry.addData("Vel X (in/s)", String.format(Locale.US, "%.2f", vel.vx));
            joinedTelemetry.addData("Vel Y (in/s)", String.format(Locale.US, "%.2f", vel.vy));
            joinedTelemetry.addData("Speed (in/s)", String.format(Locale.US, "%.2f", speed));
            joinedTelemetry.addData("Omega (deg/s)", String.format(Locale.US, "%.2f", Math.toDegrees(vel.omega)));
        }

        if (follower.following()) {
            joinedTelemetry.addData("Path Completion (%)", String.format(Locale.US, "%.1f", follower.completion() * 100.0));
            joinedTelemetry.addData("Remaining Dist (in)", String.format(Locale.US, "%.2f", follower.remainingDistance()));
            Pose closest = follower.closestPose();
            if (pose != null && closest != null) {
                joinedTelemetry.addData("Tracking Error (in)", String.format(Locale.US, "%.2f", pose.distance(closest)));
            }
        }

        joinedTelemetry.addData("Loop Hz", String.format(Locale.US, "%.1f", loopTimer.getHz()));
        joinedTelemetry.addData("Loop Time (ms)", loopTimer.getMs());
        if (voltage > 0.0) {
            joinedTelemetry.addData("Battery (V)", String.format(Locale.US, "%.2f", voltage));
        }

        PanelsTelemetry.INSTANCE.getFtcTelemetry().update();
    }

    private void updateLights(Follower.Mode mode, double voltage, boolean isBusy) {
        double modeColor;
        if (mode == Follower.Mode.FOLLOW) {
            modeColor = RGBIndicator.Companion.getGREEN();
        } else if (mode == Follower.Mode.HOLD) {
            modeColor = RGBIndicator.Companion.getYELLOW();
        } else if (mode == Follower.Mode.MANUAL) {
            modeColor = RGBIndicator.Companion.getBLUE();
        } else if (mode == Follower.Mode.IDLE) {
            modeColor = RGBIndicator.Companion.getWHITE();
        } else {
            modeColor = RGBIndicator.Companion.getOFF();
        }
        modeLight.update(modeColor);

        double batteryColor;
        if (voltage >= 12.5) {
            batteryColor = RGBIndicator.Companion.getGREEN();
        } else if (voltage >= 11.8) {
            batteryColor = RGBIndicator.Companion.getYELLOW();
        } else if (voltage > 0.0) {
            batteryColor = RGBIndicator.Companion.getRED();
        } else {
            batteryColor = RGBIndicator.Companion.getOFF();
        }
        batteryLight.update(batteryColor);

        busyLight.update(isBusy);
        PanelsLights.INSTANCE.getLights().update();
    }
}

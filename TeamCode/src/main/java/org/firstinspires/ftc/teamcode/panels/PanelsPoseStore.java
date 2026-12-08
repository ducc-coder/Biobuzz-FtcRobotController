package org.firstinspires.ftc.teamcode.panels;

import com.pedropathing.math.Pose;

public final class PanelsPoseStore {
    private static volatile Pose lastPose = null;

    private PanelsPoseStore() {
    }

    public static void save(Pose pose) {
        if (pose != null) {
            lastPose = pose;
        }
    }

    public static Pose getLastPose() {
        return lastPose;
    }

    public static void clear() {
        lastPose = null;
    }
}

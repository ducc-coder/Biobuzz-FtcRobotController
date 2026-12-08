package org.firstinspires.ftc.teamcode.panels;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;

@Configurable
public class PanelsSettings {
    @Sorter(sort = 0)
    public static double ROBOT_LENGTH = 15.0;

    @Sorter(sort = 1)
    public static double ROBOT_WIDTH = 15.0;

    @Sorter(sort = 2)
    public static boolean USE_DARK_FIELD = true;

    @Sorter(sort = 3)
    public static boolean SHOW_PATH_TRAIL = true;

    @Sorter(sort = 4)
    public static int MAX_TRAIL_POINTS = 150;

    @Sorter(sort = 5)
    public static double TRAIL_MIN_SPACING_INCHES = 1.5;

    @Sorter(sort = 6)
    public static boolean SHOW_ACTIVE_PATH = true;

    @Sorter(sort = 7)
    public static boolean SHOW_VELOCITY_VECTOR = true;

    @Sorter(sort = 8)
    public static double DRIVE_SPEED_SCALE = 1.0;

    @Sorter(sort = 9)
    public static boolean CARRY_OVER_AUTO_POSE = true;

    @Sorter(sort = 10)
    public static double TELEOP_START_X = 72.0;

    @Sorter(sort = 11)
    public static double TELEOP_START_Y = 72.0;

    @Sorter(sort = 12)
    public static double TELEOP_START_HEADING_DEG = 0.0;

    @Sorter(sort = 13)
    public static String WEBCAM_NAME = "Webcam 1";

    @Sorter(sort = 14)
    public static int CAMERA_MAX_FPS = 30;
}

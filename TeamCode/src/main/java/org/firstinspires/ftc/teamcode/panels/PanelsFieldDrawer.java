package org.firstinspires.ftc.teamcode.panels;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathSegment;
import com.pedropathing.paths.curves.Curve;

import java.util.ArrayDeque;
import java.util.List;
import java.util.UUID;

public class PanelsFieldDrawer {
    private static final int CURVE_SAMPLES = 24;

    private final FieldManager field = PanelsField.INSTANCE.getField();
    private final ArrayDeque<Pose> trail = new ArrayDeque<>();

    private Path plannedPath = null;
    private UUID darkBgId = null;
    private UUID lightBgId = null;
    private Boolean appliedDarkField = null;

    public void setPlannedPath(Path path) {
        this.plannedPath = path;
    }

    public void clearTrail() {
        trail.clear();
    }

    public void draw(Follower follower) {
        draw(follower, false);
    }

    public void draw(Follower follower, boolean force) {
        if (follower == null) {
            return;
        }

        Pose pose = follower.pose();
        if (pose == null) {
            return;
        }

        recordTrailPoint(pose);

        if (!force && !field.getShouldUpdateCanvas()) {
            return;
        }

        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
        applyBackground();

        if (PanelsSettings.SHOW_ACTIVE_PATH) {
            Path activePath = (follower.following() && follower.currentPath() != null)
                    ? follower.currentPath()
                    : plannedPath;
            if (activePath != null) {
                drawPath(activePath);
                Pose endPose = activePath.endPose();
                if (endPose != null) {
                    field.setStyle("rgba(245, 158, 11, 0.35)", "#F59E0B", 0.8);
                    field.moveCursor(endPose.x(), endPose.y());
                    field.circle(1.8);
                }
            }

            if (follower.following()) {
                Pose closest = follower.closestPose();
                if (closest != null) {
                    field.setStyle("transparent", "#F43F5E", 0.7);
                    field.moveCursor(pose.x(), pose.y());
                    field.line(closest.x(), closest.y());

                    field.setStyle("#F59E0B", "#FFFFFF", 0.4);
                    field.moveCursor(closest.x(), closest.y());
                    field.circle(1.3);
                }
            }
        }

        if (PanelsSettings.SHOW_PATH_TRAIL && trail.size() >= 2) {
            field.setStyle("transparent", "#22C55E", 0.8);
            Pose prev = null;
            for (Pose pt : trail) {
                if (prev != null) {
                    field.moveCursor(prev.x(), prev.y());
                    field.line(pt.x(), pt.y());
                }
                prev = pt;
            }
        }

        if (PanelsSettings.SHOW_VELOCITY_VECTOR) {
            Velocity vel = follower.velocity();
            if (vel != null) {
                double speed = Math.hypot(vel.vx, vel.vy);
                if (speed > 1.0) {
                    double vecX = vel.vx * 0.25;
                    double vecY = vel.vy * 0.25;
                    double len = Math.hypot(vecX, vecY);
                    if (len > 24.0) {
                        double scale = 24.0 / len;
                        vecX *= scale;
                        vecY *= scale;
                    }
                    field.setStyle("transparent", "#A855F7", 0.9);
                    field.moveCursor(pose.x(), pose.y());
                    field.line(pose.x() + vecX, pose.y() + vecY);
                }
            }
        }

        drawRobot(pose);

        if (force) {
            field.setLastUpdate(0L);
        }
        field.update();
    }

    private void recordTrailPoint(Pose pose) {
        int maxPoints = Math.max(0, PanelsSettings.MAX_TRAIL_POINTS);
        if (maxPoints == 0) {
            trail.clear();
            return;
        }

        double minSpacing = Math.max(0.1, PanelsSettings.TRAIL_MIN_SPACING_INCHES);
        double minSpacingSq = minSpacing * minSpacing;
        Pose last = trail.peekLast();
        if (last == null) {
            trail.addLast(pose);
        } else {
            double dx = pose.x() - last.x();
            double dy = pose.y() - last.y();
            if (dx * dx + dy * dy >= minSpacingSq) {
                trail.addLast(pose);
            }
        }

        while (trail.size() > maxPoints) {
            trail.removeFirst();
        }
    }

    private void applyBackground() {
        boolean wantDark = PanelsSettings.USE_DARK_FIELD;
        if (appliedDarkField != null && appliedDarkField == wantDark && field.getCanvas().getBgID() != null) {
            return;
        }

        if (wantDark) {
            if (darkBgId == null) {
                UUID defaultId = field.getDefaultBgID();
                darkBgId = defaultId != null
                        ? defaultId
                        : field.registerImage(PanelsField.INSTANCE.getImages().getBIOBUZZ().getDARK());
            }
            field.setBackground(darkBgId);
        } else {
            if (lightBgId == null) {
                lightBgId = field.registerImage(PanelsField.INSTANCE.getImages().getBIOBUZZ().getLIGHT());
            }
            field.setBackground(lightBgId);
        }
        appliedDarkField = wantDark;
    }

    private void drawPath(Path path) {
        field.setStyle("transparent", "#38BDF8", 1.0);
        List<PathSegment> segments;
        try {
            segments = path.getSegments();
        } catch (IllegalStateException e) {
            segments = null;
        }

        if (segments != null && !segments.isEmpty()) {
            for (PathSegment segment : segments) {
                if (segment != null && segment.curve != null) {
                    drawCurve(segment.curve);
                }
            }
        } else if (path.curve != null) {
            drawCurve(path.curve);
        }
    }

    private void drawCurve(Curve curve) {
        Vector2D prev = curve.get(0.0);
        for (int i = 1; i <= CURVE_SAMPLES; i++) {
            double t = (double) i / CURVE_SAMPLES;
            Vector2D next = curve.get(t);
            field.moveCursor(prev.x(), prev.y());
            field.line(next.x(), next.y());
            prev = next;
        }
    }

    private void drawRobot(Pose pose) {
        double x = pose.x();
        double y = pose.y();
        double h = pose.heading();
        double cos = Math.cos(h);
        double sin = Math.sin(h);

        double halfL = Math.max(1.0, PanelsSettings.ROBOT_LENGTH) / 2.0;
        double halfW = Math.max(1.0, PanelsSettings.ROBOT_WIDTH) / 2.0;

        double flX = x + halfL * cos - halfW * sin;
        double flY = y + halfL * sin + halfW * cos;
        double frX = x + halfL * cos + halfW * sin;
        double frY = y + halfL * sin - halfW * cos;
        double brX = x - halfL * cos + halfW * sin;
        double brY = y - halfL * sin - halfW * cos;
        double blX = x - halfL * cos - halfW * sin;
        double blY = y - halfL * sin + halfW * cos;

        field.setStyle("transparent", "#60A5FA", 1.2);
        field.moveCursor(frX, frY);
        field.line(brX, brY);
        field.moveCursor(brX, brY);
        field.line(blX, blY);
        field.moveCursor(blX, blY);
        field.line(flX, flY);

        field.setStyle("transparent", "#FACC15", 1.8);
        field.moveCursor(flX, flY);
        field.line(frX, frY);

        field.setStyle("transparent", "#FACC15", 1.2);
        field.moveCursor(x, y);
        field.line(x + (halfL + 3.0) * cos, y + (halfL + 3.0) * sin);

        field.setStyle("#FFFFFF", "#2563EB", 0.5);
        field.moveCursor(x, y);
        field.circle(1.2);
    }
}

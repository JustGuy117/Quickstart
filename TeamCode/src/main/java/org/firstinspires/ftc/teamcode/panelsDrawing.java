package org.firstinspires.ftc.teamcode;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import java.util.ArrayList;
import java.util.List;


/*
Usage in your OpMode:
panelsDrawing drawing = new panelsDrawing();

// In init():
drawing.init();

// In loop():
drawing.updateFieldDraw(follower);
*/


/*
drawPoseHistory(follower.getPoseHistory())
drawRobot(follower.getPose());
sendPacket();

 */


public class panelsDrawing {


    public static final double ROBOT_RADIUS = 7.5;
    private static final int MAX_HISTORY_SIZE = 100;
    private static final FieldManager panelsField = PanelsField.INSTANCE.getField();

    private static final Style robotLook = new Style(
            "", "#E832FC", 0.75
    );
    private static final Style historyLook = new Style(
            "", "#4CAF50", 0.75
    );

    private final List<Pose> poseHistory = new ArrayList<>();

    public void init() {
        poseHistory.clear();
        panelsField.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
    }
    public void updateFieldDraw(Follower follower) {
        Pose currentPose = follower.pose();
        recordPose(currentPose);

        drawPoseHistory(poseHistory);
        drawRobot(currentPose);
        sendPacket();

    }
    private void recordPose(Pose pose) {
        if (pose == null || Double.isNaN(pose.x()) || Double.isNaN(pose.y())) {
            return;
        }
        // Only add a new point if the robot moved at least 0.5 inches
        if (poseHistory.isEmpty() || poseHistory.get(poseHistory.size() - 1).distance(pose) > 0.5) {
            if (poseHistory.size() >= MAX_HISTORY_SIZE) {
                poseHistory.remove(0);
            }
            poseHistory.add(pose);
        }
    }
    private void drawRobot(Pose pose, Style style) {
        if (pose == null || Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading())) {
            return;
        }

        panelsField.setStyle(style);
        panelsField.moveCursor(pose.x(), pose.y());
        panelsField.circle(ROBOT_RADIUS);

        Vector2D v = Vector2D.polar(ROBOT_RADIUS, pose.heading());
        double x1 = pose.x() + v.x() / 2.0, y1 = pose.y() + v.y() / 2.0;
        double x2 = pose.x() + v.x(), y2 = pose.y() + v.y();

        panelsField.setStyle(style);
        panelsField.moveCursor(x1, y1);
        panelsField.line(x2, y2);
    }

    private void drawRobot(Pose pose) {
        drawRobot(pose, robotLook);
    }

    private void drawPoseHistory(List<Pose> history, Style style) {
        if (history.size() < 2) {
            return;
        }

        panelsField.setStyle(style);
        for (int i = 0; i < history.size() - 1; i++) {
            Pose p1 = history.get(i);
            Pose p2 = history.get(i + 1);
            panelsField.moveCursor(p1.x(), p1.y());
            panelsField.line(p2.x(), p2.y());
        }
    }

    private void drawPoseHistory(List<Pose> history) {
        drawPoseHistory(history, historyLook);
    }

    private void sendPacket() {
        panelsField.update();
    }
}
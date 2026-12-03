package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;

public enum Cell {
    // "AUDIENCE" = toward the audience, "OTHER" = away from the audience.
    // pipeline = the Limelight pipeline that sees the tags for this cell.
    RED_AUDIENCE(Alliance.RED, 57.75, 57.75, 3),
    RED_OTHER(Alliance.RED, 57.75, 83.75, 2),
    BLUE_AUDIENCE(Alliance.BLUE, 83.75, 57.75, 0),
    BLUE_OTHER(Alliance.BLUE, 83.75, 83.75, 1);

    public final Alliance alliance;
    public final Pose pose;
    public final int pipeline;

    Cell(Alliance alliance, double x, double y, int pipeline) {
        this.alliance = alliance;
        this.pose = new Pose(x, y);
        this.pipeline = pipeline;
    }

    // NOT BEING USED CURRENTLY --- Returns the closest cell of either alliance.
    public static Cell closest(Pose robotPose) {
        Cell best = null;
        double bestDist = Double.MAX_VALUE;
        for (Cell cell : values()) {
            double dist = Math.hypot(cell.pose.x() - robotPose.x(), cell.pose.y() - robotPose.y());
            if (dist < bestDist) {
                bestDist = dist;
                best = cell;
            }
        }
        return best;
    }

    // Returns the closest cell belonging to the given alliance (other alliance's cells are ignored).
    public static Cell closest(Alliance alliance, Pose robotPose) {
        Cell best = null;
        double bestDist = Double.MAX_VALUE;
        for (Cell cell : values()) {
            if (cell.alliance != alliance) continue;
            double dist = Math.hypot(cell.pose.x() - robotPose.x(), cell.pose.y() - robotPose.y());
            if (dist < bestDist) {
                bestDist = dist;
                best = cell;
            }
        }
        return best;
    }
}

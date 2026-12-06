package org.firstinspires.ftc.teamcode.localization;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.vision.Limelight;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Cell;

public class Localizer {
    private final Follower follower;
    private final ElapsedTime timer;
    private KalmanFilter kalmanFilter;
    private Pose lastOdomPose;
    private final Limelight limelight;
    private final Alliance alliance;
    private Cell currentCell;

    public Localizer(HardwareMap hardwareMap, Follower follower, Pose startPose, Alliance alliance, boolean enableVision) {
        this.follower = follower;
        this.alliance = alliance;
        lastOdomPose = startPose;

        // Only our own alliance's cells/tags are used (we can't shoot at the other alliance's goals),
        // so start on the pipeline of our nearest cell.
        currentCell = Cell.closest(alliance, startPose);
        // If the Limelight isn't in the robot configuration, run without vision instead of crashing init.
        Limelight ll = null;
        if (enableVision) {
            try {
                ll = new Limelight(hardwareMap, currentCell.pipeline);
            } catch (RuntimeException e) {
                ll = null;
            }
        }
        limelight = ll;

        timer = new ElapsedTime();

        //TODO: TUNE INITIAL VARIANCE
        kalmanFilter = new KalmanFilter(startPose, 1.0, 1.0);
    }

    public void start() {
        timer.reset();
    }

    public void run() {
        if (limelight == null) return;

        double dt = timer.seconds();
        timer.reset();

        Pose odomPose = follower.pose();
        kalmanFilter.predict(
                odomPose.x() - lastOdomPose.x(),
                odomPose.y() - lastOdomPose.y(),
                dt,
                odomPose.heading()
        );
        lastOdomPose = odomPose;

        // Switch Limelight pipeline to match our nearest own-alliance cell.
        Cell nearest = Cell.closest(alliance, odomPose);
        if (nearest != currentCell) {
            currentCell = nearest;
            limelight.switchPipeline(currentCell.pipeline);
        }

        //TODO: TUNE LIMELIGHT VARIANCE
        Pose visionPose = limelight.getNewFieldPose();
        if (visionPose != null) {
            kalmanFilter.update(visionPose, 4.0, odomPose.heading());

            Pose fused = kalmanFilter.getPose();
            follower.setPose(fused);
            lastOdomPose = fused;
        }
    }

    /** Driver failsafe: the robot is at a known spot, so throw away the old pose estimate. */
    public void resetPose(Pose pose) {
        lastOdomPose = pose;
        kalmanFilter = new KalmanFilter(pose, 1.0, 1.0);
    }

    public void stop() {
        if (limelight != null) limelight.stop();
    }

    public Cell getCurrentCell() {
        return currentCell;
    }

    public Pose getPose() {
        return kalmanFilter.getPose();
    }
}
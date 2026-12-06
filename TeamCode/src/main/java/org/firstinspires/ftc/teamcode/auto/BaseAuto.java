package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
//import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Alliance;

public abstract class BaseAuto extends LinearOpMode {

    // Time for the flower servo to finish moving before the next step starts. TODO: TUNE
    //protected static final double FLOWER_MOVE_MS = 500;
    // Field width and length (in), used to mirror red poses to blue.
    protected static final double FIELD_SIZE = 141.5;

    protected final Alliance alliance;
    protected Robot robot;
    protected Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    protected BaseAuto(Alliance alliance) {
        this.alliance = alliance;
    }

    /** Build every pose with p(). Called at the start of runOpMode, before anything else. */
    protected abstract void buildPoses();

    /** Pose the robot starts at (already mirrored for the alliance, i.e. built with p()). */
    protected abstract Pose startPose();

    /** The full autonomous routine. Built after start is pressed. */
    protected abstract Command routine();

    /** Red-alliance coordinates (in, in, degrees) in; the pose for this OpMode's alliance out. */
    protected Pose p(double x, double y, double headingDeg) {
        Pose red = poseFactory.of(x, y, headingDeg);
        return alliance == Alliance.RED ? red : mirror(red);
    }

    /**
     * Red pose -> equivalent blue pose (180-degree rotation about the field center).
     * A rotation (unlike a one-axis flip) keeps turning direction, so tangent paths need no special handling.
     */
    protected static Pose mirror(Pose pose) {
        return new Pose(
                FIELD_SIZE - pose.x(),
                FIELD_SIZE - pose.y(),
                Angle.normalizeSigned(pose.heading() + Math.PI)
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        buildPoses();

        robot = new Robot();
        robot.initSubsystems(hardwareMap, startPose(), alliance);
        follower = robot.getFollower();
        follower.update();

        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Alliance", alliance);
            telemetry.addData("Start pose", startPose());
            telemetry.update();
        }
        if (isStopRequested()) return;

        schedule(routine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("Alliance", alliance);
            robot.telemetry(telemetry);
            if (follower.currentPath() != null) {
                telemetry.addData("Path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }
            telemetry.update();
        }

        // Robot.stop() also saves the final pose for teleop.
        robot.stop();
    }

    // ---------------------------------------------------------------- commands

    /** Follow a path with no mechanism changes. */
    protected Command drive(Path path) {
        return follow(follower, path);
    }

//    /** Put the flower down, and wait for the servo to get there. */
//    protected Command flowerDown() {
//        return sequential(instant(robot::flowerDown), waitMs(FLOWER_MOVE_MS));
//    }
//
//    /** Put the flower up, and wait for the servo to get there. */
//    protected Command flowerUp() {
//        return sequential(instant(robot::flowerUp), waitMs(FLOWER_MOVE_MS));
//    }
}

package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
//import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Alliance;

public abstract class BaseAuto extends LinearOpMode {

    // Max time to keep feeding before moving on (flywheel gating is handled inside Robot.shoot()).
    protected static final double SHOOT_SECONDS = 4.0;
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
            robot.turret(alliance);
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

    /** Feeds balls (only while the flywheel is at speed) for SHOOT_SECONDS, then stops. */
    protected Command shoot() {
        final ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(timer::reset)
                .setExecute(() -> robot.shoot(true))
                .setDone(() -> timer.seconds() >= SHOOT_SECONDS)
                .setEnd(interrupted -> robot.stopShooting())
                .requiring(robot);
    }

    /** Follow a path with no mechanism changes. */
    protected Command drive(Path path) {
        return follow(follower, path);
    }

    /** Drive a path while the flywheel tracks the shot RPM for the current distance; ends with the path. */
    protected Command driveAndSpinUp(Path path) {
        return deadline(
                follow(follower, path),
                infinite(robot::spinUp)
        );
    }

    /** Drive one or more paths with the intake running, then stop the intake. */
    protected Command driveAndIntake(Path... paths) {
        Command[] steps = new Command[paths.length + 2];
        steps[0] = startIntake();
        for (int i = 0; i < paths.length; i++) steps[i + 1] = follow(follower, paths[i]);
        steps[steps.length - 1] = stopIntake();
        return sequential(steps);
    }

    protected Command startIntake() {
        return instant(() -> robot.collect(true));
    }

    protected Command stopIntake() {
        return instant(() -> robot.collect(false));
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

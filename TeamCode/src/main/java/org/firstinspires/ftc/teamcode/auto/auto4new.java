package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "auto4new", group = "Autonomous")
public class auto4new extends LinearOpMode {

    // ---- Tuning ----
    private static final double SHOOT_SECONDS = 4.0;


    // Alliance whose goal cell these auto coordinates shoot at (these autos are not flipped per alliance).
    private static final Alliance ALLIANCE = Alliance.RED;

    private Robot robot;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(57.7048, 8, 90);
    private final Pose path1 = poseFactory.of(57.989, 29.749, 90);
    private final Pose point2 = poseFactory.of(11.5352, 46.7943, 176.8535);
    private final Pose point2Control1 = poseFactory.of(58.3691, 41.3258, 0);
    private final Pose point2Control2 = poseFactory.of(25.9217, 46.0331, 0);
    private final Pose point3 = poseFactory.of(23.7808, 46.2145, 177.2896);
    private final Pose point4 = poseFactory.of(58.7099, 114.6326, -89.3543);
    private final Pose point4Control1 = poseFactory.of(0.9991, 55.2477, 0);
    private final Pose point4Control2 = poseFactory.of(29.9503, 136.2063, 0);
    private final Pose point4Control3 = poseFactory.of(58.9116, 135.6068, 0);
    private final Pose point5 = poseFactory.of(47.5856, 131.0497, 90.6843);
    private final Pose point5Control1 = poseFactory.of(58.1335, 103.9807, 0);
    private final Pose point5Control2 = poseFactory.of(47.733, 110.0359, 0);
    private final Pose point6 = poseFactory.of(56.2634, 117.0037, -94.7756);
    private final Pose point6Control1 = poseFactory.of(47.2182, 110.3002, 0);
    private final Pose point6Control2 = poseFactory.of(55.3352, 104.8637, 0);
    private final Pose point7 = poseFactory.of(12.7256, 108.3619, -1.7134);
    private final Pose point7Control1 = poseFactory.of(56.4659, 134.3462, 0);
    private final Pose point7Control2 = poseFactory.of(24.954, 107.7201, 0);

    /** Feeds balls (only while the flywheel is at speed) for SHOOT_SECONDS, then stops. */
    private Command shoot() {
        final ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(timer::reset)
                .setExecute(() -> robot.shoot(true))
                .setDone(() -> timer.seconds() >= SHOOT_SECONDS)
                .setEnd(interrupted -> robot.stopShooting())
                .requiring(robot);
    }

    /** Drive a path while the flywheel tracks the shot RPM for the current distance; ends with the path. */
    private Command driveAndSpinUp(Path path) {
        return deadline(
                follow(follower, path),
                infinite(robot::spinUp)
        );
    }

    /** Drive a path with the intake running, then stop the intake. */
    private Command driveAndIntake(Path path) {
        return sequential(
                instant(() -> robot.collect(true)),
                follow(follower, path),
                instant(() -> robot.collect(false))
        );
    }

    public Command autoRoutine() {
        return sequential(
                driveAndSpinUp(path1()),
                shoot(),

                follow(follower, path2()),
                driveAndIntake(path3()),

                driveAndSpinUp(path4()),
                shoot(),

                driveAndIntake(path5()),

                driveAndSpinUp(path6()),
                shoot(),

                follow(follower, path7())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        robot = new Robot();
        robot.initSubsystems(hardwareMap, start, ALLIANCE);
        follower = robot.getFollower();
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            robot.turret(ALLIANCE);
            Scheduler.execute();

            robot.telemetry(telemetry);
            if (follower.currentPath() != null) {
                telemetry.addData("Path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }
            telemetry.update();
        }

        robot.savePose();
        robot.stop();
    }

    public Path path1() {
        return line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return curve(path1, point2Control1, point2Control2, point2).tangent();
    }

    public Path path3() {
        return line(point2, point3).reverseTangent();
    }

    public Path path4() {
        return curve(point3, point4Control1, point4Control2, point4Control3, point4).tangent();
    }

    public Path path5() {
        return curve(point4, point5Control1, point5Control2, point5).tangent();
    }

    public Path path6() {
        return curve(point5, point6Control1, point6Control2, point6).reverseTangent();
    }

    public Path path7() {
        return curve(point6, point7Control1, point7Control2, point7).reverseTangent();
    }
}
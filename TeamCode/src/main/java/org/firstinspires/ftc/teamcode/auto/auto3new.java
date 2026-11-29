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

@Autonomous(name = "auto3new", group = "Autonomous")
public class auto3new extends LinearOpMode {

    // ---- Tuning ----
    private static final double SHOOT_SECONDS = 4.0;


    // Alliance whose goal cell these auto coordinates shoot at (these autos are not flipped per alliance).
    private static final Alliance ALLIANCE = Alliance.RED;

    private Robot robot;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose path1 = poseFactory.of(56.2308, 26.3051, 90);
    private final Pose point2 = poseFactory.of(26.5946, 8.5987, 178.8806);
    private final Pose point2Control1 = poseFactory.of(57.2178, 46.1517, 0);
    private final Pose point2Control2 = poseFactory.of(21.146, 37.6126, 0);
    private final Pose point2Control3 = poseFactory.of(43.3018, 7.8303, 0);
    private final Pose point3 = poseFactory.of(6.2928, 8.602, 179.9908);
    private final Pose point4 = poseFactory.of(27.221, 8.6664, -179.8236);
    private final Pose point5 = poseFactory.of(56.2219, 123.0897, -69.5174);
    private final Pose point5Control1 = poseFactory.of(57.3768, 4.7586, 0);
    private final Pose point5Control2 = poseFactory.of(21.7635, 58.9902, 0);
    private final Pose point5Control3 = poseFactory.of(20.062, 105.0914, 0);
    private final Pose point5Control4 = poseFactory.of(62.9927, 107.3148, 0);
    private final Pose point6 = poseFactory.of(30.7651, 125.4698, -118.0795);
    private final Pose point6Control1 = poseFactory.of(55.9984, 134.1615, 0);
    private final Pose point6Control2 = poseFactory.of(37.9192, 120.3148, 0);
    private final Pose point6Control3 = poseFactory.of(26.0595, 116.9347, 0);
    private final Pose point7 = poseFactory.of(36.8377, 129.3931, 32.8653);
    private final Pose point8 = poseFactory.of(55.9217, 122.7757, 35.1741);
    private final Pose point8Control1 = poseFactory.of(49.5367, 118.1746, 0);
    private final Pose point9 = poseFactory.of(9.3695, 60.699, -93.2619);
    private final Pose point9Control1 = poseFactory.of(55.7643, 107.5432, 0);
    private final Pose point9Control2 = poseFactory.of(29.9878, 78.0767, 0);
    private final Pose point9Control3 = poseFactory.of(9.9258, 75.7562, 0);
    private final Pose point10 = poseFactory.of(56.3777, 26.5269, 87.6979);
    private final Pose point10Control1 = poseFactory.of(7.0579, 46.1476, 0);
    private final Pose point10Control2 = poseFactory.of(22.137, 15.6085, 0);
    private final Pose point10Control3 = poseFactory.of(55.9886, 3.9812, 0);
    private final Pose point11 = poseFactory.of(8.9144, 101.77, 88.9372);
    private final Pose point11Control1 = poseFactory.of(55.7667, 54.5392, 0);
    private final Pose point11Control2 = poseFactory.of(8.4502, 39.8401, 0);
    private final Pose point11Control3 = poseFactory.of(8.3695, 73.2235, 0);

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
    private Command driveAndIntake(Path... paths) {
        Command[] steps = new Command[paths.length + 2];
        steps[0] = instant(() -> robot.collect(true));
        for (int i = 0; i < paths.length; i++) steps[i + 1] = follow(follower, paths[i]);
        steps[steps.length - 1] = instant(() -> robot.collect(false));
        return sequential(steps);
    }

    public Command autoRoutine() {
        return sequential(
                driveAndSpinUp(path1()),
                shoot(),

                follow(follower, path2()),
                driveAndIntake(path3(), path4()),

                driveAndSpinUp(path5()),
                shoot(),

                follow(follower, path6()),
                driveAndIntake(path7()),

                driveAndSpinUp(path8()),
                shoot(),

                driveAndIntake(path9()),

                driveAndSpinUp(path10()),
                shoot(),

                follow(follower, path11())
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
        return curve(path1, point2Control1, point2Control2, point2Control3, point2).tangent();
    }

    public Path path3() {
        return line(point2, point3).tangent();
    }

    public Path path4() {
        return line(point3, point4).reverseTangent();
    }

    public Path path5() {
        return curve(point4, point5Control1, point5Control2, point5Control3, point5Control4, point5).reverseTangent();
    }

    public Path path6() {
        return curve(point5, point6Control1, point6Control2, point6Control3, point6).reverseTangent();
    }

    public Path path7() {
        return line(point6, point7).tangent();
    }

    public Path path8() {
        return curve(point7, point8Control1, point8).tangent();
    }

    public Path path9() {
        return curve(point8, point9Control1, point9Control2, point9Control3, point9).tangent();
    }

    public Path path10() {
        return curve(point9, point10Control1, point10Control2, point10Control3, point10).tangent();
    }

    public Path path11() {
        return curve(point10, point11Control1, point11Control2, point11Control3, point11).tangent();
    }
}
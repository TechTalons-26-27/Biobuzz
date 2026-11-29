package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.infinite;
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

@Autonomous(name = "auto1new", group = "Autonomous")
public class auto1new extends LinearOpMode {

    // Max time to keep feeding before moving on (flywheel gating is handled inside Robot.shoot()).
    private static final double SHOOT_SECONDS = 4.0;


    // Alliance whose goal cell these auto coordinates shoot at (these autos are not flipped per alliance).
    private static final Alliance ALLIANCE = Alliance.RED;

    private Robot robot;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56.4617, 8, 90);
    private final Pose shootPose = poseFactory.of(56.6925, 21.9192, 90);
    private final Pose point2 = poseFactory.of(10.1436, 101.8499, 90.0475);
    private final Pose point2Control1 = poseFactory.of(57.4527, 42.0008, 0);
    private final Pose point2Control2 = poseFactory.of(12.2202, 25.0653, 0);
    private final Pose point2Control3 = poseFactory.of(10.1297, 75.9331, 0);

    private Command spinUp;
    private Command shoot;

    public Command autoRoutine() {
        return sequential(
                // Drive to the shooting spot while the flywheel tracks the shot RPM for the
                // current distance; spinUp runs until the path (the deadline) finishes.
                deadline(
                        follow(follower, path1()),
                        spinUp
                ),
                shoot,
                follow(follower, path2())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        // Same subsystems as teleop: correct motor directions, hardware names and velocity PIDF.
        robot = new Robot();
        robot.initSubsystems(hardwareMap, start, ALLIANCE);
        follower = robot.getFollower();
        follower.update();

        spinUp = infinite(robot::spinUp);

        final ElapsedTime shootTimer = new ElapsedTime();
        shoot = Command.build()
                .setStart(shootTimer::reset)
                .setExecute(() -> robot.shoot(true))
                .setDone(() -> shootTimer.seconds() >= SHOOT_SECONDS)
                .setEnd(interrupted -> robot.stopShooting())
                .requiring(robot);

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

        // Hand the final pose to teleop.
        robot.savePose();
        robot.stop();
    }

    public Path path1() {
        return line(start, shootPose).linear(start, shootPose);
    }

    public Path path2() {
        return curve(shootPose, point2Control1, point2Control2, point2Control3, point2).tangent();
    }
}
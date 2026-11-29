package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.parallel;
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

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Cell;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

@Autonomous(name = "auto1new", group = "Autonomous")
public class auto1new extends LinearOpMode {

    // Max time to keep feeding before moving on (flywheel gating is handled inside Shooter).
    private static final double SHOOT_SECONDS = 4.0;


    // Alliance whose goal cell these auto coordinates shoot at (these autos are not flipped per alliance).
    private static final Alliance ALLIANCE = Alliance.RED;

    /** Distance (in) from a pose to the closest goal cell of ALLIANCE, same as Robot.distanceToGoal(). */
    private static double distanceFrom(Pose pose) {
        Pose goal = Cell.closest(ALLIANCE, pose).pose;
        return Math.hypot(goal.x() - pose.x(), goal.y() - pose.y());
    }

    private Follower follower;
    private Intake intake;
    private Outtake outtake;
    private Shooter shooter;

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
                // Drive to the shooting spot while the flywheel spins up (spinUp finishes instantly,
                // the flywheel keeps its target RPM until something changes it).
                parallel(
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
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // Same subsystems as teleop: correct motor directions, hardware names and velocity PIDF.
        intake = new Intake(hardwareMap);
        outtake = new Outtake(hardwareMap);
        shooter = new Shooter(outtake, intake);

        spinUp = instant(() -> shooter.spinUp(distanceFrom(shootPose)));

        final ElapsedTime shootTimer = new ElapsedTime();
        shoot = Command.build()
                .setStart(shootTimer::reset)
                .setExecute(() -> shooter.update(true, distanceFrom(shootPose)))
                .setDone(() -> shootTimer.seconds() >= SHOOT_SECONDS)
                .setEnd(interrupted -> shooter.stopShooting())
                .requiring(shooter);

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            shooter.telemetry(telemetry);
            telemetry.update();
        }

        // Hand the final pose to teleop.
        PoseStorage.currentPose = follower.pose();
        outtake.stop();
        intake.stop();
    }

    public Path path1() {
        return line(start, shootPose).linear(start, shootPose);
    }

    public Path path2() {
        return curve(shootPose, point2Control1, point2Control2, point2Control3, point2).tangent();
    }
}
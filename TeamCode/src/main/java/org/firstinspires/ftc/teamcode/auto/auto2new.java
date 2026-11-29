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
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.util.HardwareNames;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Cell;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

import java.util.List;

@Autonomous(name = "auto2new", group = "Autonomous")
public class auto2new extends LinearOpMode {

    // ---- Tuning ----
    private static final double SHOOT_SECONDS = 4.0;
    // Don't wait for the tag forever; start anyway after this long.
    private static final double TAG_TIMEOUT_SECONDS = 3.0;


    /** Distance (in) from a pose to the closest goal cell of the selected alliance, same as Robot.distanceToGoal(). */
    private double distanceFrom(Pose pose) {
        Pose goal = Cell.closest(isRed ? Alliance.RED : Alliance.BLUE, pose).pose;
        return Math.hypot(goal.x() - pose.x(), goal.y() - pose.y());
    }

    private Follower follower;
    private Intake intake;
    private Outtake outtake;
    private Shooter shooter;
    private Limelight3A limelight;

    // ---- Alliance selection (during init: gamepad1 X = blue, gamepad1 B = red) ----
    private boolean isRed = false;   // default blue
    private static final int[] RED_TAG_IDS  = {30, 31, 32, 33};
    private static final int[] BLUE_TAG_IDS = {38, 39, 40, 41};
    private static final int RED_PIPELINE = 0;
    private static final int BLUE_PIPELINE = 1;
    private static final double FIELD_SIZE = 144;

    private static final boolean PATHS_DRAWN_FOR_RED = false;
    // true = red/blue are 180-degree rotations; false = left/right mirror images
    private static final boolean FIELD_IS_ROTATIONAL = true;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private Pose start, path1Start, path1, point2, point2Control1, point2Control2;
    private Pose point3Start, point3, point4, point4Control1, point4Control2;
    private Pose point5, point5Control1, point5Control2;

    private Command waitForTag;

    /** Original-alliance coordinates in, correct-for-selected-alliance Pose out. */
    private Pose pose(double x, double y, double headingDeg) {
        if (isRed == PATHS_DRAWN_FOR_RED) return poseFactory.of(x, y, headingDeg);

        double nx = FIELD_SIZE - x;
        double ny;
        double h;
        if (FIELD_IS_ROTATIONAL) {
            ny = FIELD_SIZE - y;
            h = headingDeg + 180;
        } else {
            ny = y;
            h = 180 - headingDeg;
        }
        while (h > 180) h -= 360;
        while (h <= -180) h += 360;
        return poseFactory.of(nx, ny, h);
    }

    private void buildPoses() {
        start = pose(59.3028, 132.8351, 90);
        path1Start = pose(59.3028, 132.8351, -90);
        path1 = pose(59.1798, 109.7708, -90);
        point2 = pose(47.1011, 130.264, 88.4289);
        point2Control1 = pose(56.8708, 99.9079, 0);
        point2Control2 = pose(46.1337, 98.9124, 0);
        point3Start = pose(47.1011, 130.264, 90);
        point3 = pose(47.0014, 115.9687, 90);
        point4 = pose(58.9848, 109.9407, -97.1106);
        point4Control1 = pose(48.0135, 129.9461, 0);
        point4Control2 = pose(61.4697, 128.7663, 0);
        point5 = pose(8.9539, 107.4517, 179.4141);
        point5Control1 = pose(54.1146, 84.7831, 0);
        point5Control2 = pose(32.1978, 107.4382, 0);
    }

    /** Feeds balls (only while the flywheel is at speed) for SHOOT_SECONDS, then stops. */
    private Command shoot(double distance) {
        final ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(timer::reset)
                .setExecute(() -> shooter.update(true, distance))
                .setDone(() -> timer.seconds() >= SHOOT_SECONDS)
                .setEnd(interrupted -> shooter.stopShooting())
                .requiring(shooter);
    }

    public Command autoRoutine() {
        return sequential(
                waitForTag,
                // Pre-spin the flywheel while driving to the first shooting spot.
                parallel(
                        follow(follower, path1()),
                        instant(() -> shooter.spinUp(distanceFrom(path1)))
                ),
                shoot(distanceFrom(path1)),
                follow(follower, path2()),
                // Intake runs while driving over the balls, then stops.
                instant(() -> intake.update(true)),
                follow(follower, path3()),
                parallel(
                        follow(follower, path4()),
                        instant(() -> shooter.spinUp(distanceFrom(point4)))
                ),
                instant(intake::stop),
                shoot(distanceFrom(point4)),
                follow(follower, path5())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);

        intake = new Intake(hardwareMap);
        outtake = new Outtake(hardwareMap);
        shooter = new Shooter(outtake, intake);

        limelight = hardwareMap.get(Limelight3A.class, HardwareNames.LIMELIGHT);
        limelight.pipelineSwitch(isRed ? RED_PIPELINE : BLUE_PIPELINE);
        limelight.start();

        final ElapsedTime tagTimer = new ElapsedTime();
        waitForTag = Command.build()
                .setStart(tagTimer::reset)
                .setDone(() -> goalTagVisible() || tagTimer.seconds() >= TAG_TIMEOUT_SECONDS);

        // ---- Init loop: pick alliance, keep start pose in sync ----
        buildPoses();
        follower.setPose(start);
        follower.update();
        while (!isStarted() && !isStopRequested()) {
            boolean wasRed = isRed;
            if (gamepad1.b) isRed = true;
            if (gamepad1.x) isRed = false;
            if (isRed != wasRed) {
                limelight.pipelineSwitch(isRed ? RED_PIPELINE : BLUE_PIPELINE);
                buildPoses();
                follower.setPose(start);
                follower.update();
            }
            telemetry.addData("Alliance", isRed ? "RED" : "BLUE");
            telemetry.addLine("gamepad1: X = blue, B = red");
            telemetry.addData("Goal tag visible", goalTagVisible());
            telemetry.update();
        }
        if (isStopRequested()) return;

        // Paths are built when autoRoutine() runs, after the alliance is final.
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("Alliance", isRed ? "RED" : "BLUE");
            telemetry.addData("Goal tag visible", goalTagVisible());
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            shooter.telemetry(telemetry);
            telemetry.update();
        }

        PoseStorage.currentPose = follower.pose();
        outtake.stop();
        intake.stop();
        limelight.stop();
    }

    private boolean goalTagVisible() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return false;

        int[] ids = isRed ? RED_TAG_IDS : BLUE_TAG_IDS;
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        for (LLResultTypes.FiducialResult tag : tags) {
            for (int id : ids) {
                if (tag.getFiducialId() == id) return true;
            }
        }
        return false;
    }

    public Path path1() {
        return line(path1Start, path1).linear(path1Start, path1);
    }

    public Path path2() {
        return curve(path1, point2Control1, point2Control2, point2).tangent();
    }

    public Path path3() {
        return line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return curve(point3, point4Control1, point4Control2, point4).tangent();
    }

    public Path path5() {
        return curve(point4, point5Control1, point5Control2, point5).tangent();
    }
}
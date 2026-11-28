package org.firstinspires.ftc.teamcode.auto;
import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.behaviors.BlockedBehavior;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@Autonomous(name = "auto2", group = "Autonomous")
public class auto2 extends LinearOpMode {

    private Follower follower;
    private DcMotor stages;
    private DcMotor outtake;
    private DcMotor intake;

    private Servo finger;

    private Limelight3A limelight;

    // ---- Alliance selection (during init: gamepad1 X = blue, gamepad1 B = red) ----
    private boolean isRed = false;   // default blue
    private static final int[] RED_TAG_IDS  = {30, 31, 32, 33};
    private static final int[] BLUE_TAG_IDS = {38, 39, 40, 41};
    // Limelight pipeline index for each alliance's tags -- set these to match your Limelight config.
    private static final int RED_PIPELINE = 0;
    private static final int BLUE_PIPELINE = 1;
    private static final double FIELD_SIZE = 144; // Pedro field width, used for flipping

    // Which alliance the coordinates in buildPoses() were originally drawn for.
    private static final boolean PATHS_DRAWN_FOR_RED = false;
    // true  = red/blue are 180-degree rotations of each other (what the field diagram shows)
    // false = red/blue are left/right mirror images of each other
    private static final boolean FIELD_IS_ROTATIONAL = true;

    double block = 0;
    double open = 0;

    double intakePower = 0;

    double outtakePower = 0;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Poses are written for the alliance set by PATHS_DRAWN_FOR_RED; buildPoses() flips them for the other one.
    private Pose start;
    private Pose path1Start;
    private Pose path1;
    private Pose point2;
    private Pose point2Control1;
    private Pose point2Control2;
    private Pose point3Start;
    private Pose point3;
    private Pose point4;
    private Pose point4Control1;
    private Pose point4Control2;
    private Pose point5;
    private Pose point5Control1;
    private Pose point5Control2;

    private Command runintake;
    private Command runouttake;

    private Command rampupouttake;
    private Command unintake;
    private Command hold;
    private Command timedActionSequence;
    private Command WarmUp;
    private Command waitForTag;

    /** Original-alliance coordinates in, correct-for-selected-alliance Pose out. */
    private Pose pose(double x, double y, double headingDeg) {
        if (isRed == PATHS_DRAWN_FOR_RED) return poseFactory.of(x, y, headingDeg);

        double nx = FIELD_SIZE - x;
        double ny;
        double h;
        if (FIELD_IS_ROTATIONAL) {      // rotate 180 degrees about the field center
            ny = FIELD_SIZE - y;
            h = headingDeg + 180;
        } else {                        // mirror left/right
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

    public Command autoRoutine() {
        return sequential(
                waitForTag,                      // holds here until one of our alliance's tags is seen
                follow(follower, path1()),
                timedActionSequence,
                follow(follower, path2()),
                runintake,
                follow(follower, path3()),
                follow(follower, path4()),
                timedActionSequence,
                follow(follower, path5())
        );
    }
//    public Command autoRoutine() {
//        return sequential(
//                follow(follower, path1()),
//                follow(follower, path2()),
//                follow(follower, path3()),
//                follow(follower, path4()),
//                follow(follower, path5())
//        );
//    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);

        stages = hardwareMap.get(DcMotor.class, "stage1");
        outtake = hardwareMap.get(DcMotor.class, "outtake");
        intake = hardwareMap.get(DcMotor.class, "intake");
        finger = hardwareMap.get(Servo.class, "finger");
        stages.setDirection(DcMotor.Direction.FORWARD);

        limelight = hardwareMap.get(Limelight3A.class, "limelight"); // name must match your config
        limelight.pipelineSwitch(isRed ? RED_PIPELINE : BLUE_PIPELINE);
        limelight.start();

        waitForTag = Command.build()
                .setDone(this::goalTagVisible);

        runintake = Command.build()
                .setExecute(() -> {intake.setPower(intakePower); stages.setPower(intakePower); finger.setPosition(block); })
                .setDone(() -> intake.getCurrentPosition() >1000)
                .setEnd(endCondition -> {intake.setPower(0); stages.setPower(0); })
                .requiring(intake);

        rampupouttake = Command.build()
                .setExecute(() ->{ outtake.setPower(outtakePower); })
                .setDone(() -> outtake.getCurrentPosition() >1000)
                .setEnd(endCondition ->{ outtake.setPower(0); })
                .requiring(outtake);

        runouttake = Command.build()
                .setStart(() -> {
                    outtake.setTargetPosition(1000);
                    outtake.setMode(
                            DcMotor.RunMode.RUN_TO_POSITION
                    );
                    intake.setPower(0.7);
                    stages.setPower(0.7);
                    outtake.setPower(0.7);
                    finger.setPosition(open);
                })
                .setDone(() ->
                        Math.abs(
                                outtake.getTargetPosition()
                                        - outtake.getCurrentPosition()
                        ) < 15
                )
                .setEnd(endCondition ->{
                            outtake.setPower(0);
                            intake.setPower(0);
                            stages.setPower(0);
                            finger.setPosition(block);
                        }
                )
                .requiring(outtake);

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

        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("Alliance", isRed ? "RED" : "BLUE");
            telemetry.addData("Goal tag visible", goalTagVisible());
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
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
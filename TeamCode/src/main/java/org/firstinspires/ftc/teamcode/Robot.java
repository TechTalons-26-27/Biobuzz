package org.firstinspires.ftc.teamcode;


import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;


import org.firstinspires.ftc.robotcore.external.Telemetry;
//import org.firstinspires.ftc.teamcode.localization.Localizer;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.drive.Drive;
//import org.firstinspires.ftc.teamcode.subsystems.flower.Flower;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Cell;
import org.firstinspires.ftc.teamcode.util.PoseStorage;


public class Robot {
    Drive drive;
    Intake intake;
    Outtake outtake;
    //    Limelight limelight;
    //Localizer localizer;
    Turret turret;
    //Flower flower;
    Follower follower;
    Alliance alliance;

    // TODO: real spots. Where the driver parks the robot before resetting localization.
    private static final Pose RED_RESET_POSE  = new Pose(9, 132.5, Math.toRadians(90));
    private static final Pose BLUE_RESET_POSE = new Pose(132.5, 132.5, Math.toRadians(90));


    /** Vision OFF (what the autos use). */
    public void initSubsystems(HardwareMap hardwareMap, Pose startPose, Alliance alliance) {
        initSubsystems(hardwareMap, startPose, alliance, false);
    }

    public void initSubsystems(HardwareMap hardwareMap, Pose startPose, Alliance alliance, boolean enableVision) {
        this.alliance = alliance;
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        //localizer = new Localizer(hardwareMap, follower, startPose, alliance, enableVision);
        drive = new Drive(follower, alliance.offsetHeading);
        turret = new Turret(hardwareMap);
//        limelight = new Limelight(hardwareMap, 0);

        intake = new Intake(hardwareMap);
        outtake = new Outtake(hardwareMap);
        //flower = new Flower(hardwareMap);
    }


    public void drive(double forward, double lateral, double rotate) {
        drive.update(forward, lateral, rotate);
    }


    public void start(double curTime) {
        //localizer.start();
        drive.start(curTime);
    }


    /**
     * Hold to shoot. The flywheel targets the shot-table RPM for the current distance, and
     * balls are fed only while it is at speed, so feeding pauses on its own while it recovers.
     * While held this uses the intake, so don't also call collect() in the same loop.
     * When released, only the flywheel is touched (it drops back to idle).
     */
    public void shoot(boolean held) {
        if (held) {
            outtake.aimAt(distanceToGoal());
            if (outtake.isReadyToFeed()) {
                intake.feed();
            } else {
                intake.hold();
            }
        } else {
            outtake.idle();
        }
    }

    /** Hold to collect balls from the field. Only touches the intake. */
    public void collect(boolean held) {
        if (held) {
            intake.collect();
        }
    }

    /** Run the intake backwards to clear a jam. Only touches the intake. */
    public void reverse() {
        intake.reverse();
    }

    /** Idle: intake off, stage1 pulls back slightly so balls don't creep into the flywheel. */
    public void holdIntake() {
        intake.hold();
    }

//    public void flowerUp() {
//        flower.up();
//    }
//
//    public void flowerDown() {
//        flower.down();
//    }
//
//    /** Switch the flower between up and down. */
//    public void toggleFlower() {
//        flower.toggle();
//    }

    /** Pre-spin to the shot RPM without feeding (e.g. while driving to the shooting spot in auto). */
    public void spinUp() {
        outtake.aimAt(distanceToGoal());
    }

    /** Stop feeding and drop the flywheel back to idle. */
    public void stopShooting() {
        intake.stop();
        outtake.idle();
    }

    public void stop() {
        savePose();
        drive.stop();
        intake.stop();
        outtake.stop();
        //localizer.stop();
    }

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }

    public boolean isOuttakeAtSpeed() {
        return outtake.isAtSpeed();
    }


    public double distanceToGoal() {
        Pose pose = drive.getPose();
        Pose goal = Cell.closest(alliance, pose).pose;
        return Math.hypot(goal.x() - pose.x(), goal.y() - pose.y());
    }


    public Follower getFollower() {
        return follower;
    }


    public void savePose() {
        PoseStorage.currentPose = drive.getPose();
    }


    public void telemetry(Telemetry telemetry) {
        drive.telemetry(telemetry);
        telemetry.addData("Distance to goal (in)", "%.1f", distanceToGoal());
        outtake.telemetry(telemetry);
        intake.telemetry(telemetry);
    }

//    public void switchLLPipeline(int pipeline) {
//        limelight.switchPipeline(pipeline);
//    }

    public Pose getPose() {
        return drive.getPose();
    }

    public double track(double curTime, Pose targetPose) {
//        localizer.run();
        return drive.track(drive.getPose(), targetPose, curTime);
    }

    public void turret(Alliance alliance) {
        Pose pose = drive.getPose();
        Cell target = Cell.closest(alliance, pose);
        turret.update(pose, target.pose);
    }

    /** Failsafe: localization has failed, so point the turret straight forward (no pose used). */
    public void turretForward() {
        turret.setForward();
    }

    /** Failsafe: the robot is parked at its alliance's reset spot, so set the pose to that spot. */
    public void resetLocalization() {
        Pose pose = alliance == Alliance.RED ? RED_RESET_POSE : BLUE_RESET_POSE;
        drive.updatePose(pose);
        //localizer.resetPose(pose);
    }

//    public void localize() {
//        localizer.run();
//    }
}
package org.firstinspires.ftc.teamcode;


import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;


import org.firstinspires.ftc.robotcore.external.Telemetry;
//import org.firstinspires.ftc.teamcode.localization.Localizer;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.drive.Drive;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.PoseStorage;


public class Robot {
    Drive drive;
    //    Limelight limelight;
    //Localizer localizer;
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
//        limelight = new Limelight(hardwareMap, 0);
    }


    public void drive(double forward, double lateral, double rotate) {
        drive.update(forward, lateral, rotate);
    }


    public void start(double curTime) {
        //localizer.start();
        drive.start(curTime);
    }

    public void stop() {
        savePose();
        drive.stop();
        //localizer.stop();
    }

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }


    public Follower getFollower() {
        return follower;
    }


    public void savePose() {
        PoseStorage.currentPose = drive.getPose();
    }


    public void telemetry(Telemetry telemetry) {
        drive.telemetry(telemetry);
    }

    public Pose getPose() {
        return drive.getPose();
    }

    public double track(double curTime, Pose targetPose) {
        return drive.track(drive.getPose(), targetPose, curTime);
    }

    /** Failsafe: the robot is parked at its alliance's reset spot, so set the pose to that spot. */
    public void resetLocalization() {
        Pose pose = alliance == Alliance.RED ? RED_RESET_POSE : BLUE_RESET_POSE;
        drive.updatePose(pose);
        //localizer.resetPose(pose);
    }
}

package org.firstinspires.ftc.teamcode.teleOp;


import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.PoseStorage;


public abstract class BaseTeleOp extends OpMode {

    private static final boolean ENABLE_VISION = false;

    protected final Alliance alliance;
    protected Robot robot;
    protected double forward, lateral, rotate;

    protected BaseTeleOp(Alliance alliance) {
        this.alliance = alliance;
    }

    @TeleOp(name = "Red TeleOp", group = "TeleOp")
    public static class Red extends BaseTeleOp {
        public Red() { super(Alliance.RED); }
    }

    @TeleOp(name = "Blue TeleOp", group = "TeleOp")
    public static class Blue extends BaseTeleOp {
        public Blue() { super(Alliance.BLUE); }
    }

    @Override
    public void init() {
        Pose startPose = PoseStorage.currentPose;

        robot = new Robot();
        // Vision fusion is OFF until Limelight.getNewFieldPose() converts Limelight field coordinates
        // (meters, origin at field center) into Pedro coordinates (inches, origin at field corner).
        // Enabling it before that transform exists corrupts the pose. Flip to true once it is done.
        robot.initSubsystems(hardwareMap, startPose, alliance, ENABLE_VISION);
    }


    @Override
    public void start() {
        resetRuntime();
        robot.start(getRuntime());
    }


    @Override
    public void loop() {

        forward = -gamepad1.left_stick_y;
        lateral = -gamepad1.left_stick_x;
        rotate = -gamepad1.right_stick_x;

        robot.drive(forward, lateral, rotate);   // follower.update() reads the Pinpoint
        robot.localize();                         // right after, so a vision write loses almost no motion

        robot.turret(alliance);

        boolean shooting = gamepad1.right_trigger > 0.2;
        robot.shoot(shooting);
        if (!shooting) {
            robot.collect(gamepad1.left_trigger > 0.2);
        }

        robot.telemetry(telemetry);
    }


    @Override
    public void stop() {
        if (robot != null) robot.stop();
    }
}
package org.firstinspires.ftc.teamcode.teleOp;


import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;


import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.HardwareNames;
import org.firstinspires.ftc.teamcode.util.PoseStorage;


public abstract class BaseTeleOp extends OpMode {

    private static final boolean ENABLE_VISION = false;

    private static final double OUTTAKE_POWER = 1.0;
    private static final double COLLECT_INTAKE_POWER = 1.0;
    private static final double COLLECT_STAGE_POWER = -0.2;
    private static final double FEED_INTAKE_POWER = 1.0;
    private static final double FEED_STAGE_POWER = 1.0;
    private static final double HOLD_STAGE_POWER = -0.2;   // keeps balls out of the flywheel
    private static final double FLOWER_UP = 0.9;
    private static final double FLOWER_DOWN = 0.6;

    protected final Alliance alliance;
    protected Robot robot;
    protected double forward, lateral, rotate;

    private DcMotor intake, stage1, outtake;
    private Servo flower;
    private boolean spinUp = false;   // flywheel on, toggled by the operator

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

        intake = hardwareMap.get(DcMotor.class, HardwareNames.INTAKE);
        stage1 = hardwareMap.get(DcMotor.class, HardwareNames.STAGE1);
        outtake = hardwareMap.get(DcMotor.class, HardwareNames.OUTTAKE);
        flower = hardwareMap.get(Servo.class, HardwareNames.FLOWER);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        stage1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stage1.setDirection(DcMotor.Direction.REVERSE);

        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setDirection(DcMotor.Direction.REVERSE);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        flower.setPosition(FLOWER_UP);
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

        // Failsafe: Y = robot is on the reset spot, reset localization.
        if (gamepad1.yWasPressed()) robot.resetLocalization();

        // Operator (gamepad2):
        //   RB = toggle flywheel spin-up, RT = shoot (flywheel + feed),
        //   LB = reverse intake, LT = collect, nothing = hold.
        if (gamepad2.rightBumperWasPressed()) spinUp = !spinUp;
        boolean shooting = gamepad2.right_trigger > 0.2;

        outtake.setPower(spinUp || shooting ? OUTTAKE_POWER : 0);

        if (shooting) {
            intake.setPower(FEED_INTAKE_POWER);
            stage1.setPower(FEED_STAGE_POWER);
        } else if (gamepad2.left_bumper) {
            intake.setPower(-COLLECT_INTAKE_POWER);
            stage1.setPower(-COLLECT_STAGE_POWER);
        } else if (gamepad2.left_trigger > 0.2) {
            intake.setPower(COLLECT_INTAKE_POWER);
            stage1.setPower(COLLECT_STAGE_POWER);
        } else {
            intake.setPower(0);
            stage1.setPower(HOLD_STAGE_POWER);
        }

        // Flower: gamepad2 A = down, B = up.
        if (gamepad2.aWasPressed()) flower.setPosition(FLOWER_DOWN);
        if (gamepad2.bWasPressed()) flower.setPosition(FLOWER_UP);

        telemetry.addData("Flywheel", spinUp || shooting ? "ON" : "off");
        telemetry.addData("Flower", flower.getPosition() == FLOWER_UP ? "up" : "down");
        telemetry.addData("Intake / Stage1 power", "%.2f / %.2f", intake.getPower(), stage1.getPower());
        robot.telemetry(telemetry);
    }


    @Override
    public void stop() {
        if (intake != null) intake.setPower(0);
        if (stage1 != null) stage1.setPower(0);
        if (outtake != null) outtake.setPower(0);
        if (robot != null) robot.stop();
    }
}

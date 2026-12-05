package org.firstinspires.ftc.teamcode.teleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Intake test 11/30")
public class intakeTest extends OpMode {

    private DcMotor intake;

    private DcMotor stage1;


    @Override
    public void init() {

        // Hardware mapping
        intake = hardwareMap.get(DcMotor.class, "intake");
        stage1 = hardwareMap.get(DcMotor.class, "stage1");

        // Motor direction
        intake.setDirection(DcMotor.Direction.FORWARD);
        stage1.setDirection(DcMotor.Direction.FORWARD);

        // Brake when power is 0
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        stage1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {

        if (gamepad1.left_trigger_pressed) {
            intake.setPower(1);
            stage1.setPower(0.5);
        } else {
            intake.setPower(0);
            stage1.setPower(0);
        }

        telemetry.addData("trigger pressed", gamepad1.left_trigger_pressed);
        telemetry.addData("Intake Power", intake.getPower());
        telemetry.addData("Stage1 Power", stage1.getPower());
        telemetry.update();
    }
}
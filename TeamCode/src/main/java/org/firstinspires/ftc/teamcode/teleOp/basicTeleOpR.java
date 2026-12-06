package org.firstinspires.ftc.teamcode.teleOp;


import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;


import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.util.HardwareNames;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.util.Range;


@TeleOp(name = "Basic TeleOp (Robot-centric) v15", group = "test drive")
public class basicTeleOpR extends LinearOpMode {
    // All DcMotors
    private DcMotor FrontLeft;
    private DcMotor FrontRight;
    private DcMotor BackLeft;
    private DcMotor BackRight;

    // global variables
    double y, x, rx;
    double frontLeftPower, frontRightPower, backLeftPower, backRightPower;

    private Servo turretServo;

    private DcMotor outtake;

    private DcMotor intake;

    private DcMotor stage1;

    private double turretPower = 0.5;

    private Servo flower;

    private double servoPosition;

    private final double SERVO_STEP = 0.005;

    private double flowerPosition;



    public void runOpMode() {
        // Initialize robot motors
        robotSetup();

        //flower.setPosition(0.15);

        //turretServo.setPosition(0.7);




        waitForStart();






        while (opModeIsActive()) {
            mecanumDrive();
            //turretPower = 0.5;

            //turretPower = 0.5;
            turretServo.setPosition(servoPosition);

            //flower.setPosition(flowerPosition);

            if (gamepad1.aWasPressed()) {
                turretPower = Math.min(1, turretPower + 0.1);
            }

            if (gamepad1.bWasPressed()) {
                turretPower = Math.max(0, turretPower - 0.1);
            }

            if (gamepad2.aWasPressed()) {
                flower.setPosition(0.5);
            }

            if (gamepad2.bWasPressed()) {
                flower.setPosition(0.9);
            }




            /*

            if (outtake != null && gamepad1.right_trigger > 0.05) {
                outtake.setPower(turretPower);
            } else {
                outtake.setPower(0);
            }

             */
/*
            if (gamepad1.left_bumper) {
                turretServo.setPosition(1);
            }

            if (gamepad1.right_bumper) {
                turretServo.setPosition(0);
            }

 */
            /*
R
            if (gamepad2.left_trigger_pressed) {
                servoPosition += 0.05;
            }

             */

/*            if (gamepad2.left_trigger > 0.1) {
                servoPosition -= SERVO_STEP * gamepad2.left_trigger;
            }
            if (gamepad2.right_trigger > 0.1) {
                servoPosition += SERVO_STEP * gamepad2.right_trigger;
            }*/

            outtake.setPower(turretPower);

            if (gamepad2.dpad_right) {
                servoPosition += 0.01;
            }

            if (gamepad2.dpad_left) {
                servoPosition -= 0.01;
            }

            if (gamepad1.left_trigger > 0.1) {
                intake.setPower(1);
                stage1.setPower(0.5);

            } else if (gamepad1.right_trigger > 0.1) {
                intake.setPower(1);
                stage1.setPower(-0.6);
                outtake.setPower(turretPower);
            } else if (gamepad1.rightBumperWasPressed()) {
                intake.setPower(-1);
                stage1.setPower(0.6);
            }
            else {
                intake.setPower(0);
                stage1.setPower(0);
            }



/*
            if (gamepad1.right_trigger_pressed) {
                intake.setPower(1);
                stage1.setPower(-0.5);
                //outtake.setPower(turretPower);
            } else {
                intake.setPower(0);
                stage1.setPower(0);
            }
*/


            // Keep servoPosition safely between 0.0 and 1.0
            servoPosition = Range.clip(servoPosition, 0.0, 1.0);
            turretServo.setPosition(servoPosition);

            telemetry.addData("Turret Target:", servoPosition);
            telemetry.addData("Turret Actual:", turretServo.getPosition());
            telemetry.addData("intake power:", intake.getPower());
            telemetry.addData("stage1 power:", stage1.getPower());
            telemetry.addData("outtake power:", outtake.getPower());
            telemetry.addData("Flower Position:", flowerPosition);
            telemetry.update();
        }

    }
    public void robotSetup() {
        // Initialize motors for driving
        FrontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        FrontRight = hardwareMap.get(DcMotor.class, "frontRight");
        BackLeft = hardwareMap.get(DcMotor.class, "backLeft");
        BackRight = hardwareMap.get(DcMotor.class, "backRight");
        turretServo = hardwareMap.get(Servo.class, "turret");
        outtake = hardwareMap.get(DcMotor.class, "outtake");
        intake = hardwareMap.get(DcMotor.class, "intake");
        stage1 = hardwareMap.get(DcMotor.class, "stage1");
        flower = hardwareMap.get(Servo.class, HardwareNames.FLOWER);

        servoPosition = 0.5;

        turretServo.setPosition(servoPosition);

        flowerPosition = 0.9;

        flower.setPosition(flowerPosition);


        // Set direction for motors
        FrontLeft.setDirection(DcMotor.Direction.FORWARD);
        FrontRight.setDirection(DcMotor.Direction.REVERSE);
        BackLeft.setDirection(DcMotor.Direction.FORWARD);
        BackRight.setDirection(DcMotor.Direction.REVERSE);
        outtake.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotor.Direction.FORWARD);
        stage1.setDirection(DcMotor.Direction.FORWARD);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stage1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

/*        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        stage1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);*/


        // Set initial power to all motors to zero
        FrontLeft.setPower(0);
        FrontRight.setPower(0);
        BackLeft.setPower(0);
        BackRight.setPower(0);


        // Allows them to stop immediately
        FrontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FrontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);



    }
    public void mecanumDrive(){
        y = -gamepad2.left_stick_y; // Forward/backward movement (Y is reversed)
        x = gamepad2.left_stick_x * 1.1; // Left/right movement (scaled to counteract imperfect strafing)
        rx = gamepad2.right_stick_x; // Rotation
        // Calculate the power for each motor
        frontLeftPower = (y + x + rx)  ;
        frontRightPower = (y - x - rx) ;
        backLeftPower = (y - x + rx) ;
        backRightPower = (y + x - rx) ;
        double maxPower = Math.max(Math.abs(frontLeftPower), Math.max(Math.abs(frontRightPower), Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))));
        double factor = 1.0;
        if (maxPower > 1.0) {
            frontLeftPower = frontLeftPower / maxPower * factor;
            frontRightPower = frontRightPower / maxPower * factor;
            backLeftPower = backLeftPower / maxPower * factor;
            backRightPower = backRightPower / maxPower * factor;
        }


        // Set the power to the motors
        FrontLeft.setPower(frontLeftPower);
        FrontRight.setPower(frontRightPower);
        BackLeft.setPower(backLeftPower);
        BackRight.setPower(backRightPower);




    }

}
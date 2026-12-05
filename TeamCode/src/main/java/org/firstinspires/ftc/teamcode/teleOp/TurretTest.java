package org.firstinspires.ftc.teamcode.teleOp;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.util.HardwareNames;

@TeleOp(name = "Turret Tester")
public class TurretTest extends OpMode {

    private Servo turretServo;

    private DcMotor outtake;

    private double turretPower;

    public void init() {
        turretServo = hardwareMap.get(Servo.class, HardwareNames.TURRET);
        // The turret is a servo on the real robot; the motor is optional for old test rigs.
        try {
            outtake = hardwareMap.get(DcMotor.class, "outtake");
        } catch (RuntimeException e) {
            outtake = null;
        }

    }

    public void loop() {

        turretPower = 0.5;

        if (gamepad2.a) {
            turretPower += 0.1;
        }

        if (gamepad2.b) {
            turretPower -= 0.1;
        }

        if (outtake != null && gamepad2.right_trigger > 0.05) {
            outtake.setPower(turretPower);
        }

        if (gamepad2.left_bumper) {
            turretServo.setPosition(0.4);
        }

        if (gamepad2.right_bumper) {
            turretServo.setPosition(0.6);
        }
    }
}
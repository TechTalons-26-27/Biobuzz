package org.firstinspires.ftc.teamcode.teleOp;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.util.HardwareNames;

@TeleOp(name = "Turret Tester")
public class TurretTest extends OpMode {

    private Servo turretServo;

    private DcMotor turretMotor;

    private double turretPower;

    public void init() {
        turretServo = hardwareMap.get(Servo.class, HardwareNames.TURRET);
        // The turret is a servo on the real robot; the motor is optional for old test rigs.
        try {
            turretMotor = hardwareMap.get(DcMotor.class, "turretmotor");
        } catch (RuntimeException e) {
            turretMotor = null;
        }

    }

    public void loop() {

        turretPower = 0.5;

        if (gamepad2.a) {
            turretPower += 1;
        }

        if (gamepad2.b) {
            turretPower -= 1;
        }

        if (turretMotor != null && gamepad2.right_trigger > 0.05) {
            turretMotor.setPower(turretPower);
        }

        if (gamepad2.left_bumper) {
            turretServo.setPosition(1);
        }

        if (gamepad2.right_bumper) {
            turretServo.setPosition(0);
        }
    }
}